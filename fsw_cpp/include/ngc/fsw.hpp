// The flight software: estimator + control law behind the message interface.
// Mirrors spacecraft_ngc/fsw/runtime.py (PythonFsw) and, with modes_enabled, the mode
// manager of spacecraft_ngc/fsw/flight.py (ModeFsw).
//
// Life cycle, as on a flight computer:
//   init(FswParams)   once: validate and load the parameter table
//   step(...)         every control period: SensorFrame + GroundCommand in,
//                     ActuatorCommand + Telemetry out
//
// Flight rules this class follows:
//   • No heap allocation after init (tests/test_fsw.cpp counts allocations to prove it).
//   • No exceptions: init reports problems as an InitStatus value.
//   • Deterministic: no clock, no globals, no randomness.  The same inputs always give the
//     same outputs, so a Python run can be replayed into it and compared step by step.
#pragma once

#include "ngc/allocation.hpp"
#include "ngc/control_laws.hpp"
#include "ngc/estimators.hpp"
#include "ngc/geomagnetic.hpp"
#include "ngc/messages.hpp"
#include "ngc/modes.hpp"
#include "ngc/navigation.hpp"

namespace ngc {

class Fsw {
public:
    Fsw() = default;
    // No copies.  The estimators hold a pointer to field_; a copied Fsw's estimators would
    // still point at the original's field.  `= delete` makes a copy a compile error.
    Fsw(const Fsw&) = delete;
    Fsw& operator=(const Fsw&) = delete;

    // Validates the whole table before using any of it, so a bad table leaves the
    // object unchanged.  Bytes from a wire can hold any value: an enum byte of 200
    // unpacks into an enum class without complaint (static_cast does not check), so every
    // enum is range-checked here.
    [[nodiscard]] InitStatus init(const FswParams& p);

    // Outputs are written through references, so the caller owns the storage and the
    // function allocates nothing.
    void step(const SensorFrame& frame, const GroundCommand& command, ActuatorCommand& actuators,
              Telemetry& telemetry);

private:
    Knowledge estimate(const SensorFrame& frame, const Vec3& r_eci);
    void step_direct(const SensorFrame& frame, const GroundCommand& command, const Knowledge& k,
                     const NavSolution& nav, ActuatorCommand& actuators, Telemetry& telemetry);

    FswParams params_{};
    OnboardField field_;
    RateFromGyro rate_from_gyro_;
    MekfEstimator mekf_;
    Navigator navigator_;
    Controller controller_;
    Actuators actuators_;
    ModeManager modes_;   // holds pointers to params_ and field_: another reason Fsw is not copyable
};

}  // namespace ngc
