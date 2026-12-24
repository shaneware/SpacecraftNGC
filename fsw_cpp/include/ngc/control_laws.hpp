// Control laws: what the flight software asks of the actuators each step.
// Mirrors spacecraft_ngc/control/laws.py (and bdot.py, pd_controller.py).
#pragma once

#include "ngc/math.hpp"
#include "ngc/messages.hpp"

namespace ngc {

// What the flight software hands the control law each step.  Built from knowledge, never
// from truth.
// The last members have default values, so code that fills only the first six still
// compiles and leaves them "no reference, no Sun".
struct ControlInputs {
    Quat q;          // estimated attitude, body → ECI
    Vec3 omega;      // estimated body rate (rad/s)
    Vec3 B;          // field estimate, body axes (T)
    Vec3 h_wheels;   // stored wheel momentum, body axes (N·m·s)
    double dt;       // control period (s)
    Quat q_target;   // commanded attitude, body → ECI: the guidance reference in modes
    bool has_ref{false};                   // guidance supplies the reference's rate and acceleration
    Vec3 omega_ref{Vec3::Zero()};          // reference axes (rad/s)
    Vec3 omega_dot_ref{Vec3::Zero()};      // reference axes (rad/s²)
    bool has_sun{false};                   // the sun sensors see the Sun
    Vec3 sun{Vec3::Zero()};                // Sun direction, body axes
};

// A law and its gains.  The direct path fills it from the ctrl_* fields of the table; the
// mode manager fills one per mode from that mode's fields (bdot_*, ss_*, pt_*, cal_*).
struct LawConfig {
    ControlLawKind law{ControlLawKind::FREE_TUMBLE};
    double kp{0.0}, kd{0.0}, gain{0.0}, m_max{0.0}, rate{0.0}, period{0.0}, spin{0.0};
    Vec3 spin_axis{Vec3::UnitY()};   // sun-safe: the array normal
};

struct ControlOutput {
    Vec3 dipole{Vec3::Zero()};         // A·m²
    Vec3 wheel_torque{Vec3::Zero()};   // torque on the bus from the wheels, N·m
};

// One controller for every law: a switch on the law's kind picks the code.  The state of
// every law lives here, so the object's size is fixed and nothing is allocated.  The
// alternative, a base class with virtual step() and one heap-allocated subclass per law,
// needs dynamic allocation and hides which code runs.
class Controller {
public:
    void init(const FswParams& p);                         // the table's ctrl_* law
    void configure(const LawConfig& c, const Mat3& inertia); // any law; resets its state
    ControlOutput step(const ControlInputs& in);

private:
    ControlOutput bdot(const ControlInputs& in);
    ControlOutput rate_damping(const ControlInputs& in) const;
    ControlOutput pd_magnetic(const ControlInputs& in) const;
    ControlOutput pd_wheels(const ControlInputs& in) const;
    ControlOutput cal_maneuver(const ControlInputs& in);
    ControlOutput sun_safe(const ControlInputs& in);

    ControlLawKind law_{ControlLawKind::FREE_TUMBLE};
    double kp_{0.0}, kd_{0.0}, gain_{0.0}, m_max_{0.0}, rate_{0.0}, period_{0.0}, spin_{0.0};
    Vec3 spin_axis_{Vec3::UnitY()};
    Mat3 I_{Mat3::Identity()};   // spacecraft inertia (kg·m²)

    bool has_b_prev_{false};     // B-dot: the previous field sample
    Vec3 b_prev_{Vec3::Zero()};
    double clock_{0.0};          // calibration maneuver: time since start (s)
};

}  // namespace ngc
