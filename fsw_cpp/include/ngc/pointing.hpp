// The wheel pointing controller: one flight law whose gains are designed on the ground.
// Mirrors spacecraft_ngc/control/pointing.py.
//
//   e      = 2·vec(q_ref⁻¹ ⊗ q)        attitude error as a rotation vector (rad)
//   τ      = −sat(Kp e) − Ki z − Kd (ω − ω_ref) + I ω̇_ref + ω × (Iω + h) + τ_ff
//   z_next = z + e·dt                    only while |e| < i_zone and |τ| ≤ tau_sat
//
// PD, PID and LQR are the same code with different Kp, Ki, Kd.  Flight software is kept
// this way on purpose: the law that flies is small and tested once, and a new design
// (new gains) is a table upload, not a software change.
#pragma once

#include "ngc/math.hpp"
#include "ngc/messages.hpp"

namespace ngc {

struct ControlInputs;   // declared in control_laws.hpp.  A forward declaration is enough
                        // because this header only names the type in a reference.

// The gains as uplinked (FswParams.wp_*).  A plain aggregate: no constructor, no
// invariants to protect, so public members are the clearest form.
struct PointingGains {
    Mat3 Kp{Mat3::Zero()};   // N·m/rad
    Mat3 Ki{Mat3::Zero()};   // N·m/(rad·s)
    Mat3 Kd{Mat3::Zero()};   // N·m·s/rad
    double p_limit{0.0};     // cap on |Kp e| (N·m): limits the commanded slew rate
    double i_zone{0.0};      // sum only errors below this (rad)
    double i_max{0.0};       // cap on |Ki z| (N·m)
    double tau_sat{0.0};     // above this the wheels saturate: pause the sum (N·m)
    double k_dump{0.0};      // momentum-dump gain (1/s)
    double m_max{0.0};       // dump dipole limit (A·m²)
    bool ff_gravity{false};  // cancel the predicted gravity-gradient torque
    bool ff_dipole{false};   // cancel the torque on the estimated residual dipole
    Vec3 dipole_est{Vec3::Zero()};   // residual dipole from ground test (A·m²)
};

// Read the wp_* block of the table.  The matrices travel row by row; Eigen stores
// column by column, so they are copied element by element, never with memcpy.
PointingGains gains_from_params(const FswParams& p);

// Gravity-gradient torque, τ = 3μ/|r|³ · r̂ × (I r̂), with r̂ the direction from Earth's
// center to the spacecraft in body axes.  A long body pointed off the local vertical
// feels a torque that turns its long axis toward the vertical.
Vec3 gravity_gradient_torque(const Mat3& I, const Vec3& r_body);

struct PointingOutput {
    Vec3 wheel_torque{Vec3::Zero()};   // torque on the bus from the wheels (N·m)
    Vec3 dipole{Vec3::Zero()};         // momentum-dump dipole (A·m²)
    Vec3 tau_int{Vec3::Zero()};        // integral torque this step, for telemetry (N·m)
    Vec3 tau_ff{Vec3::Zero()};         // feedforward torque this step, for telemetry (N·m)
};

class PointingController {
public:
    // Load the gains and clear the error sum.  Called on every mode change, so a new mode
    // never starts with a sum built up in the previous one.
    void configure(const PointingGains& g, const Mat3& inertia);
    PointingOutput step(const ControlInputs& in);

private:
    PointingGains g_;
    Mat3 I_{Mat3::Identity()};
    Vec3 z_{Vec3::Zero()};   // running sum of the attitude error (rad·s): the integral state
};

}  // namespace ngc
