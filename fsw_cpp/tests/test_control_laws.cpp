// Control laws: the physical property each one is built on.
#include <gtest/gtest.h>

#include <cmath>

#include "ngc/control_laws.hpp"
#include "ngc/ephemeris.hpp"
#include "ngc/guidance.hpp"   // kMuEarth

namespace ngc {
namespace {

Controller make(ControlLawKind law, double kp = 0.0, double kd = 0.0, double gain = 0.0, double m_max = 1.0,
                double rate = 0.0) {
    FswParams p;
    p.dt = 1.0;
    p.control = law;
    p.ctrl_kp = kp;
    p.ctrl_kd = kd;
    p.ctrl_gain = gain;
    p.ctrl_m_max = m_max;
    p.ctrl_rate = rate;
    p.inertia = {0.1, 0.0, 0.0, 0.0, 0.12, 0.0, 0.0, 0.0, 0.05};
    Controller c;
    c.init(p);
    return c;
}

// Designated initializers (C++20) name each member, so the order mistake that plain
// aggregate initialization allows cannot happen.  They must still follow declaration order.
ControlInputs inputs(const Vec3& omega, const Vec3& B, const Quat& q = identity_quat(),
                     const Vec3& h = Vec3::Zero()) {
    return ControlInputs{.q = q, .omega = omega, .B = B, .h_wheels = h, .dt = 1.0, .q_target = identity_quat()};
}

Controller cal_maneuver(double kp) {
    FswParams p;
    p.dt = 1.0;
    p.control = ControlLawKind::CAL_MANEUVER;
    p.ctrl_kp = kp;
    p.ctrl_kd = 1.2e-2;
    p.ctrl_rate = 0.5 * kPi / 180.0;
    p.ctrl_period = 120.0;
    p.inertia = {0.1, 0.0, 0.0, 0.0, 0.12, 0.0, 0.0, 0.0, 0.05};
    Controller c;
    c.init(p);
    return c;
}

// The maneuver tracks an attitude profile latched at its first step.  Rotating the bus a
// further δ about body x must add the spring torque −Kp·δ about x, and nothing else.
TEST(CalManeuver, PullsTheAttitudeBackToItsProfile) {
    const double kp = 1e-3, delta = 1e-4;
    Controller on = cal_maneuver(kp), off = cal_maneuver(kp);
    const Vec3 w(0.001, -0.002, 0.0005), B(2e-5, 0, 0);
    on.step(inputs(w, B));             // both latch the identity as the start of the profile
    off.step(inputs(w, B));
    const Quat q = small_rotation(Vec3(0.002, 0.001, -0.003));   // where the bus is at step 2
    const Vec3 t_on = on.step(inputs(w, B, quat_mult(q, small_rotation(Vec3(delta, 0, 0))))).wheel_torque;
    const Vec3 t_off = off.step(inputs(w, B, q)).wheel_torque;
    const Vec3 d = t_on - t_off;
    EXPECT_NEAR(d.x(), -kp * delta, 1e-2 * kp * delta);   // linear in δ to second order
    EXPECT_NEAR(d.y(), 0.0, 1e-2 * kp * delta);
    EXPECT_NEAR(d.z(), 0.0, 1e-2 * kp * delta);
}

TEST(CalManeuver, WithoutTheAttitudeGainOnlyRatesMatter) {
    Controller a = cal_maneuver(0.0), b = cal_maneuver(0.0);
    const Vec3 w(0.001, -0.002, 0.0005), B(2e-5, 0, 0);
    a.step(inputs(w, B));
    b.step(inputs(w, B));
    EXPECT_EQ(a.step(inputs(w, B, small_rotation(Vec3(0.3, 0, 0)))).wheel_torque,
              b.step(inputs(w, B)).wheel_torque);
}

TEST(Bdot, FirstSampleCommandsNothing) {
    Controller c = make(ControlLawKind::BDOT, 0, 0, 5e4, 0.2);
    EXPECT_EQ(c.step(inputs(Vec3::Zero(), Vec3(2e-5, 0, 0))).dipole, Vec3::Zero());
}

TEST(Bdot, OpposesTheChangeInFieldAndClipsEachAxis) {
    Controller c = make(ControlLawKind::BDOT, 0, 0, 5e4, 0.2);
    c.step(inputs(Vec3::Zero(), Vec3(2e-5, 0, 0)));
    const Vec3 m = c.step(inputs(Vec3::Zero(), Vec3(2e-5, 1e-7, -1e-5))).dipole;
    // ḃ = (0, 1e-7, −1e-5) per second: m = −k ḃ = (0, −5e-3, 0.5), z clipped to 0.2.
    EXPECT_NEAR(m.x(), 0.0, 1e-18);
    EXPECT_NEAR(m.y(), -5e-3, 1e-15);
    EXPECT_DOUBLE_EQ(m.z(), 0.2);
}

TEST(RateDamping, TorqueIsMinusKTimesTheRateNormalToTheField) {
    const double k = 1e-4;
    Controller c = make(ControlLawKind::RATE_DAMPING, 0, 0, k, 10.0);
    const Vec3 omega(0.01, -0.02, 0.03), B(2e-5, 1e-5, -3e-5);
    const Vec3 tau = c.step(inputs(omega, B)).dipole.cross(B);
    const Vec3 b = B.normalized();
    const Vec3 omega_perp = omega - omega.dot(b) * b;
    EXPECT_LT((tau + k * omega_perp).norm(), 1e-18);
}

TEST(PdMagnetic, DipoleIsNormalToTheField) {
    // The minimum-norm dipole has no component along B: such a component makes no torque.
    Controller c = make(ControlLawKind::PD_MAGNETIC, 5e-4, 5e-3, 0, 0.2);
    const Vec3 B(2e-5, 1e-5, -3e-5);
    const Vec3 m = c.step(inputs(Vec3(0.001, 0.0, -0.002), B, small_rotation(Vec3(0.1, 0.2, -0.1)))).dipole;
    EXPECT_NEAR(m.dot(B) / (m.norm() * B.norm()), 0.0, 1e-12);
}

TEST(PdWheels, AtTheTargetAndAtRestCommandsNothing) {
    Controller c = make(ControlLawKind::PD_WHEELS, 2e-3, 1.2e-2, 5e-4, 0.2, 0.5 * kPi / 180.0);
    const ControlOutput u = c.step(inputs(Vec3::Zero(), Vec3(2e-5, 0, 0)));
    EXPECT_EQ(u.wheel_torque, Vec3::Zero());
    EXPECT_EQ(u.dipole, Vec3::Zero());
}

TEST(PdWheels, ProportionalTermIsCappedAtKdTimesTheSlewLimit) {
    const double kd = 1.2e-2, rate = 0.5 * kPi / 180.0;
    Controller c = make(ControlLawKind::PD_WHEELS, 2e-3, kd, 0, 0.2, rate);
    // A 90° error: Kp·vec(q_e) would be 1.4e-3 N·m; the cap is Kd·ω_max = 1.05e-4 N·m.
    const ControlOutput u = c.step(inputs(Vec3::Zero(), Vec3(2e-5, 0, 0), small_rotation(Vec3(kPi / 2.0, 0, 0))));
    EXPECT_NEAR(u.wheel_torque.norm(), kd * rate, 1e-15);
}

TEST(PdWheels, DumpTorqueOpposesStoredMomentum) {
    Controller c = make(ControlLawKind::PD_WHEELS, 0, 0, 5e-4, 10.0, 1.0);
    const Vec3 h(0.01, -0.005, 0.0), B(0.0, 0.0, 3e-5);
    const Vec3 tau_dump = c.step(inputs(Vec3::Zero(), B, identity_quat(), h)).dipole.cross(B);
    // τ = m × B = −k h⊥: here h is already normal to B.
    EXPECT_LT((tau_dump + 5e-4 * h).norm(), 1e-18);
}

// ---- Wheel pointing (pointing.hpp) ------------------------------------------------------

// One axis of the rigid body, I θ̈ = τ + d, closed through the controller for `seconds`.
// Rotation about z only, so q = [0, 0, sin(θ/2), cos(θ/2)].  Returns the final angle (rad).
double hold_against(double Kp, double Ki, double Kd, double d, double seconds) {
    const double I = 0.05, dt = 1.0;
    PointingGains g;
    g.Kp = Kp * Mat3::Identity();
    g.Ki = Ki * Mat3::Identity();
    g.Kd = Kd * Mat3::Identity();
    g.p_limit = 1.0;
    g.i_zone = 1.0;
    g.i_max = 1.0;
    g.tau_sat = 1.0;
    PointingController c;
    c.configure(g, I * Mat3::Identity());
    double theta = 0.0, w = 0.0;
    for (int k = 0; k < static_cast<int>(seconds / dt); ++k) {
        const Quat q(0.0, 0.0, std::sin(theta / 2), std::cos(theta / 2));
        ControlInputs in{.q = q, .omega = Vec3(0, 0, w), .B = Vec3::Zero(), .h_wheels = Vec3::Zero(), .dt = dt,
                         .q_target = identity_quat()};
        const double tau = c.step(in).wheel_torque(2);
        // The command is held for the whole step (zero-order hold), as the wheels see it.
        const double acc = (tau + d) / I;
        theta += w * dt + 0.5 * acc * dt * dt;
        w += acc * dt;
    }
    return theta;
}

TEST(Pointing, ProportionalAloneLeavesTheSteadyErrorDOverKp) {
    // PD against a constant torque d settles where the spring balances it: Kp·θ = d.
    const double Kp = 1e-3, Kd = 2e-2, d = 2e-6;
    EXPECT_NEAR(hold_against(Kp, 0.0, Kd, d, 3000.0), d / Kp, 1e-6);
}

TEST(Pointing, IntegralActionRemovesTheSteadyError) {
    // The sum grows until Ki·z supplies −d, and the error returns to zero.
    const double Kp = 1e-3, Ki = 2e-5, Kd = 2e-2, d = 2e-6;
    EXPECT_LT(std::abs(hold_against(Kp, Ki, Kd, d, 3000.0)), 1e-3 * (d / Kp));
}

TEST(Pointing, AntiWindupDoesNotSumLargeErrors) {
    PointingGains g;
    g.Kp = 1e-3 * Mat3::Identity();
    g.Ki = 1e-5 * Mat3::Identity();
    g.Kd = 1e-2 * Mat3::Identity();
    g.p_limit = 1.0;
    g.i_zone = 1.0 * kDeg;
    g.i_max = 1.0;
    g.tau_sat = 1.0;
    PointingController c;
    c.configure(g, 0.05 * Mat3::Identity());
    const double theta = 5.0 * kDeg;   // outside the 1° zone
    const Quat q(0.0, 0.0, std::sin(theta / 2), std::cos(theta / 2));
    ControlInputs in{.q = q, .omega = Vec3::Zero(), .B = Vec3::Zero(), .h_wheels = Vec3::Zero(), .dt = 1.0,
                     .q_target = identity_quat()};
    for (int k = 0; k < 10; ++k) c.step(in);
    EXPECT_EQ(c.step(in).tau_int, Vec3::Zero());
}

TEST(Pointing, AntiWindupPausesTheSumWhileTheWheelsSaturate) {
    PointingGains g;
    g.Kp = 1e-3 * Mat3::Identity();
    g.Ki = 1e-5 * Mat3::Identity();
    g.Kd = 1e-2 * Mat3::Identity();
    g.p_limit = 1.0;
    g.i_zone = 1.0;            // every error is inside the zone
    g.i_max = 1.0;
    g.tau_sat = 1e-4;          // but the damping torque below exceeds what the wheels give
    PointingController c;
    c.configure(g, 0.05 * Mat3::Identity());
    const double theta = 0.1 * kDeg;
    const Quat q(0.0, 0.0, std::sin(theta / 2), std::cos(theta / 2));
    ControlInputs in{.q = q, .omega = Vec3(0, 0, 0.05), .B = Vec3::Zero(), .h_wheels = Vec3::Zero(), .dt = 1.0,
                     .q_target = identity_quat()};
    for (int k = 0; k < 10; ++k) c.step(in);   // |Kd ω| = 5e-4 N·m > tau_sat on every step
    EXPECT_EQ(c.step(in).tau_int, Vec3::Zero());
}

TEST(Pointing, GravityGradientMatchesTheTextbookFormula) {
    // Body tilted 45° about x from the local vertical: τ_x = (3μ/2r³)(Iz − Iy).
    const Mat3 I = Vec3(0.08, 0.11, 0.05).asDiagonal();
    const double r = 6.878e6;
    const Vec3 r_body = r * Vec3(0.0, std::sin(kPi / 4), std::cos(kPi / 4));
    const Vec3 tau = gravity_gradient_torque(I, r_body);
    EXPECT_NEAR(tau(0), 1.5 * kMuEarth / (r * r * r) * (0.05 - 0.11), 1e-15);
    EXPECT_NEAR(tau(1), 0.0, 1e-20);
    EXPECT_NEAR(tau(2), 0.0, 1e-20);
}

}  // namespace
}  // namespace ngc
