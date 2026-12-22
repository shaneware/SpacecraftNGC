// Control laws: the physical property each one is built on.
#include <gtest/gtest.h>

#include "ngc/control_laws.hpp"
#include "ngc/ephemeris.hpp"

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

}  // namespace
}  // namespace ngc
