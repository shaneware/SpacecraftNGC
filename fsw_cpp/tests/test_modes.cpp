// Allocation, guidance, command handling and fault monitors, each on its own.
// The mode manager as a whole is tested in test_fsw.cpp and against Python back to back.
#include <cmath>

#include <gtest/gtest.h>

#include "ngc/allocation.hpp"
#include "ngc/commands.hpp"
#include "ngc/ephemeris.hpp"
#include "ngc/fdir.hpp"
#include "ngc/guidance.hpp"
#include "ngc/modes.hpp"

namespace ngc {
namespace {

FswParams three_wheels() {
    FswParams p;
    p.dt = 1.0;
    p.n_wheels = 3;
    p.wheel_axes = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    p.wheel_tau_max = {0.007, 0.007, 0.007};
    p.wheel_h_max = {0.05, 0.05, 0.05};
    p.n_rods = 3;
    p.rod_axes = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    p.rod_m_max = {0.2, 0.2, 0.2};
    return p;
}

WheelHealth all_healthy() {
    WheelHealth h{};
    h.fill(true);
    return h;
}

TEST(Allocation, OrthogonalWheelsTakeTheirOwnAxis) {
    Actuators act;
    act.init(three_wheels());
    std::array<double, MAX_WHEELS> u{};
    wheel_motor_torques(act, all_healthy(), Vec3(1e-3, -2e-3, 0.5e-3), u);
    // The bus feels −u along each axis, so u = −τ for orthogonal wheels.
    EXPECT_NEAR(u[0], -1e-3, 1e-15);
    EXPECT_NEAR(u[1], 2e-3, 1e-15);
    EXPECT_NEAR(u[2], -0.5e-3, 1e-15);
    wheel_motor_torques(act, all_healthy(), Vec3(1.0, 0.0, 0.0), u);
    EXPECT_EQ(u[0], -0.007);   // clipped to the motor limit
}

TEST(Allocation, ALostWheelLeavesTwoAxes) {
    Actuators act;
    act.init(three_wheels());
    WheelHealth h = all_healthy();
    EXPECT_TRUE(wheels_span(act, h));
    h[1] = false;
    EXPECT_FALSE(wheels_span(act, h));
    std::array<double, MAX_WHEELS> u{};
    u.fill(9.0);
    wheel_motor_torques(act, h, Vec3(1e-3, 1e-3, 1e-3), u);
    for (const double ui : u) EXPECT_EQ(ui, 0.0);   // no partial command when 3-axis control is lost
}

TEST(Allocation, RodsTakeTheComponentOnTheirAxis) {
    Actuators act;
    act.init(three_wheels());
    std::array<double, MAX_RODS> d{};
    rod_dipoles(act, Vec3(0.1, -0.5, 0.0), d);
    EXPECT_EQ(d[0], 0.1);
    EXPECT_EQ(d[1], -0.2);   // clipped
    EXPECT_EQ(d[2], 0.0);
}

TEST(Guidance, TwoVectorAttitude) {
    const Vec3 b1(0, 0, -1), e1 = unit(Vec3(0.3, -0.8, 0.2)), b2(0, 1, 0), e2 = unit(Vec3(1.0, 0.4, -0.3));
    const Quat q = two_vector_attitude(b1, e1, b2, e2);
    EXPECT_LT((quat_rotate(q, b1) - e1).norm(), 1e-12);                    // primary exact
    const Vec3 b2e = quat_rotate(q, b2);
    EXPECT_NEAR(b2e.dot(unit(e1.cross(e2))), 0.0, 1e-12);                  // secondary in the plane
    EXPECT_GT(b2e.dot(e2), 0.0);
}

TEST(Guidance, SlewRespectsItsLimitsAndSettles) {
    Slew slew;
    const double rate = 0.5 * kDeg, accel = 0.05 * kDeg;
    slew.init(rate, accel);
    const Quat target = small_rotation(Vec3(0.0, 0.0, 30.0 * kDeg));
    Vec3 w_prev = Vec3::Zero();
    double settled = -1.0;
    for (int k = 0; k < 200; ++k) {
        const Reference ref = slew.step(target, Vec3::Zero(), 1.0);
        EXPECT_LE(ref.omega.norm(), rate * (1 + 1e-12));
        EXPECT_LE((ref.omega - w_prev).norm(), accel * (1 + 1e-12));
        w_prev = ref.omega;
        const Quat d = quat_mult(quat_conj(ref.q), target);
        if (settled < 0 && 2.0 * std::atan2(d.head<3>().norm(), std::abs(d(3))) < 0.01 * kDeg) settled = k;
    }
    EXPECT_GT(settled, 0.0);
    EXPECT_LT(settled, 100.0);
}

// Push-broom strip: the boresight is nadir rolled across the track by a fixed angle, and the
// roll recovered from a point on that line of sight is the same angle.  Both must hold in the
// rotating-Earth ground-track frame the imager rows are aligned to.
TEST(Guidance, StripRollsTheBoresightAcrossTheTrack) {
    const GuidanceLayout L;                         // defaults: imager -Z, track axis +X
    const double a = 6.878e6, roll = 10.0 * kDeg;
    const Vec3 r(a, 0, 0), v(0, std::sqrt(kMuEarth / a) * std::cos(1.7), std::sqrt(kMuEarth / a) * std::sin(1.7));
    const Quat q = strip(L, r, v, roll, 1.0);
    const Vec3 b = quat_rotate(q, L.payload);
    const Vec3 nadir = -r.normalized();
    EXPECT_NEAR(std::acos(b.dot(nadir)), roll, 1e-12);                          // tilted by the roll
    EXPECT_NEAR(quat_rotate(q, L.track).dot(nadir), 0.0, 1e-12);                // track axis horizontal
    EXPECT_NEAR(strip_roll(r, v, r + 4.0e5 * b), roll, 1e-12);                  // a point on the LOS gives the roll back
    // The flipped strip (sign −1) images the same line of sight with the track axis reversed.
    const Quat q2 = strip(L, r, v, roll, -1.0);
    EXPECT_LT((quat_rotate(q2, L.payload) - b).norm(), 1e-12);
    EXPECT_NEAR(quat_rotate(q2, L.track).dot(quat_rotate(q, L.track)), -1.0, 1e-12);
}

TEST(Guidance, PredictKeepsAnEquatorialCircleCircular) {
    // On the equator J2 pulls straight inward, adding 1.5·J2·(Re/a)² to gravity, so a circle
    // needs v² = a·g with the stronger g, and closes after 2πa/v.  An inclined orbit has no
    // such closed form: J2 turns its plane.
    const double a = 6.878e6;
    const double g = kMuEarth / (a * a) * (1.0 + 1.5 * kJ2 * kEarthRadius * kEarthRadius / (a * a));
    const double speed = std::sqrt(g * a);
    Vec3 r(a, 0, 0), v(0, speed, 0);
    predict(r, v, 2 * kPi * a / speed);
    EXPECT_LT((r - Vec3(a, 0, 0)).norm(), 1.0);   // back within a metre after one orbit
}

GroundCommand command(std::uint8_t seq, Opcode op, double exec_time) {
    GroundCommand c;
    c.has_command = true;
    c.cmd_seq = seq;
    c.opcode = op;
    c.exec_time = exec_time;
    c.adcs_mode = AdcsMode::NADIR;
    return c;
}

TEST(Commands, ReceiptChecks) {
    CommandQueue q;
    EXPECT_EQ(q.receive(command(1, Opcode::SET_ADCS_MODE, 50.0), 100.0), CommandStatus::REJECTED_IN_PAST);
    GroundCommand bad = command(2, Opcode::IMAGE_TARGET, 200.0);
    bad.arg = {95.0, 0.0, 0.0, 60.0};   // latitude past the pole
    EXPECT_EQ(q.receive(bad, 100.0), CommandStatus::REJECTED_BAD_ARGUMENT);
    bad.arg = {std::nan(""), 0.0, 0.0, 60.0};
    EXPECT_EQ(q.receive(bad, 100.0), CommandStatus::REJECTED_BAD_ARGUMENT);
    GroundCommand corrupt = command(3, static_cast<Opcode>(77), 0.0);
    EXPECT_EQ(q.receive(corrupt, 100.0), CommandStatus::REJECTED_BAD_ARGUMENT);
    for (std::uint8_t i = 0; i < COMMAND_QUEUE; ++i)
        EXPECT_EQ(q.receive(command(i, Opcode::SET_ADCS_MODE, 500.0), 100.0), CommandStatus::ACCEPTED);
    EXPECT_EQ(q.receive(command(99, Opcode::SET_ADCS_MODE, 500.0), 100.0), CommandStatus::REJECTED_QUEUE_FULL);
}

TEST(Commands, DueInTimeOrderThenArrivalOrder) {
    CommandQueue q;
    q.receive(command(1, Opcode::SET_ADCS_MODE, 300.0), 100.0);
    q.receive(command(2, Opcode::SET_ADCS_MODE, 200.0), 100.0);
    q.receive(command(3, Opcode::SET_ADCS_MODE, 300.0), 100.0);
    StoredCommand c;
    EXPECT_FALSE(q.pop_due(150.0, c));
    std::array<std::uint8_t, 3> order{};
    for (auto& seq : order) {
        ASSERT_TRUE(q.pop_due(400.0, c));
        seq = c.seq;
    }
    EXPECT_EQ(order, (std::array<std::uint8_t, 3>{2, 1, 3}));
    EXPECT_EQ(q.size(), 0);
}

TEST(Fdir, FrozenMagnetometerTripsAfterTheCount) {
    FswParams p = three_wheels();
    p.fdir_mag_samples = 5;
    p.soc_safe = 0.25;
    Actuators act;
    act.init(p);
    Fdir fdir;
    fdir.init(p, act);
    SensorFrame f;
    f.imu_valid = true;
    f.eps_soc = 0.8;
    f.mag_valid = f.mag_fresh = true;
    f.mag_B = {1e-5, 2e-5, -3e-5};
    UnitHealth failed{};
    std::size_t trips = 0;
    for (int k = 0; k < 6; ++k) {
        const Trips t = fdir.update(f, 1.0, failed, FdirInputs{});
        if (t.count) {
            EXPECT_EQ(t.items[0].monitor, Monitor::MAG_FROZEN);
            EXPECT_EQ(k, 5);   // five repeats after the first sample
        }
        trips += t.count;
    }
    EXPECT_EQ(trips, 1u);
}

// Shared set-up for the monitor tests below: an Fdir on the three-wheel table with every
// monitor's persistence short.  A struct with members initialised in order: act must be
// ready before fdir.init() reads it.
struct FdirBench {
    FswParams p = three_wheels();
    Actuators act;
    Fdir fdir;
    UnitHealth failed{};
    FdirBench() {
        p.soc_safe = 0.25;
        p.fdir_mag_samples = 10;
        p.fdir_rod_tol = 0.02;
        p.fdir_rod_time = 3.0;
        p.fdir_mag_norm_tol = 0.25;
        p.fdir_mag_norm_time = 3.0;
        p.fdir_wheel_tol = 1.0;
        p.fdir_wheel_time = 10.0;
        p.fdir_drag_time = 10.0;
        act.init(p);
        fdir.init(p, act);
    }
    SensorFrame frame(int k) const {
        SensorFrame f;
        f.imu_valid = true;
        f.eps_soc = 0.8;
        f.mag_valid = f.mag_fresh = true;
        f.mag_B = {1e-5 + 1e-9 * k, 2e-5, -3e-5};   // changes every sample: not frozen
        return f;
    }
};

TEST(Fdir, SaturatedAxisFailsTheFieldStrengthCheck) {
    FdirBench b;
    FdirInputs in;
    in.has_field_norm = true;
    in.field_norm = 3.74e-5;            // |(1, 2, -3)| × 10 µT: the frame agrees
    std::size_t trips = 0;
    for (int k = 0; k < 10; ++k) trips += b.fdir.update(b.frame(k), 1.0, b.failed, in).count;
    EXPECT_EQ(trips, 0u);
    for (int k = 10; k < 14; ++k) {
        SensorFrame f = b.frame(k);
        f.mag_B[2] = 1e-4;              // z pinned at full scale: |B| ≈ 105 µT
        const Trips t = b.fdir.update(f, 1.0, b.failed, in);
        if (t.count) {
            EXPECT_EQ(t.items[0].monitor, Monitor::MAG_FIELD_NORM);
            EXPECT_EQ(k, 12);           // the third second off the model
        }
        trips += t.count;
    }
    EXPECT_EQ(trips, 1u);
}

TEST(Fdir, StuckRodTripsAfterThePersistence) {
    FdirBench b;
    FdirInputs in;
    in.has_u_prev = true;
    in.rod_prev = {0.05, -0.1, 0.0};
    std::size_t trips = 0;
    for (int k = 0; k < 5; ++k) {
        SensorFrame f = b.frame(k);
        f.rod_valid = true;
        f.rod_m_meas = {0.05, -0.1, 0.2};   // rod 3 stuck on at its limit
        const Trips t = b.fdir.update(f, 1.0, b.failed, in);
        if (t.count) {
            EXPECT_EQ(t.items[0].monitor, Monitor::ROD_MISMATCH);
            EXPECT_EQ(t.items[0].unit, static_cast<std::uint8_t>(Unit::ROD_3));
            EXPECT_EQ(k, 2);
        }
        trips += t.count;
    }
    EXPECT_EQ(trips, 1u);
}

TEST(Fdir, DragFilterSettlesOnTheMissingTorque) {
    FdirBench b;
    FdirInputs in;
    in.has_u_prev = true;
    in.u_prev = {1e-3, 1e-3, -1e-3};
    in.h_prev = {0.01, 0.01, -0.01};
    // Wheel 1 delivers 2e-5 N·m less than commanded, against its spin; the others all of it.
    // Wheel 3 spins negative and is commanded negative: the sign makes its drag positive too.
    SensorFrame f = b.frame(0);
    f.n_wheels = 3;
    f.wheel_h = {0.01 + (1e-3 - 2e-5), 0.01 + 1e-3, -0.01 - (1e-3 - 2e-5)};
    for (int k = 0; k < 100; ++k) b.fdir.update(f, 1.0, b.failed, in);   // 10 time constants
    EXPECT_NEAR(b.fdir.drag()[0], 2e-5, 1e-9);
    EXPECT_NEAR(b.fdir.drag()[1], 0.0, 1e-12);
    EXPECT_NEAR(b.fdir.drag()[2], 2e-5, 1e-9);
}

TEST(Allocation, IsolatedRodGetsNoCommand) {
    Actuators act;
    act.init(three_wheels());
    RodHealth healthy{};
    healthy.fill(true);
    healthy[0] = false;
    std::array<double, MAX_RODS> d{};
    rod_dipoles(act, Vec3(0.1, -0.1, 0.0), healthy, d);
    EXPECT_EQ(d[0], 0.0);
    EXPECT_EQ(d[1], -0.1);
}

TEST(ModeTables, SafeAllowsOnlyMagneticModes) {
    for (std::uint8_t m = 0; m <= static_cast<std::uint8_t>(AdcsMode::INERTIAL); ++m) {
        const AdcsMode mode = static_cast<AdcsMode>(m);
        EXPECT_EQ(allowed(SystemMode::SAFE, mode), mode == AdcsMode::DETUMBLE || mode == AdcsMode::SUN_SAFE);
        EXPECT_FALSE(allowed(SystemMode::SAFE, mode) && wheel_mode(mode));
    }
    // static_assert: checked by the compiler, because the tables are constexpr
    static_assert(entry_mode(SystemMode::NOMINAL) == AdcsMode::NADIR);
    static_assert(!pointing_mode(AdcsMode::CALIBRATION) && wheel_mode(AdcsMode::CALIBRATION));
}

}  // namespace
}  // namespace ngc
