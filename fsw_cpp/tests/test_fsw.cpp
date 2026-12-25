// The flight software as a whole: it refuses bad tables, it is deterministic, and it
// allocates no heap memory once initialized.
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <new>

#include <gtest/gtest.h>

#include "ngc/ephemeris.hpp"
#include "ngc/fsw.hpp"

// --------------------------------------------------------------------------- allocation counter
// Replacing the global operator new and delete is allowed by the standard: every `new` in
// this test program, including those inside the standard library, comes here.  The
// counter runs only while g_counting is set, so GoogleTest's own allocations do not count.
// std::atomic: GoogleTest may start threads, and a plain int updated from two threads
// is a data race (undefined behaviour).
//
// GCC's -Wmismatched-new-delete reports free() on memory from `new`.  It does not know that
// this file also replaces `new` with malloc(), so here the warning is wrong; it is switched
// off for this file only.
#pragma GCC diagnostic ignored "-Wmismatched-new-delete"
namespace {
std::atomic<bool> g_counting{false};
std::atomic<long> g_allocations{0};
}  // namespace

void* operator new(std::size_t size) {
    if (g_counting) ++g_allocations;
    if (void* p = std::malloc(size == 0 ? 1 : size)) return p;
    throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
// Eigen and C++17 also use the aligned forms for over-aligned types; route them too.
void* operator new(std::size_t size, std::align_val_t align) {
    if (g_counting) ++g_allocations;
    const std::size_t a = static_cast<std::size_t>(align);
    if (void* p = std::aligned_alloc(a, (size + a - 1) / a * a)) return p;
    throw std::bad_alloc();
}
void operator delete(void* p, std::align_val_t) noexcept { std::free(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { std::free(p); }

namespace ngc {
namespace {

// An MEKF with every sensor, the wheel PD law, and the IGRF dipole as the onboard field.
// PID gains for the test inertia, as the ground's pole placement would give them
// (ωn = 0.1 rad/s, ζ = 0.7, integral pole 0.025 rad/s), and the wheel limits.
void set_pointing_gains(FswParams& p) {
    const double c_p = 0.01 + 2 * 0.7 * 0.1 * 0.025, c_i = 0.01 * 0.025, c_d = 2 * 0.7 * 0.1 + 0.025;
    for (std::size_t i = 0; i < 9; ++i) {
        p.wp_Kp[i] = c_p * p.inertia[i];
        p.wp_Ki[i] = c_i * p.inertia[i];
        p.wp_Kd[i] = c_d * p.inertia[i];
    }
    p.wp_p_limit = c_d * 0.05 * 0.5 * kDeg;   // σ_min(Kd)·ω_max for the smallest inertia
    p.wp_i_zone = 1.0 * kDeg;
    p.wp_i_max = 1e-4;
    p.wp_tau_sat = 0.007;
    p.wp_dump = 5e-4;
    p.wp_m_max = 0.2;
}

FswParams mekf_params() {
    FswParams p;
    p.dt = 1.0;
    p.epoch_jd = 2460000.5;
    p.inertia = {0.1, 0.0, 0.0, 0.0, 0.12, 0.0, 0.0, 0.0, 0.05};
    p.n_wheels = 3;
    p.wheel_axes = {1, 0, 0, 0, 1, 0, 0, 0, 1};   // remaining entries are zero-initialized
    p.estimator = EstimatorKind::MEKF;
    p.mekf_use_star = p.mekf_use_sun = p.mekf_use_mag = true;
    p.mekf_sigma_v = 1e-4;
    p.mekf_sigma_u = 1e-8;
    p.mekf_bias_var0 = 1e-6;
    for (std::size_t i = 0; i < 3; ++i) p.mekf_R_star[4 * i] = 1e-9;   // 4·i: the diagonal of a row-major 3×3
    p.mekf_sun_sigma = 0.01;
    p.mekf_mag_sigma = 0.01;
    p.field_model = FieldModelKind::IGRF;
    p.igrf_nmax = 1;
    p.igrf_g[(IGRF_NMAX + 1) * 1 + 0] = -29404.8;
    p.control = ControlLawKind::PD_WHEELS;
    p.ctrl_kp = 2e-3;
    p.ctrl_kd = 1.2e-2;
    p.ctrl_gain = 5e-4;
    p.ctrl_m_max = 0.2;
    p.ctrl_rate = 0.01;
    return p;
}

// The same, with the mode manager on: NOMINAL nadir pointing on the RefSat-6 layout.
FswParams mode_params() {
    FswParams p = mekf_params();
    p.n_rods = 3;
    p.rod_axes = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    p.rod_m_max = {0.2, 0.2, 0.2};
    p.wheel_tau_max = {0.007, 0.007, 0.007};
    p.wheel_h_max = {0.05, 0.05, 0.05};
    p.modes_enabled = true;
    p.initial_system_mode = SystemMode::NOMINAL;
    p.initial_adcs_mode = AdcsMode::NADIR;
    p.array_axis = {0, 1, 0};
    p.payload_axis = {0, 0, -1};
    p.payload_track_axis = {1, 0, 0};
    p.has_star_tracker = true;
    p.star_axis = {0.0, -std::sin(40 * kDeg), std::cos(40 * kDeg)};
    p.star_sun_excl = 45 * kDeg;
    p.star_earth_excl = 25 * kDeg;
    p.payload_sun_excl = 30 * kDeg;
    p.detumble_exit_rate = 0.5 * kDeg;
    p.detumble_exit_time = 60.0;
    p.detumble_entry_rate = 6 * kDeg;
    p.soc_safe = 0.25;
    p.soc_charge = 0.4;
    p.soc_resume = 0.6;
    p.soc_imaging = 0.5;
    p.bdot_gain = 5e4;
    p.bdot_m_max = 0.2;
    p.ss_gain = 1e5;
    p.ss_kp = 1e-5;
    p.ss_spin = 3 * kDeg;
    p.ss_m_max = 0.2;
    set_pointing_gains(p);
    p.cal_kd = 1.2e-2;
    p.cal_rate = 0.5 * kDeg;
    p.cal_period = 120.0;
    p.slew_rate = 0.5 * kDeg;
    p.slew_accel = 0.05 * kDeg;
    p.max_off_nadir = 30 * kDeg;
    p.imaging_lead = 120.0;
    p.fdir_enabled = true;
    p.fdir_imu_time = 5.0;
    p.fdir_mag_samples = 10;
    p.fdir_star_time = 120.0;
    p.fdir_wheel_time = 10.0;
    // frame() is open loop: its wheels and attitude do not answer the commands, so the wheel
    // and pointing monitors would trip on it.  Their limits are opened here.
    p.fdir_wheel_tol = 1.0;
    p.fdir_rate_limit = 2 * kDeg;
    p.fdir_pointing_limit = kPi;
    p.fdir_pointing_time = 30.0;
    p.fdir_rod_tol = 0.02;
    p.fdir_rod_time = 10.0;
    p.fdir_mag_norm_tol = 0.25;
    p.fdir_mag_norm_time = 30.0;
    p.fdir_star_reset_time = 10.0;
    p.fdir_drag_time = 300.0;
    return p;
}

// A frame at step k: a slow spin, every sensor valid, the star tracker every 5th step.
SensorFrame frame(int k) {
    SensorFrame f;
    f.t = k;
    const Quat q = small_rotation(Vec3(0.001, -0.002, 0.0015) * k);
    store(q, f.sim_truth_q);
    f.imu_valid = f.imu_fresh = true;
    f.imu_omega = {0.001 + 1e-5, -0.002, 0.0015};
    f.sim_truth_r = {6.9e6, 0.0, 0.0};   // the table's default navigation (TRUTH) reads it
    // The field the onboard model predicts, so the magnetometer agrees with the reference.
    OnboardField field;
    EXPECT_TRUE(field.init(mekf_params()));
    f.mag_valid = f.mag_fresh = true;
    store(quat_rotate_inv(q, field.eci(vec3(f.sim_truth_r), f.t)), f.mag_B);
    f.sun_valid = f.sun_fresh = true;
    store(quat_rotate_inv(q, sun_vector_eci(f.t, 2460000.5)), f.sun_s);
    f.star_valid = f.star_fresh = (k % 5 == 0);
    f.star_q = f.sim_truth_q;
    f.n_wheels = 3;
    f.wheel_h = {0.001, -0.002, 0.0005};
    return f;
}

TEST(Fsw, RefusesBadTables) {
    Fsw fsw;
    FswParams p = mekf_params();
    p.dt = 0.0;
    EXPECT_EQ(fsw.init(p), InitStatus::BAD_PERIOD);
    p.dt = std::nan("");
    EXPECT_EQ(fsw.init(p), InitStatus::BAD_PERIOD);

    p = mekf_params();
    p.control = static_cast<ControlLawKind>(200);   // what a corrupted byte unpacks to
    EXPECT_EQ(fsw.init(p), InitStatus::BAD_ENUM);

    p = mekf_params();
    p.n_wheels = MAX_WHEELS + 1;
    EXPECT_EQ(fsw.init(p), InitStatus::TOO_MANY_WHEELS);

    p = mekf_params();
    p.igrf_nmax = 0;
    EXPECT_EQ(fsw.init(p), InitStatus::BAD_IGRF_DEGREE);

    p = mekf_params();
    p.n_rods = MAX_RODS + 1;
    EXPECT_EQ(fsw.init(p), InitStatus::TOO_MANY_RODS);

    p = mode_params();
    p.initial_adcs_mode = AdcsMode::DETUMBLE;   // NOMINAL does not allow it
    EXPECT_EQ(fsw.init(p), InitStatus::BAD_MODE);
    p = mode_params();
    p.slew_accel = 0.0;
    EXPECT_EQ(fsw.init(p), InitStatus::BAD_LIMIT);
    p = mode_params();
    p.fdir_drag_time = 0.0;                      // a filter time constant is a divisor
    EXPECT_EQ(fsw.init(p), InitStatus::BAD_LIMIT);
    p = mode_params();
    p.wp_Ki[4] = std::nan("");                   // a NaN gain would make every torque NaN
    EXPECT_EQ(fsw.init(p), InitStatus::BAD_LIMIT);
    p = mekf_params();
    p.control = ControlLawKind::WHEEL_POINTING;
    set_pointing_gains(p);
    p.wp_i_max = -1.0;
    EXPECT_EQ(fsw.init(p), InitStatus::BAD_LIMIT);

    p = mekf_params();
    p.cal_mag_b[1] = std::nan("");
    EXPECT_EQ(fsw.init(p), InitStatus::BAD_CALIBRATION);
    p = mekf_params();
    p.cal_gyro_dC[0] = -1.0;                     // C = I + dC has a zero row: the x gyro reads nothing
    EXPECT_EQ(fsw.init(p), InitStatus::BAD_CALIBRATION);

    EXPECT_EQ(fsw.init(mekf_params()), InitStatus::OK);
    EXPECT_EQ(fsw.init(mode_params()), InitStatus::OK);
}

// The uploaded calibration corrects the readings before the estimator: the gyro-rate
// estimator passes both through, so the telemetry shows exactly T (B_meas − b) and C ω_meas.
TEST(Fsw, AppliesTheUploadedCalibration) {
    FswParams p = mekf_params();
    p.estimator = EstimatorKind::RATE_FROM_GYRO;
    p.use_gyro = p.use_magnetometer = true;      // read the sensors, not truth
    const Mat3 T = (Mat3() << 1.01, 0.002, 0.0, 0.002, 0.99, -0.001, 0.0, -0.001, 1.003).finished();
    const Mat3 C = (Mat3() << 0.998, 0.0005, 0.0, -0.0005, 1.002, 0.0, 0.0, 0.0, 1.0).finished();
    const Vec3 b(2e-7, -1e-7, 5e-8);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            p.cal_mag_dT[static_cast<std::size_t>(3 * i + j)] = T(i, j) - (i == j);   // row by row
            p.cal_gyro_dC[static_cast<std::size_t>(3 * i + j)] = C(i, j) - (i == j);
        }
    store(b, p.cal_mag_b);
    Fsw fsw;
    ASSERT_EQ(fsw.init(p), InitStatus::OK);
    const SensorFrame f = frame(1);
    ActuatorCommand a;
    Telemetry tlm;
    fsw.step(f, GroundCommand{}, a, tlm);
    EXPECT_LT((vec3(tlm.B_est) - T * (vec3(f.mag_B) - b)).norm(), 1e-15);
    EXPECT_LT((vec3(tlm.omega_est) - C * vec3(f.imu_omega)).norm(), 1e-15);
}

// frame() with a charged battery: the low-power monitor reads eps_soc.
SensorFrame mode_frame(int k) {
    SensorFrame f = frame(k);
    f.eps_soc = 0.8;
    return f;
}

TEST(Modes, ImuSilenceIsolatesTheImuAndGoesSafe) {
    Fsw fsw;
    ASSERT_EQ(fsw.init(mode_params()), InitStatus::OK);
    Telemetry t;
    ActuatorCommand u;
    bool tripped = false;
    for (int k = 0; k < 120; ++k) {
        SensorFrame f = mode_frame(k);
        if (k >= 100) f.imu_valid = f.imu_fresh = false;
        fsw.step(f, GroundCommand{}, u, t);
        for (std::size_t i = 0; i < EVENTS; ++i)
            tripped = tripped || (t.event_kind[i] == FswEvent::FAULT &&
                                  t.event_arg[i] == static_cast<std::uint8_t>(Monitor::IMU_NO_DATA));
        // Braces: ASSERT_EQ expands to an if/else, and an unbraced if around it is ambiguous.
        if (k == 99) {
            ASSERT_EQ(t.system_mode, SystemMode::NOMINAL);
        }
    }
    EXPECT_TRUE(tripped);
    EXPECT_EQ(t.system_mode, SystemMode::SAFE);
    EXPECT_TRUE(t.unit_failed[static_cast<std::size_t>(Unit::IMU)]);
    for (std::size_t i = 0; i < 3; ++i) EXPECT_LE(std::abs(u.wheel_motor_torque[i]), 1e-4);   // spin-down only
}

TEST(Modes, CommandsAreAcknowledged) {
    Fsw fsw;
    ASSERT_EQ(fsw.init(mode_params()), InitStatus::OK);
    GroundCommand c;
    c.has_command = true;
    c.cmd_seq = 7;
    c.opcode = Opcode::SET_ADCS_MODE;
    c.adcs_mode = AdcsMode::SUN_POINT;
    ActuatorCommand u;
    Telemetry t;
    fsw.step(mode_frame(0), GroundCommand{}, u, t);
    fsw.step(mode_frame(1), c, u, t);
    EXPECT_EQ(t.cmd_last_seq, 7);
    EXPECT_EQ(t.cmd_last_status, CommandStatus::EXECUTED);
    EXPECT_EQ(t.adcs_mode, AdcsMode::SUN_POINT);
}

TEST(Fsw, SameInputsGiveTheSameOutputBytes) {
    Fsw a, b;
    ASSERT_EQ(a.init(mekf_params()), InitStatus::OK);
    ASSERT_EQ(b.init(mekf_params()), InitStatus::OK);
    for (int k = 0; k < 200; ++k) {
        const SensorFrame f = frame(k);
        ActuatorCommand ua, ub;
        Telemetry ta, tb;
        a.step(f, GroundCommand{}, ua, ta);
        b.step(f, GroundCommand{}, ub, tb);
        std::array<std::uint8_t, Telemetry::kWireSize> wa{}, wb{};
        pack(ta, wa.data());
        pack(tb, wb.data());
        ASSERT_EQ(wa, wb) << "step " << k;
    }
}

TEST(Fsw, MekfConvergesOnTheSyntheticSpin) {
    Fsw fsw;
    ASSERT_EQ(fsw.init(mekf_params()), InitStatus::OK);
    Telemetry t;
    for (int k = 0; k < 600; ++k) {
        ActuatorCommand u;
        fsw.step(frame(k), GroundCommand{}, u, t);
    }
    EXPECT_TRUE(t.has_cov);
    EXPECT_NEAR(t.bias_est[0], 1e-5, 2e-7);   // frame() adds a 1e-5 rad/s bias on x
    EXPECT_EQ(t.q_source, KnowledgeSource::MEKF_SUN);   // step 599: no star fix, Sun after field
}

// The counter itself must work, or the next test proves nothing.  The pointer goes into a
// volatile variable: since C++14 a compiler may remove a new/delete pair whose result is
// never observed.
TEST(AllocationCounter, CountsAHeapAllocation) {
    static int* volatile sink = nullptr;
    g_allocations = 0;
    g_counting = true;
    sink = new int(7);
    g_counting = false;
    delete sink;
    EXPECT_EQ(g_allocations.load(), 1);
}

TEST(Fsw, AllocatesNothingAfterInit) {
    // Flight rule: memory is allocated at start-up only.  A step that allocates can fail or
    // stall in flight, so this test fails on the first allocation.
    for (const EstimatorKind est : {EstimatorKind::PERFECT, EstimatorKind::RATE_FROM_GYRO, EstimatorKind::MEKF}) {
        for (const ControlLawKind law : {ControlLawKind::FREE_TUMBLE, ControlLawKind::BDOT, ControlLawKind::RATE_DAMPING,
                                         ControlLawKind::PD_MAGNETIC, ControlLawKind::PD_WHEELS,
                                         ControlLawKind::CAL_MANEUVER, ControlLawKind::SUN_SAFE,
                                         ControlLawKind::WHEEL_POINTING}) {
            FswParams p = mekf_params();
            p.estimator = est;
            p.control = law;
            p.ctrl_period = 120.0;
            set_pointing_gains(p);
            Fsw fsw;
            ASSERT_EQ(fsw.init(p), InitStatus::OK);
            ActuatorCommand u;
            Telemetry t;
            g_allocations = 0;
            g_counting = true;
            for (int k = 0; k < 300; ++k) fsw.step(frame(k), GroundCommand{}, u, t);
            g_counting = false;
            EXPECT_EQ(g_allocations.load(), 0) << "estimator " << static_cast<int>(est) << ", law "
                                               << static_cast<int>(law);
        }
    }
}

TEST(Modes, AllocateNothingAfterInit) {
    // The mode manager too: commands, slews, guidance and the monitors all run on fixed-size
    // storage.  The script switches modes and sends a command of each kind.  Navigation runs
    // its filter on fixes that disagree with its prior, so it rejects, resets and updates.
    FswParams p = mode_params();
    p.nav_kind = NavKind::GNSS_EKF;
    p.nav_r0 = {6.9e6, 0.0, 0.0};
    p.nav_v0 = {0.0, 7.6e3, 0.0};
    p.nav_sigma_r0 = 1000.0;
    p.nav_sigma_v0 = 1.0;
    p.nav_sigma_r = 0.5;
    p.nav_sigma_v = 0.03;
    p.nav_sigma_b = 1.5;
    p.nav_tau_b = 600.0;
    p.nav_pdop_ref = 1.5;
    p.nav_gate = 22.5;
    p.nav_fix_timeout = 10.0;
    p.nav_reset_fixes = 60;
    Fsw fsw;
    ASSERT_EQ(fsw.init(p), InitStatus::OK);
    ActuatorCommand u;
    Telemetry t;
    g_allocations = 0;
    g_counting = true;
    for (int k = 0; k < 400; ++k) {
        GroundCommand c;
        c.has_command = k % 50 == 10;
        c.cmd_seq = static_cast<std::uint8_t>(k);
        const std::array<Opcode, 6> ops{Opcode::SET_ADCS_MODE, Opcode::IMAGE_TARGET, Opcode::SET_INERTIAL_TARGET,
                                        Opcode::START_CALIBRATION, Opcode::CLEAR_FAULTS, Opcode::SET_SYSTEM_MODE};
        c.opcode = ops[static_cast<std::size_t>(k / 50) % ops.size()];
        c.adcs_mode = AdcsMode::SUN_POINT;
        c.system_mode = SystemMode::SAFE;
        c.arg = {10.0, 20.0, 0.0, 60.0};
        SensorFrame f = mode_frame(k);
        if (k > 300) f.imu_valid = false;   // and an FDIR response
        f.gnss_valid = f.gnss_fresh = k % 2 == 0;
        f.gnss_t = f.t - 0.1;
        f.gnss_pdop = 1.5;
        f.gnss_r = {5.0e6, 4.9e6, 0.0};
        fsw.step(f, c, u, t);
    }
    g_counting = false;
    EXPECT_EQ(g_allocations.load(), 0);
}

}  // namespace
}  // namespace ngc
