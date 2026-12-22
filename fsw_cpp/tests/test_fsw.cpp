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

// A frame at step k: a slow spin, every sensor valid, the star tracker every 5th step.
SensorFrame frame(int k) {
    SensorFrame f;
    f.t = k;
    const Quat q = small_rotation(Vec3(0.001, -0.002, 0.0015) * k);
    store(q, f.sim_truth_q);
    f.imu_valid = f.imu_fresh = true;
    f.imu_omega = {0.001 + 1e-5, -0.002, 0.0015};
    f.gnss_r = {6.9e6, 0.0, 0.0};
    // The field the onboard model predicts, so the magnetometer agrees with the reference.
    OnboardField field;
    EXPECT_TRUE(field.init(mekf_params()));
    f.mag_valid = f.mag_fresh = true;
    store(quat_rotate_inv(q, field.eci(vec3(f.gnss_r), f.t)), f.mag_B);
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

    EXPECT_EQ(fsw.init(mekf_params()), InitStatus::OK);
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
                                         ControlLawKind::CAL_MANEUVER}) {
            FswParams p = mekf_params();
            p.estimator = est;
            p.control = law;
            p.ctrl_period = 120.0;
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

}  // namespace
}  // namespace ngc
