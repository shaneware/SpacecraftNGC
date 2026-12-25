// Onboard navigation: the 9-state orbit filter, driven by synthetic fixes of an exact orbit
// (gravity with J2, the filter's own model).  Mirrors tests/test_navigation.py.
#include <cmath>

#include <gtest/gtest.h>

#include "ngc/ephemeris.hpp"
#include "ngc/guidance.hpp"
#include "ngc/navigation.hpp"

namespace ngc {
namespace {

constexpr double kEpoch = 2460000.5;
constexpr double kLatency = 0.1;

FswParams nav_params() {
    FswParams p;
    p.epoch_jd = kEpoch;
    p.nav_kind = NavKind::GNSS_EKF;
    p.nav_sigma_r0 = 1000.0;
    p.nav_sigma_v0 = 1.0;
    p.nav_sigma_r = 0.5;          // the OEM719 model: white 0.5 m, slow 1.5 m over 600 s
    p.nav_sigma_v = 0.03;
    p.nav_sigma_b = 1.5;
    p.nav_tau_b = 600.0;
    p.nav_pdop_ref = 1.5;
    p.nav_accel_noise = 1e-5;
    p.nav_gate = 22.5;
    p.nav_fix_timeout = 10.0;
    p.nav_reset_fixes = 60;
    return p;
}

// A 600 km sun-synchronous-like orbit, exact to the filter's own propagator.
struct Orbit {
    Vec3 r{6978137.0, 0.0, 0.0};
    Vec3 v{0.0, -1033.0, 7480.0};
    double t{0.0};

    void advance(double dt) {
        predict(r, v, dt);
        t += dt;
    }
    // The receiver's report: Earth-fixed, of the position kLatency ago, plus an offset.
    SensorFrame frame(const Vec3& offset = Vec3::Zero(), double latency = kLatency) const {
        Vec3 rf = r, vf = v;
        predict(rf, vf, -latency);
        const double th = gmst_rad(kEpoch + (t - latency) / 86400.0);
        const double c = std::cos(th), s = std::sin(th);
        const Vec3 re(c * rf.x() + s * rf.y(), -s * rf.x() + c * rf.y(), rf.z());   // ECEF = Rz(θ)ᵀ ECI
        const Vec3 ve = Vec3(c * vf.x() + s * vf.y(), -s * vf.x() + c * vf.y(), vf.z()) -
                        kEarthRate * Vec3::UnitZ().cross(re);
        SensorFrame f;
        f.t = t;
        f.gnss_valid = f.gnss_fresh = true;
        f.gnss_t = t - latency;
        f.gnss_sats = 12;
        f.gnss_pdop = 1.5;
        store(re + offset, f.gnss_r);
        store(ve, f.gnss_v);
        return f;
    }
};

TEST(Navigation, EarthFixedAndBack) {
    Orbit o;
    const SensorFrame f = o.frame(Vec3::Zero(), 0.0);
    Vec3 r, v;
    fix_to_eci(vec3(f.gnss_r), vec3(f.gnss_v), f.gnss_t, kEpoch, r, v);
    EXPECT_LT((r - o.r).norm(), 1e-6);
    EXPECT_LT((v - o.v).norm(), 1e-9);
}

TEST(Navigation, ConvergesFromTheUploadedStateVector) {
    FswParams p = nav_params();
    Orbit o;
    store(o.r + Vec3(600.0, -300.0, 200.0), p.nav_r0);       // the prior: 700 m and 0.5 m/s off
    store(o.v + Vec3(0.3, 0.2, -0.4), p.nav_v0);
    Navigator nav;
    nav.init(p);
    NavSolution s;
    for (int k = 0; k < 300; ++k) {
        o.advance(1.0);
        s = nav.step(o.frame());
    }
    EXPECT_EQ(s.source, KnowledgeSource::NAV_GNSS);
    EXPECT_LT((s.r - o.r).norm(), 0.5);
    EXPECT_LT((s.v - o.v).norm(), 1e-3);
}

// The rest start from a converged filter.
class Converged : public ::testing::Test {
protected:
    void SetUp() override {
        FswParams p = nav_params();
        store(o.r, p.nav_r0);
        store(o.v, p.nav_v0);
        nav.init(p);
        for (int k = 0; k < 300; ++k) {
            o.advance(1.0);
            s = nav.step(o.frame());
        }
    }
    Orbit o;
    Navigator nav;
    NavSolution s;
};

TEST_F(Converged, GateRejectsABadFixThenRestartsOnPersistentOnes) {
    const Vec3 bad(500.0, 0.0, 0.0);
    o.advance(1.0);
    s = nav.step(o.frame(bad));
    EXPECT_EQ(s.rejected, 1);
    ASSERT_EQ(nav.n_events(), 1u);
    EXPECT_EQ(nav.events()[0].kind, FswEvent::NAV_FIX_REJECTED);
    EXPECT_LT((s.r - o.r).norm(), 1.0);                        // the bad fix was not used
    bool reset = false;
    for (int k = 1; k < 60; ++k) {
        o.advance(1.0);
        s = nav.step(o.frame(bad));
        for (std::size_t i = 0; i < nav.n_events(); ++i) reset |= nav.events()[i].kind == FswEvent::NAV_RESET;
    }
    EXPECT_TRUE(reset);
    EXPECT_GT((s.r - o.r).norm(), 400.0);                      // it now believes the receiver
}

TEST_F(Converged, PropagatesThroughAnOutageAndSaysSo) {
    const double sigma0 = s.sigma[0];
    for (int k = 0; k < 600; ++k) {
        o.advance(1.0);
        SensorFrame f;
        f.t = o.t;
        s = nav.step(f);
        // Braces needed: EXPECT_EQ expands to an if/else, and an unbraced `if` around it
        // leaves the compiler unsure which `if` its `else` belongs to (-Wdangling-else).
        if (k == 15) {
            EXPECT_EQ(s.source, KnowledgeSource::NAV_PROPAGATED);
        }
    }
    EXPECT_GT(s.sigma[0], sigma0);                             // the covariance grows
    EXPECT_LT((s.r - o.r).norm(), 5.0);                        // gravity + J2 carry it 10 minutes
    EXPECT_NEAR(s.fix_age, 600.0, 1.0);
}

TEST(Navigation, TruthKindReadsTheTruth) {
    FswParams p = nav_params();
    p.nav_kind = NavKind::TRUTH;
    Navigator nav;
    nav.init(p);
    SensorFrame f;
    f.sim_truth_r = {7e6, 1.0, 2.0};
    const NavSolution s = nav.step(f);
    EXPECT_EQ(s.r, Vec3(7e6, 1.0, 2.0));
    EXPECT_EQ(s.source, KnowledgeSource::TRUTH);
}

}  // namespace
}  // namespace ngc
