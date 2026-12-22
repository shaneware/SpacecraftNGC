// TRIAD and QUEST recover a known attitude from noiseless vectors.
#include <array>

#include <gtest/gtest.h>

#include "ngc/attitude_determination.hpp"

namespace ngc {
namespace {

double rotation_distance(const Quat& a, const Quat& b) { return std::min((a - b).norm(), (a + b).norm()); }

struct Scene {
    Quat q = quat_normalize(Quat(0.2, -0.4, 0.1, 0.85));   // true body → ECI
    Vec3 s_eci = unit(Vec3(0.3, 0.9, 0.2));
    Vec3 B_eci = Vec3(-1.5e-5, 2.0e-5, 3.0e-5);
    Vec3 s_body() const { return quat_rotate_inv(q, s_eci); }
    Vec3 B_body() const { return quat_rotate_inv(q, B_eci); }
};

TEST(Triad, RecoversTheAttitude) {
    const Scene s;
    EXPECT_LT(rotation_distance(triad(s.s_eci, s.B_eci, s.s_body(), s.B_body()), s.q), 1e-12);
}

TEST(Triad, ParallelVectorsGiveIdentity) {
    const Vec3 v(1.0, 0.0, 0.0);
    EXPECT_EQ(triad(v, 2.0 * v, v, v), identity_quat());
}

TEST(Quest, RecoversTheAttitude) {
    const Scene s;
    EXPECT_LT(rotation_distance(quest_sun_mag(s.s_eci, s.B_eci, s.s_body(), s.B_body()), s.q), 1e-12);
}

TEST(VectorCovariance, TwoOrthogonalVectorsGiveTheExpectedAxes) {
    // b1 = x with σ1, b2 = y with σ2.  Rotation about z is seen by both vectors:
    // 1/P_zz = 1/σ1² + 1/σ2².  About x only b2 sees it: P_xx = σ2².  About y: P_yy = σ1².
    const std::array<Vec3, 2> b{Vec3::UnitX(), Vec3::UnitY()};
    const std::array<double, 2> sigma{0.01, 0.02};
    const Mat3 P = vector_attitude_covariance(b, sigma);
    EXPECT_NEAR(P(0, 0), 0.02 * 0.02, 1e-15);
    EXPECT_NEAR(P(1, 1), 0.01 * 0.01, 1e-15);
    EXPECT_NEAR(P(2, 2), 1.0 / (1.0 / 1e-4 + 1.0 / 4e-4), 1e-15);
}

}  // namespace
}  // namespace ngc
