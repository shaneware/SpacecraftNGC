// Attitude math: quaternion identities and conversions (mirrors utils/quaternions.py).
#include <gtest/gtest.h>

#include "ngc/ephemeris.hpp"
#include "ngc/math.hpp"

namespace ngc {
namespace {

// Rotation matrix with columns = the body axes in ECI: R e_i = q ⊗ e_i ⊗ q*.
Mat3 dcm(const Quat& q) {
    Mat3 R;
    for (Eigen::Index i = 0; i < 3; ++i) R.col(i) = quat_rotate(q, Vec3::Unit(i));
    return R;
}

// Two quaternions are the same rotation if q1 = ±q2.
double rotation_distance(const Quat& a, const Quat& b) { return std::min((a - b).norm(), (a + b).norm()); }

TEST(Quaternion, ProductWithConjugateIsIdentity) {
    const Quat q = quat_normalize(Quat(0.3, -0.2, 0.5, 0.7));
    EXPECT_LT((quat_mult(q, quat_conj(q)) - identity_quat()).norm(), 1e-15);
}

TEST(Quaternion, QuarterTurnAboutZTakesXToY) {
    const Quat q = small_rotation(Vec3(0.0, 0.0, kPi / 2.0));
    EXPECT_LT((quat_rotate(q, Vec3::UnitX()) - Vec3::UnitY()).norm(), 1e-15);
}

TEST(Quaternion, RotateInverseUndoesRotate) {
    const Quat q = quat_normalize(Quat(-0.1, 0.4, 0.2, 0.9));
    const Vec3 v(1.0, -2.0, 0.5);
    EXPECT_LT((quat_rotate_inv(q, quat_rotate(q, v)) - v).norm(), 1e-14);
}

TEST(Quaternion, ProductOrderIsSecondThenFirst) {
    // q1 ⊗ q2 applies q2 first: x →(z 90°)→ y →(x 90°)→ z.
    const Quat qz = small_rotation(Vec3(0.0, 0.0, kPi / 2.0));
    const Quat qx = small_rotation(Vec3(kPi / 2.0, 0.0, 0.0));
    EXPECT_LT((quat_rotate(quat_mult(qx, qz), Vec3::UnitX()) - Vec3::UnitZ()).norm(), 1e-15);
}

TEST(Quaternion, DcmRoundTripInEveryShepperdBranch) {
    // One case per branch: trace > 0, and each of x, y, z largest.
    const Quat cases[] = {quat_normalize(Quat(0.1, 0.2, 0.3, 0.9)), quat_normalize(Quat(0.9, 0.1, 0.2, 0.1)),
                          quat_normalize(Quat(0.1, 0.9, 0.2, 0.1)), quat_normalize(Quat(0.1, 0.2, 0.9, 0.1))};
    for (const Quat& q : cases) EXPECT_LT(rotation_distance(dcm_to_quat(dcm(q)), q), 1e-14);
}

TEST(Skew, MatrixProductIsCrossProduct) {
    const Vec3 a(1.0, 2.0, 3.0), b(-0.5, 4.0, 0.25);
    EXPECT_LT((skew(a) * b - a.cross(b)).norm(), 1e-15);
}

TEST(ClipNorm, KeepsDirectionAndLimitsLength) {
    const Vec3 v(3.0, 4.0, 0.0);
    EXPECT_DOUBLE_EQ(clip_norm(v, 1.0).norm(), 1.0);
    EXPECT_LT((clip_norm(v, 1.0) - v / 5.0).norm(), 1e-15);
    EXPECT_EQ(clip_norm(v, 10.0), v);
}

TEST(Ephemeris, PositiveModMatchesPython) {
    EXPECT_DOUBLE_EQ(positive_mod(-1.0, 360.0), 359.0);
    EXPECT_DOUBLE_EQ(positive_mod(361.0, 360.0), 1.0);
}

TEST(Ephemeris, SunNearTheVernalEquinoxPointsAlongX) {
    // 2000-03-20 07:35 UT, the March equinox: the Sun crosses the equator toward +X.
    const double jd = 2451623.816;
    const Vec3 s = sun_vector_eci(0.0, jd);
    EXPECT_NEAR(s.norm(), 1.0, 1e-15);
    EXPECT_GT(s.x(), 0.9999);
    EXPECT_LT(std::abs(s.z()), 0.005);
}

}  // namespace
}  // namespace ngc
