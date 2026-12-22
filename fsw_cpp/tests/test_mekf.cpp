// The MEKF learns a constant gyro bias, and one vector cannot fix rotation about itself.
// Mirrors tests/test_mekf.py (FilterMath).
#include <random>

#include <gtest/gtest.h>

#include "ngc/ephemeris.hpp"
#include "ngc/mekf.hpp"

namespace ngc {
namespace {

Vec3 normal3(std::mt19937_64& rng) {
    // std::normal_distribution is specified by the standard but its algorithm is not, so
    // the numbers differ between compilers.  Fine for a statistical test, not for a golden.
    std::normal_distribution<double> n(0.0, 1.0);
    return Vec3(n(rng), n(rng), n(rng));
}

TEST(Mekf, LearnsAConstantBiasFromStarTrackerFixes) {
    std::mt19937_64 rng(1);
    const double dt = 1.0, sigma_g = 1e-4, sigma_star = 1e-4;
    const Vec3 omega = Vec3(0.2, -0.1, 0.05) * kDeg;
    const Vec3 bias = Vec3(0.1, -0.08, 0.06) * kDeg;
    Quat q = identity_quat();
    Mat6 P0 = Mat6::Zero();
    P0.diagonal() << 1e-6, 1e-6, 1e-6, Vec3::Constant(0.2 * kDeg * 0.2 * kDeg);   // diagonal() is writable
    Mekf kf;
    kf.reset(q, P0, sigma_g, 1e-7);
    for (int k = 0; k < 600; ++k) {
        kf.propagate(omega + bias + sigma_g * normal3(rng), dt);
        q = quat_normalize(quat_mult(q, small_rotation(omega * dt)));
        kf.update_attitude(quat_mult(q, small_rotation(sigma_star * normal3(rng))),
                           sigma_star * sigma_star * Mat3::Identity());
    }
    const Vec3 err = kf.b() - bias;
    EXPECT_LT(err.norm(), 1e-3 * kDeg);
    // Within its own 4σ: the filter knows how well it knows the bias.
    const double sigma_b = kf.P().diagonal().tail<3>().cwiseSqrt().maxCoeff();
    EXPECT_LT(err.cwiseAbs().maxCoeff(), 4.0 * sigma_b);
    EXPECT_LT((2.0 * quat_mult(quat_conj(q), kf.q()).head<3>()).norm(), 3e-4);
}

TEST(Mekf, OneVectorCannotCorrectRotationAboutItself) {
    Mekf kf;
    kf.reset(identity_quat(), Mat6::Identity() * 1e-4, 0.0, 0.0);
    const Vec3 b = Vec3::UnitY();
    kf.update_vector(b, b, 1e-8 * Mat3::Identity());
    EXPECT_NEAR(kf.P()(1, 1), 1e-4, 1e-12);   // about the vector: unchanged
    EXPECT_LT(kf.P()(0, 0), 1e-7);            // across it: corrected
    EXPECT_LT(kf.P()(2, 2), 1e-7);
}

TEST(Mekf, CovarianceStaysSymmetricOverManySteps) {
    Mekf kf;
    kf.reset(identity_quat(), Mat6::Identity() * 1e-4, 1e-4, 1e-7);
    for (int k = 0; k < 2000; ++k) {
        kf.propagate(Vec3(0.01, -0.02, 0.03), 0.1);
        if (k % 10 == 0) kf.update_vector(unit(Vec3(1.0, 2.0, 3.0)), unit(Vec3(1.0, 2.0, 3.0)), 1e-6 * Mat3::Identity());
    }
    EXPECT_EQ(kf.P(), kf.P().transpose());   // exactly: symmetrize() runs after every change
    // Positive definite: a Cholesky factorization (LLT) succeeds only then.
    EXPECT_EQ(kf.P().llt().info(), Eigen::Success);
}

}  // namespace
}  // namespace ngc
