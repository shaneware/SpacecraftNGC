#include "ngc/attitude_determination.hpp"

#include <array>
#include <optional>

namespace ngc {

namespace {

// Orthonormal triad t1 = v1/|v1|, t2 = (v1 × v2)/|v1 × v2|, t3 = t1 × t2, as columns.
// std::optional holds either a value or nothing: here, nothing for parallel vectors.  It
// stores the value inline, with no heap allocation.
std::optional<Mat3> triad_frame(const Vec3& v1, const Vec3& v2) {
    const Vec3 t1 = v1 / (v1.norm() + 1e-20);
    const Vec3 cross = v1.cross(v2);
    const double c = cross.norm();
    if (c < 1e-10) return std::nullopt;
    const Vec3 t2 = cross / c;
    Mat3 M;
    M.col(0) = t1;
    M.col(1) = t2;
    M.col(2) = t1.cross(t2);
    return M;
}

}  // namespace

Quat triad(const Vec3& r1, const Vec3& r2, const Vec3& b1, const Vec3& b2) {
    const std::optional<Mat3> MI = triad_frame(r1, r2), MB = triad_frame(b1, b2);
    if (!MI || !MB) return identity_quat();
    // M_I = A M_B with A body → ECI.  M_B is orthonormal, so M_B⁻¹ = M_Bᵀ.
    return dcm_to_quat(*MI * MB->transpose());
}

Quat quest(std::span<const Vec3> ref_eci, std::span<const Vec3> body, std::span<const double> weights) {
    double w_sum = 0.0;
    for (const double w : weights) w_sum += w;
    // Attitude profile matrix B = Σ w_i b_i r_iᵀ.  Its form follows from writing Wahba's
    // loss as 1 − trace(A Bᵀ) for unit vectors and normalized weights.
    Mat3 B = Mat3::Zero();
    for (std::size_t i = 0; i < ref_eci.size(); ++i) {
        const Vec3 b = body[i] / (body[i].norm() + 1e-20);
        const Vec3 r = ref_eci[i] / (ref_eci[i].norm() + 1e-20);
        B += (weights[i] / w_sum) * b * r.transpose();   // a 3×1 times 1×3 is the outer product
    }
    const double sigma = B.trace();
    const Mat3 S = B + B.transpose();
    const Vec3 z(B(1, 2) - B(2, 1), B(2, 0) - B(0, 2), B(0, 1) - B(1, 0));
    // Davenport's K, for a quaternion ordered [w x y z]:
    //   K = [ σ   zᵀ       ]
    //       [ z   S − σ I  ]
    // The loss is minimized by the eigenvector of K with the largest eigenvalue.
    Mat4 K;
    K(0, 0) = sigma;
    K.block<1, 3>(0, 1) = z.transpose();
    K.block<3, 1>(1, 0) = z;
    K.block<3, 3>(1, 1) = S - sigma * Mat3::Identity();
    // K is symmetric, so the symmetric solver applies: real eigenvalues, orthonormal
    // eigenvectors, eigenvalues in increasing order.  The solver of a fixed-size matrix
    // keeps its workspace inside itself, so it does not allocate.
    const Eigen::SelfAdjointEigenSolver<Mat4> eig(K);
    const Vec4 v = eig.eigenvectors().col(3);   // [w x y z], for the largest eigenvalue
    // Either sign of an eigenvector is valid.  q and −q are the same rotation.
    return quat_normalize(Quat(v(1), v(2), v(3), v(0)));
}

Quat quest_sun_mag(const Vec3& s_eci, const Vec3& B_eci, const Vec3& s_body, const Vec3& B_body) {
    const std::array<Vec3, 2> ref{s_eci, unit(B_eci)};
    const std::array<Vec3, 2> body{s_body, unit(B_body)};
    const std::array<double, 2> w{0.7, 0.3};
    return quest(ref, body, w);   // std::array converts to std::span implicitly
}

Mat3 vector_attitude_covariance(std::span<const Vec3> body_unit, std::span<const double> sigmas_rad) {
    Mat3 F = Mat3::Zero();   // information matrix: the inverse of the covariance
    for (std::size_t i = 0; i < body_unit.size(); ++i) {
        const Vec3& b = body_unit[i];
        F += (Mat3::Identity() - b * b.transpose()) / (sigmas_rad[i] * sigmas_rad[i]);
    }
    // .inverse() of a fixed 3×3 uses the closed-form cofactor formula: fast, no allocation.
    return F.inverse();
}

}  // namespace ngc
