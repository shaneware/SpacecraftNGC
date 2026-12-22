// Attitude math: fixed-size vectors and matrices, quaternions, small helpers.
// Mirrors spacecraft_ngc/utils/quaternions.py, so the C++ and Python flight software
// compute the same numbers in the same order.
#pragma once

#include <array>
#include <cmath>

#include <Eigen/Dense>

namespace ngc {

// Fixed-size Eigen types.  Their size is part of the type, so they live inside the
// object that owns them or on the stack and never allocate heap memory.  Flight code
// avoids the heap after start-up: an allocation can fail, or take an unbounded time
// when memory is fragmented.  Eigen::MatrixXd (dynamic size) does allocate: avoid it.
using Vec3 = Eigen::Vector3d;
using Vec4 = Eigen::Vector4d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat3 = Eigen::Matrix3d;
using Mat4 = Eigen::Matrix4d;
using Mat6 = Eigen::Matrix<double, 6, 6>;
using Mat36 = Eigen::Matrix<double, 3, 6>;   // 3 rows, 6 columns: a measurement Jacobian H
using Mat63 = Eigen::Matrix<double, 6, 3>;   // a Kalman gain K

// Unit quaternion, scalar last: q = [x y z w] = [n̂·sin(θ/2), cos(θ/2)] for a rotation θ
// about the unit axis n̂.  Attitude quaternions here rotate body vectors into ECI.
// Kept as a plain Vec4 in the wire format's order.
// Trap: Eigen::Quaterniond's constructor takes (w, x, y, z), but it stores and returns
// coeffs() as (x, y, z, w).  Mixing the two orders gives a different rotation and no
// error.
using Quat = Vec4;

// Pass Eigen objects by const reference, not by value.  A copy costs time, and before
// C++17 a by-value fixed-size vectorizable type (Vec4, Mat4, Mat6) could be misaligned,
// which crashes SIMD loads.

inline Quat identity_quat() { return Quat(0.0, 0.0, 0.0, 1.0); }

// Copy a wire-format array into an Eigen vector.  Eigen::Map would view the array's
// memory without copying, but a Map is only valid while the array exists; a copy of
// 3 or 4 doubles is cheap and has no such lifetime rule.
inline Vec3 vec3(const std::array<double, 3>& a) { return Vec3(a[0], a[1], a[2]); }
inline Quat quat(const std::array<double, 4>& a) { return Quat(a[0], a[1], a[2], a[3]); }

// The other direction.  The template takes any Eigen expression with N elements.
template <std::size_t N, typename Derived>
void store(const Eigen::MatrixBase<Derived>& v, std::array<double, N>& out) {
    for (std::size_t i = 0; i < N; ++i) out[i] = v(static_cast<Eigen::Index>(i));
}

// [v×]: the matrix with skew(v) * x == v.cross(x).  Turns a cross product into a matrix
// product, which linearization needs (the MEKF's Jacobians).
inline Mat3 skew(const Vec3& v) {
    Mat3 m;
    // operator<< fills row by row, so the layout reads like the matrix.
    m << 0.0, -v.z(), v.y(),
         v.z(), 0.0, -v.x(),
         -v.y(), v.x(), 0.0;
    return m;
}

// q1 ⊗ q2 (Hamilton product): apply q2 first, then q1.
inline Quat quat_mult(const Quat& q1, const Quat& q2) {
    const double x1 = q1(0), y1 = q1(1), z1 = q1(2), w1 = q1(3);
    const double x2 = q2(0), y2 = q2(1), z2 = q2(2), w2 = q2(3);
    return Quat(w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
                w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2);
}

// Conjugate: the inverse rotation, for a unit quaternion.
inline Quat quat_conj(const Quat& q) { return Quat(-q(0), -q(1), -q(2), q(3)); }

inline Quat quat_normalize(const Quat& q) {
    const double n = q.norm();
    if (n < 1e-12) return identity_quat();   // no direction to keep: return no rotation
    return q / n;
}

// Body → ECI: v' = q ⊗ [v, 0] ⊗ q*.
inline Vec3 quat_rotate(const Quat& q, const Vec3& v) {
    const Quat vq(v.x(), v.y(), v.z(), 0.0);
    return quat_mult(quat_mult(q, vq), quat_conj(q)).head<3>();
}

// ECI → body: rotate by the inverse.
inline Vec3 quat_rotate_inv(const Quat& q, const Vec3& v) { return quat_rotate(quat_conj(q), v); }

// Quaternion of a rotation vector φ (axis × angle, rad): [φ̂·sin(|φ|/2), cos(|φ|/2)].
inline Quat small_rotation(const Vec3& rotvec) {
    const double angle = rotvec.norm();
    if (angle < 1e-15) return identity_quat();
    const Vec3 axis = rotvec / angle;
    const double s = std::sin(angle / 2.0);
    return Quat(axis.x() * s, axis.y() * s, axis.z() * s, std::cos(angle / 2.0));
}

// Rotation matrix (body → ECI) to quaternion, Shepperd's method: compute the largest of
// |w|, |x|, |y|, |z| from the diagonal first, then the rest from the off-diagonal terms.
// Dividing by the largest component avoids dividing by a number near zero.
inline Quat dcm_to_quat(const Mat3& R) {
    const double trace = R(0, 0) + R(1, 1) + R(2, 2);
    double x, y, z, w;
    if (trace > 0.0) {
        const double s = 0.5 / std::sqrt(trace + 1.0);
        w = 0.25 / s;
        x = (R(2, 1) - R(1, 2)) * s;
        y = (R(0, 2) - R(2, 0)) * s;
        z = (R(1, 0) - R(0, 1)) * s;
    } else if (R(0, 0) > R(1, 1) && R(0, 0) > R(2, 2)) {
        const double s = 2.0 * std::sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2));
        w = (R(2, 1) - R(1, 2)) / s;
        x = 0.25 * s;
        y = (R(0, 1) + R(1, 0)) / s;
        z = (R(0, 2) + R(2, 0)) / s;
    } else if (R(1, 1) > R(2, 2)) {
        const double s = 2.0 * std::sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2));
        w = (R(0, 2) - R(2, 0)) / s;
        x = (R(0, 1) + R(1, 0)) / s;
        y = 0.25 * s;
        z = (R(1, 2) + R(2, 1)) / s;
    } else {
        const double s = 2.0 * std::sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1));
        w = (R(1, 0) - R(0, 1)) / s;
        x = (R(0, 2) + R(2, 0)) / s;
        y = (R(1, 2) + R(2, 1)) / s;
        z = 0.25 * s;
    }
    return quat_normalize(Quat(x, y, z, w));
}

// Scale v down to length `limit` if it is longer; keeps its direction.
inline Vec3 clip_norm(const Vec3& v, double limit) {
    const double n = v.norm();
    return n > limit ? Vec3(v * (limit / n)) : v;
    // Vec3(...) matters: without it the two branches have different types (a scaled
    // expression and a Vec3) and the ternary operator does not compile.
}

inline Vec3 unit(const Vec3& v) { return v / v.norm(); }

}  // namespace ngc
