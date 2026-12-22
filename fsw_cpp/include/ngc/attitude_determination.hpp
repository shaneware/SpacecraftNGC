// Attitude from vector pairs: TRIAD and QUEST.  Both solve Wahba's problem: find the
// rotation A that best maps reference vectors r_i (known in ECI) onto the same vectors
// b_i measured in body axes.  Mirrors spacecraft_ngc/control/attitude_determination.py.
#pragma once

#include <span>

#include "ngc/math.hpp"

namespace ngc {

// TRIAD: build an orthonormal triad from each pair (r1, r2) and (b1, b2), and rotate one
// triad onto the other.  r1 and b1 are matched exactly, so pass the more accurate vector
// first.  Returns identity if either pair is parallel (no attitude information).
Quat triad(const Vec3& r1, const Vec3& r2, const Vec3& b1, const Vec3& b2);

// QUEST (Davenport's q-method): the optimal quaternion is the eigenvector of Davenport's
// 4×4 matrix K with the largest eigenvalue.  Uses every vector, weighted.
//
// std::span (C++20) is a view: a pointer and a length.  It accepts a std::array, a C
// array or a std::vector without copying.  It does not own the data, so the data must
// outlive the span.
Quat quest(std::span<const Vec3> ref_eci, std::span<const Vec3> body, std::span<const double> weights);

// QUEST on the Sun and field, trusting the sun sensor more (weights 0.7 / 0.3).
Quat quest_sun_mag(const Vec3& s_eci, const Vec3& B_eci, const Vec3& s_body, const Vec3& B_body);

// Attitude-error covariance of a fix from unit vectors b_i with direction errors σ_i:
//   P = (Σ (I − b_i b_iᵀ) / σ_i²)⁻¹
// (I − b bᵀ) projects onto the plane normal to b: a vector says nothing about rotation
// about itself.  At least two non-parallel vectors are needed, or the sum is singular.
Mat3 vector_attitude_covariance(std::span<const Vec3> body_unit, std::span<const double> sigmas_rad);

}  // namespace ngc
