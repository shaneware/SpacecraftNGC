#include "ngc/guidance.hpp"

#include <algorithm>
#include <cmath>

namespace ngc {

namespace {

Vec3 vec3_at(const std::array<double, 3>& a) { return Vec3(a[0], a[1], a[2]); }

// Velocity relative to the rotating Earth: the direction the ground track runs.
// v_rel = v − ω_E × r, with ω_E along ECI +Z.
Vec3 ground_track_direction(const Vec3& r, const Vec3& v) { return v - kEarthRate * Vec3::UnitZ().cross(r); }

}  // namespace

void GuidanceLayout::init(const FswParams& p) {
    array = vec3_at(p.array_axis);
    payload = vec3_at(p.payload_axis);
    track = vec3_at(p.payload_track_axis);
    star = vec3_at(p.star_axis);
    has_star = p.has_star_tracker;
    star_sun_excl = p.star_sun_excl;
    star_earth_excl = p.star_earth_excl;
    payload_sun_excl = p.payload_sun_excl;
}

double angle_between(const Vec3& a, const Vec3& b) { return std::atan2(a.cross(b).norm(), a.dot(b)); }

Quat two_vector_attitude(const Vec3& b1, const Vec3& e1, const Vec3& b2, const Vec3& e2) {
    // An orthonormal triad in each frame: t1 along the primary, t2 normal to both vectors,
    // t3 completing a right-handed set.  The rotation taking the body triad onto the ECI
    // triad is R = [t1e t2e t3e][t1b t2b t3b]ᵀ (each matrix's columns are the triad).
    const Vec3 t1b = unit(b1);
    const Vec3 t2b = unit(b1.cross(b2));
    const Vec3 t3b = t1b.cross(t2b);
    const Vec3 t1e = unit(e1);
    Vec3 c = e1.cross(e2);
    if (c.norm() < 1e-9 * e1.norm() * e2.norm())   // e2 along e1: any second axis will do
        c = e1.cross(std::abs(t1e.z()) < 0.9 ? Vec3::UnitZ() : Vec3::UnitX());
    const Vec3 t2e = unit(c);
    const Vec3 t3e = t1e.cross(t2e);
    Mat3 E, Bm;
    E << t1e, t2e, t3e;    // comma initializer with vectors fills whole columns
    Bm << t1b, t2b, t3b;
    return dcm_to_quat(E * Bm.transpose());
}

Vec3 site_eci(double lat, double lon, double alt, double t, double epoch_jd) {
    const double ang = lon + gmst_rad(epoch_jd + t / 86400.0);
    const double r = kEarthRadius + alt;
    return r * Vec3(std::cos(lat) * std::cos(ang), std::cos(lat) * std::sin(ang), std::sin(lat));
}

// a = −μ r / |r|³.  std::pow(n, 3.0) rather than n*n*n: Python's ** calls the same pow(),
// and the two can differ in the last bit.
Vec3 accel_two_body(const Vec3& r) { return -kMuEarth / std::pow(r.norm(), 3.0) * r; }

void predict(Vec3& r, Vec3& v, double dt) {
    // Classic fourth-order Runge–Kutta on (ṙ = v, v̇ = a(r)).  Error per step ∝ h⁵; with
    // 10 s steps on a 95 min orbit the position error after an hour is metres.
    const double h_max = 10.0;
    const int n = std::max(1, static_cast<int>(std::ceil(std::abs(dt) / h_max)));
    const double h = dt / n;
    for (int i = 0; i < n; ++i) {
        const Vec3 k1r = v, k1v = accel_two_body(r);
        const Vec3 k2r = v + (0.5 * h) * k1v, k2v = accel_two_body(r + (0.5 * h) * k1r);
        const Vec3 k3r = v + (0.5 * h) * k2v, k3v = accel_two_body(r + (0.5 * h) * k2r);
        const Vec3 k4r = v + h * k3v, k4v = accel_two_body(r + h * k3r);
        // r on both sides is safe here: Eigen evaluates element by element, and element i
        // reads only element i.  Aliasing is a trap with matrix products (A = A * B), which
        // Eigen guards with a temporary unless told .noalias().
        r = r + h / 6.0 * (k1r + 2.0 * k2r + 2.0 * k3r + k4r);
        v = v + h / 6.0 * (k1v + 2.0 * k2v + 2.0 * k3v + k4v);
    }
}

Quat sun_point(const GuidanceLayout& L, const Vec3& r, const Vec3& sun) {
    return two_vector_attitude(L.array, sun, L.payload, -r);
}

Quat nadir(const GuidanceLayout& L, const Vec3& r, const Vec3& sun) {
    return two_vector_attitude(L.payload, -r, L.array, sun);
}

Quat ground_target(const GuidanceLayout& L, const Vec3& r, const Vec3& v, const Vec3& site, double sign) {
    return two_vector_attitude(L.payload, site - r, L.track, sign * ground_track_direction(r, v));
}

double Margins::min() const { return std::min({star_sun, star_earth, payload_sun}); }

Margins keep_out_margins(const GuidanceLayout& L, const Quat& q, const Vec3& r, const Vec3& sun) {
    Margins m;
    if (L.has_star) {
        const Vec3 b = quat_rotate(q, L.star);
        m.star_sun = angle_between(b, sun) - L.star_sun_excl;
        // The Earth's disc seen from r has angular radius asin(R/|r|); the keep-out is
        // measured from its edge (the limb), not its centre.
        const double earth_radius = std::asin(std::min(1.0, kEarthRadius / r.norm()));
        m.star_earth = angle_between(b, -r) - earth_radius - L.star_earth_excl;
    }
    m.payload_sun = angle_between(quat_rotate(q, L.payload), sun) - L.payload_sun_excl;
    return m;
}

Vec3 rate_between(const Quat& q0, const Quat& q1, double dt) {
    Quat dq = quat_mult(quat_conj(q0), q1);
    if (dq(3) < 0.0) dq = -dq;           // q and −q are the same rotation: take the short way
    return 2.0 * dq.head<3>() / dt;      // vec(dq) ≈ θ/2 · axis for a small turn
}

void Slew::init(double rate_max, double accel_max) {
    rate_max_ = rate_max;
    accel_max_ = accel_max;
    reset(identity_quat(), Vec3::Zero());
}

void Slew::reset(const Quat& q, const Vec3& omega) {
    q_ref_ = q;
    w_ref_ = omega;
}

Reference Slew::step(const Quat& q_target, const Vec3& w_target, double dt) {
    Quat q_e = quat_mult(quat_conj(q_ref_), q_target);   // rotation from the reference to the target
    if (q_e(3) < 0.0) q_e = -q_e;
    const double s = q_e.head<3>().norm();
    const double theta = 2.0 * std::atan2(s, q_e(3));
    const Vec3 w_tgt_ref = quat_rotate(q_e, w_target);   // the target's rate, in reference axes
    const Vec3 w_rel = w_ref_ - w_tgt_ref;
    Vec3 want = Vec3::Zero();
    if (s > 1e-15) {
        const double speed = std::min({rate_max_, std::sqrt(2.0 * accel_max_ * theta), theta / kLinearZone});
        want = (q_e.head<3>() / s) * speed;             // along the eigenaxis
    }
    Vec3 dw = want - w_rel;
    const double n = dw.norm();
    const double lim = accel_max_ * dt;
    if (n > lim) dw = dw * (lim / n);
    const Vec3 w_ref = w_rel + dw + w_tgt_ref;

    Reference out;
    out.q = q_ref_;
    out.omega = w_ref;
    out.omega_dot = (w_ref - w_ref_) / dt;
    w_ref_ = w_ref;
    q_ref_ = quat_normalize(quat_mult(q_ref_, small_rotation(w_ref * dt)));
    return out;
}

}  // namespace ngc
