#include "ngc/guidance.hpp"

#include <algorithm>
#include <cmath>

namespace ngc {

namespace {

Vec3 vec3_at(const std::array<double, 3>& a) { return Vec3(a[0], a[1], a[2]); }

// Velocity relative to the rotating Earth: the direction the ground track runs.
// v_rel = v − ω_E × r, with ω_E along ECI +Z.
Vec3 ground_track_direction(const Vec3& r, const Vec3& v) { return v - kEarthRate * Vec3::UnitZ().cross(r); }

// The frame a strip's roll is measured in: nadir, along track (made exactly horizontal),
// and cross track.  A small struct returned by value: three Vec3 copies cost less than
// the clarity they buy, and the compiler usually builds them in place (copy elision).
struct StripAxes {
    Vec3 nadir, along, cross;
};

StripAxes strip_axes(const Vec3& r, const Vec3& v) {
    StripAxes s;
    s.nadir = (-r).normalized();
    const Vec3 gt = ground_track_direction(r, v);
    s.along = (gt - gt.dot(s.nadir) * s.nadir).normalized();
    s.cross = s.along.cross(s.nadir);
    return s;
}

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

// J2: the equatorial bulge.  a = −(3/2) J2 μ Re² / r⁵ · [x(1 − s), y(1 − s), z(3 − s)], s = 5z²/r².
// About 0.012 m/s² at 500 km, a thousandth of the central term, yet a two-body prediction
// is tens of kilometres off after an hour.  Written term by term in the same order as the
// Python, so both round alike.
Vec3 accel_j2(const Vec3& r) {
    const double x = r.x(), y = r.y(), z = r.z();
    const double r2 = x * x + y * y + z * z;
    const double s = 5.0 * z * z / r2;
    const double k = -1.5 * kJ2 * kMuEarth * kEarthRadius * kEarthRadius / (r2 * r2 * std::sqrt(r2));
    return k * Vec3(x * (1.0 - s), y * (1.0 - s), z * (3.0 - s));
}

Vec3 accel_gravity(const Vec3& r) { return accel_two_body(r) + accel_j2(r); }

void predict(Vec3& r, Vec3& v, double dt) {
    // Classic fourth-order Runge–Kutta on (ṙ = v, v̇ = a(r)).  Error per step ∝ h⁵; with
    // 10 s steps on a 95 min orbit the position error after an hour is metres.
    const double h_max = 10.0;
    const int n = std::max(1, static_cast<int>(std::ceil(std::abs(dt) / h_max)));
    const double h = dt / n;
    for (int i = 0; i < n; ++i) {
        const Vec3 k1r = v, k1v = accel_gravity(r);
        const Vec3 k2r = v + (0.5 * h) * k1v, k2v = accel_gravity(r + (0.5 * h) * k1r);
        const Vec3 k3r = v + (0.5 * h) * k2v, k3v = accel_gravity(r + (0.5 * h) * k2r);
        const Vec3 k4r = v + h * k3v, k4v = accel_gravity(r + h * k3r);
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

// Push-broom imaging: the detector is one row of pixels across the track, and the image is
// built as the ground moves under it.  The boresight must sweep the ground, not stare at the
// site, so the attitude is nadir rolled by a fixed angle across the track.  The roll is the
// cross-track part of the line of sight to the site; its along-track part only sets when
// the site crosses the detector row.
double strip_roll(const Vec3& r, const Vec3& v, const Vec3& site) {
    const StripAxes s = strip_axes(r, v);
    const Vec3 los = site - r;
    return std::atan2(los.dot(s.cross), los.dot(s.nadir));
}

Quat strip(const GuidanceLayout& L, const Vec3& r, const Vec3& v, double roll, double sign) {
    const StripAxes s = strip_axes(r, v);
    return two_vector_attitude(L.payload, std::cos(roll) * s.nadir + std::sin(roll) * s.cross, L.track,
                               sign * s.along);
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

double brake_speed(double theta, double w_along, double accel, double dt) {
    // From rate v, braking at `accel` in steps of dt covers v²/(2·accel) when the body turns
    // by the average rate each step.  After this step the turn left is theta − (w + v)·dt/2,
    // so v solves v²/(2a) + v·dt/2 = theta − w·dt/2.  The continuous rule √(2a·theta)
    // ignores the step and stops up to rate·dt/2 short.
    const double h = 0.5 * accel * dt;
    const double room = std::max(0.0, theta - 0.5 * std::max(w_along, 0.0) * dt);
    return std::max(0.0, -h + std::sqrt(h * h + 2.0 * accel * room));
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
        const Vec3 axis = q_e.head<3>() / s;
        const double speed =
            std::min({rate_max_, brake_speed(theta, w_rel.dot(axis), accel_max_, dt), theta / kLinearZone});
        want = axis * speed;                             // along the eigenaxis
    }
    Vec3 dw = want - w_rel;
    const double n = dw.norm();
    const double lim = accel_max_ * dt;
    if (n > lim) dw = dw * (lim / n);
    const Vec3 w_next = w_rel + dw + w_tgt_ref;

    // The reference moves the way the body can.  The wheels hold one torque for the step
    // (zero-order hold), so the rate changes linearly from w_ref_ to w_next and the body
    // turns by the average rate.  Report the start-of-step rate and turn by the average;
    // turning by w_next would lead the body by ω̇·dt²/2 every step.
    Reference out;
    out.q = q_ref_;
    out.omega = w_ref_;
    out.omega_dot = (w_next - w_ref_) / dt;
    q_ref_ = quat_normalize(quat_mult(q_ref_, small_rotation(0.5 * (w_ref_ + w_next) * dt)));
    w_ref_ = w_next;   // after the rotation: it used the old value
    return out;
}

}  // namespace ngc
