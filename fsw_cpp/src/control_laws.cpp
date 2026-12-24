#include "ngc/control_laws.hpp"

#include <algorithm>
#include <cmath>

#include "ngc/ephemeris.hpp"

namespace ngc {

namespace {

// Attitude error q_e = q_target⁻¹ ⊗ q, on the short arc (w ≥ 0).  For a small error,
// vec(q_e) ≈ θ/2 times the error axis, so a gain on vec(q_e) acts as a spring.
Quat attitude_error(const Quat& q_target, const Quat& q, bool normalize = false) {
    Quat q_e = quat_mult(quat_conj(quat_normalize(q_target)), q);
    if (normalize) q_e = quat_normalize(q_e);
    if (q_e(3) < 0.0) q_e = -q_e;
    return q_e;
}

}  // namespace

void Controller::init(const FswParams& p) {
    LawConfig c;
    c.law = p.control;
    c.kp = p.ctrl_kp;
    c.kd = p.ctrl_kd;
    c.gain = p.ctrl_gain;
    c.m_max = p.ctrl_m_max;
    c.rate = p.ctrl_rate;
    c.period = p.ctrl_period;
    c.spin = p.ctrl_spin;
    c.spin_axis = Vec3(p.array_axis[0], p.array_axis[1], p.array_axis[2]);
    c.wp = gains_from_params(p);
    Mat3 I;
    for (Eigen::Index i = 0; i < 3; ++i)   // row by row on the wire; see MekfEstimator::init
        for (Eigen::Index j = 0; j < 3; ++j) I(i, j) = p.inertia[static_cast<std::size_t>(3 * i + j)];
    configure(c, I);
}

void Controller::configure(const LawConfig& c, const Mat3& inertia) {
    law_ = c.law;
    kp_ = c.kp;
    kd_ = c.kd;
    gain_ = c.gain;
    m_max_ = c.m_max;
    rate_ = c.rate;
    period_ = c.period;
    spin_ = c.spin;
    spin_axis_ = unit(c.spin_axis);
    I_ = inertia;
    has_b_prev_ = false;
    clock_ = 0.0;
    has_q_ref_ = false;
    pointing_law_.configure(c.wp, inertia);
}

ControlOutput Controller::step(const ControlInputs& in) {
    // No `default:` label.  With every enumerator listed, -Wall warns when a new law is
    // added to the enum but not here.  Fsw::init has already rejected out-of-range bytes.
    switch (law_) {
        case ControlLawKind::FREE_TUMBLE: return {};
        case ControlLawKind::BDOT: return bdot(in);
        case ControlLawKind::RATE_DAMPING: return rate_damping(in);
        case ControlLawKind::PD_MAGNETIC: return pd_magnetic(in);
        case ControlLawKind::PD_WHEELS: return pd_wheels(in);
        case ControlLawKind::CAL_MANEUVER: return cal_maneuver(in);
        case ControlLawKind::SUN_SAFE: return sun_safe(in);
        case ControlLawKind::WHEEL_POINTING: return wheel_pointing(in);
    }
    return {};   // not reached; some compilers warn without it
}

// B-dot: m = −k ḃ, with ḃ from a finite difference of the measured field.  On a spinning
// spacecraft ḃ ≈ −ω × b, so the torque m × b = k (ω × b) × b opposes the rate component
// normal to b.  It always removes rotational energy, and needs no attitude knowledge.
ControlOutput Controller::bdot(const ControlInputs& in) {
    ControlOutput out;
    if (!has_b_prev_) {   // first sample: no difference yet
        b_prev_ = in.B;
        has_b_prev_ = true;
        return out;
    }
    const Vec3 bdot_raw = (in.B - b_prev_) / std::max(in.dt, 1e-6);
    b_prev_ = in.B;
    // Clip each axis to the rod limit.  cwiseMin/cwiseMax work element by element.
    out.dipole = (-gain_ * bdot_raw).cwiseMin(m_max_).cwiseMax(-m_max_);
    return out;
}

// Gyro rate damping: m = k (ω × B)/|B|²  ⇒  τ = m × B = −k ω⊥, a damper on the rate
// component normal to B (the only component magnetorquers can act on).
ControlOutput Controller::rate_damping(const ControlInputs& in) const {
    ControlOutput out;
    const double B2 = in.B.squaredNorm();
    if (B2 < 1e-20) return out;
    out.dipole = clip_norm(gain_ * in.omega.cross(in.B) / B2, m_max_);
    return out;
}

// PD pointing with magnetorquers: τ_des = −Kp vec(q_e) − Kd ω.  A rod's torque m × B is
// always normal to B, so the component of τ_des along B is removed first; the minimum-norm
// dipole for the rest is m = (B × τ)/|B|².
ControlOutput Controller::pd_magnetic(const ControlInputs& in) const {
    ControlOutput out;
    // PDController normalizes the error quaternion; the wheel law does not.
    const Quat q_e = attitude_error(in.q_target, in.q, true);
    const Vec3 tau_des = -kp_ * q_e.head<3>() - kd_ * in.omega;
    Vec3 tau = tau_des;
    const double B_norm = in.B.norm();
    if (B_norm > 1e-12) {
        const Vec3 B_hat = in.B / B_norm;
        tau = tau_des - tau_des.dot(B_hat) * B_hat;
    }
    const double B2 = in.B.squaredNorm();
    if (B2 < 1e-20) return out;
    out.dipole = clip_norm(in.B.cross(tau) / B2, m_max_);
    return out;
}

// PD pointing with reaction wheels, magnetic momentum dumping:
//   τ = −sat(Kp vec(q_e)) − Kd ω + ω × (Iω + h)
//   m = k_dump (h × B)/|B|²
// The last torque term cancels the gyroscopic coupling of body and wheel momentum.
// sat() caps the proportional term at Kd·ω_max, so a large error gives a steady slew at
// ω_max: slow enough for the star tracker to keep its fix.
ControlOutput Controller::pd_wheels(const ControlInputs& in) const {
    ControlOutput out;
    const Quat q_e = attitude_error(in.q_target, in.q);
    const Vec3& w = in.omega;   // a const reference: another name for in.omega, no copy
    const Vec3& h = in.h_wheels;
    const Vec3 Iw = I_ * w;
    if (!in.has_ref) {
        out.wheel_torque = -clip_norm(kp_ * q_e.head<3>(), kd_ * rate_) - kd_ * w + w.cross(Iw + h);
    } else {
        // Tracking a moving reference: damp the rate error against the reference rate and
        // add the torque its acceleration needs (feedforward), so the feedback terms only
        // correct model error.  q_e maps body to reference axes, so its inverse rotation
        // takes the reference's rate into body axes.
        const Vec3 w_ref = quat_rotate_inv(q_e, in.omega_ref);
        const Vec3 w_dot_ref = quat_rotate_inv(q_e, in.omega_dot_ref);
        out.wheel_torque = -clip_norm(kp_ * q_e.head<3>(), kd_ * rate_) - kd_ * (w - w_ref) + I_ * w_dot_ref +
                           w.cross(Iw + h);
    }
    const double B2 = in.B.squaredNorm();
    // The dump dipole gives an external torque −k_dump h⊥ that bleeds stored momentum.
    const Vec3 dump = B2 > 1e-20 ? Vec3(gain_ * h.cross(in.B) / B2) : Vec3::Zero();
    out.dipole = clip_norm(dump, m_max_);
    return out;
}

// Calibration maneuver: sinusoidal body rates about all three axes, with periods in the
// ratio 1 : 1.37 : 1.81 so the rate vector sweeps many directions.  It is an attitude
// profile: q_ref starts at the first attitude estimate and is integrated from ω_cmd, and
//   τ = I ω̇_cmd − Kd (ω − ω_cmd) − Kp e + ω × (Iω + h),   e = 2·vec(q_ref⁻¹ ⊗ q).
// Rate tracking alone lets every rate error (an uncalibrated gyro's bias) turn into
// attitude drift, so the star tracker would look somewhere different on every pass.
ControlOutput Controller::cal_maneuver(const ControlInputs& in) {
    ControlOutput out;
    const double t = clock_;
    clock_ += in.dt;
    if (!has_q_ref_) {        // latch on the first step after configure(): state, not a static
        q_ref_ = in.q;
        has_q_ref_ = true;
    }
    const Vec3 ratio(1.0, 1.37, 1.81);
    const Vec3 phase(0.0, 1.0, 2.0);
    Vec3 freq, w_cmd, w_dot_cmd, rot;
    for (Eigen::Index i = 0; i < 3; ++i) {
        freq(i) = 2.0 * kPi / (period_ * ratio(i));   // 2π / (P·ratio), rounded as in Python
        const double arg = freq(i) * t + phase(i);
        w_cmd(i) = rate_ * std::sin(arg);
        w_dot_cmd(i) = rate_ * freq(i) * std::cos(arg);
        // The exact integral of A·sin(f t + φ) over this step, per axis.  Applied below as
        // one rotation: the axes do not commute, but over 0.1–1 s the difference is tiny.
        rot(i) = rate_ / freq(i) * (std::cos(arg) - std::cos(freq(i) * (t + in.dt) + phase(i)));
    }
    const Vec3 e = 2.0 * attitude_error(q_ref_, in.q).head<3>();   // small-angle error, body axes
    const Vec3& w = in.omega;
    const Vec3 Iw = I_ * w;
    out.wheel_torque = I_ * w_dot_cmd - kd_ * (w - w_cmd) - kp_ * e + w.cross(Iw + in.h_wheels);
    // Advance after use: this step's error is against the reference at its start time.
    q_ref_ = quat_normalize(quat_mult(q_ref_, small_rotation(rot)));
    return out;
}

// Sun-safe spin with magnetorquers only:
//   m = −k (ḃ − b × ω* A) + b × τ_p / |b|²,   τ_p = Kp (ŝ − (ŝ·A) A)
// With ω = ω*·A the body-frame field turns as ḃ = b × ω, so the first term is zero at
// the target spin and damps every other motion.  τ_p turns the angular momentum toward
// the Sun (dH/dt = τ); it is normal to A, so it steers the spin axis without changing the
// spin.  In eclipse there is no ŝ and the spin's stiffness holds the axis in space.
ControlOutput Controller::sun_safe(const ControlInputs& in) {
    ControlOutput out;
    const bool first = !has_b_prev_;
    const Vec3 b_prev = b_prev_;
    b_prev_ = in.B;                      // stored before the checks, as in Python
    has_b_prev_ = true;
    const double B2 = in.B.squaredNorm();
    if (first || B2 < 1e-20) return out;
    const Vec3 bdot = (in.B - b_prev) / in.dt;
    Vec3 m = -gain_ * (bdot - in.B.cross(spin_ * spin_axis_));
    if (in.has_sun) {
        const Vec3 s = unit(in.sun);
        const Vec3 tau = kp_ * (s - s.dot(spin_axis_) * spin_axis_);
        m = m + in.B.cross(tau) / B2;
    }
    out.dipole = clip_norm(m, m_max_);
    return out;
}

// Gain-matrix wheel pointing (PD, PID or LQR gains from the ground): see pointing.hpp.
ControlOutput Controller::wheel_pointing(const ControlInputs& in) {
    const PointingOutput p = pointing_law_.step(in);
    ControlOutput out;
    out.dipole = p.dipole;
    out.wheel_torque = p.wheel_torque;
    out.tau_int = p.tau_int;
    out.tau_ff = p.tau_ff;
    return out;
}

}  // namespace ngc
