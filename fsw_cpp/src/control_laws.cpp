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
    law_ = p.control;
    kp_ = p.ctrl_kp;
    kd_ = p.ctrl_kd;
    gain_ = p.ctrl_gain;
    m_max_ = p.ctrl_m_max;
    rate_ = p.ctrl_rate;
    period_ = p.ctrl_period;
    for (Eigen::Index i = 0; i < 3; ++i)   // row by row on the wire; see MekfEstimator::init
        for (Eigen::Index j = 0; j < 3; ++j) I_(i, j) = p.inertia[static_cast<std::size_t>(3 * i + j)];
    has_b_prev_ = false;
    clock_ = 0.0;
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
    out.wheel_torque = -clip_norm(kp_ * q_e.head<3>(), kd_ * rate_) - kd_ * w + w.cross(Iw + h);
    const double B2 = in.B.squaredNorm();
    // The dump dipole gives an external torque −k_dump h⊥ that bleeds stored momentum.
    const Vec3 dump = B2 > 1e-20 ? Vec3(gain_ * h.cross(in.B) / B2) : Vec3::Zero();
    out.dipole = clip_norm(dump, m_max_);
    return out;
}

// Calibration maneuver: sinusoidal body rates about all three axes, with periods in the
// ratio 1 : 1.37 : 1.81 so the rate vector sweeps many directions.  Rate tracking with
// feedforward:  τ = I ω̇_cmd − Kd (ω − ω_cmd) + ω × (Iω + h).
ControlOutput Controller::cal_maneuver(const ControlInputs& in) {
    ControlOutput out;
    const double t = clock_;
    clock_ += in.dt;
    const Vec3 ratio(1.0, 1.37, 1.81);
    const Vec3 phase(0.0, 1.0, 2.0);
    Vec3 freq, w_cmd, w_dot_cmd;
    for (Eigen::Index i = 0; i < 3; ++i) {
        freq(i) = 2.0 * kPi / (period_ * ratio(i));   // 2π / (P·ratio), rounded as in Python
        const double arg = freq(i) * t + phase(i);
        w_cmd(i) = rate_ * std::sin(arg);
        w_dot_cmd(i) = rate_ * freq(i) * std::cos(arg);
    }
    const Vec3& w = in.omega;
    const Vec3 Iw = I_ * w;
    out.wheel_torque = I_ * w_dot_cmd - kd_ * (w - w_cmd) + w.cross(Iw + in.h_wheels);
    return out;
}

}  // namespace ngc
