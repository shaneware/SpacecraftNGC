#include "ngc/navigation.hpp"

#include <algorithm>
#include <cmath>

#include "ngc/ephemeris.hpp"
#include "ngc/guidance.hpp"

namespace ngc {

void fix_to_eci(const Vec3& r_ecef, const Vec3& v_ecef, double t_fix, double epoch_jd, Vec3& r, Vec3& v) {
    // ECI = Rz(θ) · ECEF, θ the Greenwich sidereal angle at the fix epoch.  Each line is
    // written out as in the Python so both round the same way.
    const double th = gmst_rad(epoch_jd + t_fix / 86400.0);
    const double c = std::cos(th), s = std::sin(th);
    r = Vec3(c * r_ecef.x() - s * r_ecef.y(), s * r_ecef.x() + c * r_ecef.y(), r_ecef.z());
    v = Vec3(c * v_ecef.x() - s * v_ecef.y(), s * v_ecef.x() + c * v_ecef.y(), v_ecef.z());
    v += kEarthRate * Vec3(-r.y(), r.x(), 0.0);            // ω × r, ω along +Z
}

void Navigator::init(const FswParams& p) {
    *this = Navigator{};                 // every member back to its default first
    truth_ = p.nav_kind == NavKind::TRUTH;
    epoch_jd_ = p.epoch_jd;
    x_.segment<3>(0) = vec3(p.nav_r0);  // segment<3>(i): a 3-element view starting at i, no copy
    x_.segment<3>(3) = vec3(p.nav_v0);
    sb2_ = p.nav_sigma_b * p.nav_sigma_b;
    tau_ = p.nav_tau_b;
    pdop_ref_ = p.nav_pdop_ref;
    Vec9 d;
    d << Vec3::Constant(p.nav_sigma_r0 * p.nav_sigma_r0), Vec3::Constant(p.nav_sigma_v0 * p.nav_sigma_v0),
        Vec3::Constant(sb2_);            // the << comma initializer fills in order, block by block
    P_ = d.asDiagonal();
    Vec6 rd;
    rd << Vec3::Constant(p.nav_sigma_r * p.nav_sigma_r), Vec3::Constant(p.nav_sigma_v * p.nav_sigma_v);
    R_ = rd.asDiagonal();
    // H = [[I, 0, I], [0, I, 0]]: the fix sees position plus receiver error, and velocity.
    H_.block<3, 3>(0, 0) = Mat3::Identity();
    H_.block<3, 3>(0, 6) = Mat3::Identity();
    H_.block<3, 3>(3, 3) = Mat3::Identity();
    q2_ = p.nav_accel_noise * p.nav_accel_noise;
    gate_ = p.nav_gate;
    timeout_ = p.nav_fix_timeout;
    reset_n_ = p.nav_reset_fixes;
    source_ = truth_ ? KnowledgeSource::TRUTH : KnowledgeSource::NAV_PRIOR;
}

void Navigator::event(FswEvent kind, std::uint8_t arg) {
    if (n_events_ < events_.size()) events_[n_events_++] = NavEvent{kind, arg};
}

void Navigator::propagate(double t) {
    const double dt = t - t_;
    if (dt <= 0.0) return;
    // Covariance first, with the Jacobian at the start of the step.
    //   Φ = I + F Δt on [r, v], with ∂a/∂r = G = μ/r³ (3 r̂ r̂ᵀ − I), the two-body gradient.
    //   J2 is left out of G: it changes the gradient by 0.1 %, far below what Q covers.
    const Vec3 r = x_.segment<3>(0);
    const double rn = r.norm();
    const Vec3 u = r / rn;
    const Mat3 G = kMuEarth / (rn * rn * rn) * (3.0 * u * u.transpose() - Mat3::Identity());
    const double a = std::exp(-dt / tau_);              // Gauss-Markov decay of b over the step
    Mat9 Phi = Mat9::Identity();
    Phi.block<3, 3>(0, 3) = dt * Mat3::Identity();
    Phi.block<3, 3>(3, 0) = dt * G;
    Phi.block<3, 3>(6, 6) = a * Mat3::Identity();
    // Q: white acceleration noise integrated over the step for [r, v]; for b, the variance
    // that keeps its steady state at σ_b².
    Mat9 Q = Mat9::Zero();
    Q.block<3, 3>(0, 0) = q2_ * dt * dt * dt / 3.0 * Mat3::Identity();
    Q.block<3, 3>(0, 3) = q2_ * dt * dt / 2.0 * Mat3::Identity();
    Q.block<3, 3>(3, 0) = Q.block<3, 3>(0, 3);
    Q.block<3, 3>(3, 3) = q2_ * dt * Mat3::Identity();
    Q.block<3, 3>(6, 6) = sb2_ * (1.0 - a * a) * Mat3::Identity();
    // Eigen builds Phi * P * Phi.transpose() as one expression and evaluates it into a
    // temporary first, so P_ on both sides is safe here.
    P_ = Phi * P_ * Phi.transpose() + Q;
    Vec3 r1 = r, v1 = x_.segment<3>(3);
    predict(r1, v1, dt);                                // the state: RK4 with gravity and J2
    x_.segment<3>(0) = r1;
    x_.segment<3>(3) = v1;
    x_.segment<3>(6) *= a;
    t_ = t;
}

NavSolution Navigator::step(const SensorFrame& f) {
    n_events_ = 0;
    NavSolution out;
    if (truth_) {                       // navigation off: the simulator's true orbit
        out.r = vec3(f.sim_truth_r);
        out.v = vec3(f.sim_truth_v);
        out.source = KnowledgeSource::TRUTH;
        return out;
    }
    const double t = f.t;
    propagate(t);
    double nis = 0.0;
    if (f.gnss_valid && f.gnss_fresh) {
        Vec3 r_m, v_m;
        fix_to_eci(vec3(f.gnss_r), vec3(f.gnss_v), f.gnss_t, epoch_jd_, r_m, v_m);
        predict(r_m, v_m, t - f.gnss_t);                // carry the fix over the receiver latency
        Vec6 z;
        z << r_m, v_m;
        const Vec6 y = z - H_ * x_;                     // innovation
        // A fix from few satellites is noisier: scale R by (PDOP / PDOP at full sky)².
        const double k = f.gnss_pdop / pdop_ref_;
        const Mat6 R = R_ * (k * k);
        const Mat96 PHt = P_ * H_.transpose();
        const Mat6 S_inv = (H_ * PHt + R).inverse();    // 6×6 fixed size: Eigen inverts it directly
        nis = y.dot(S_inv * y);
        if (nis <= gate_) {
            const Mat96 K = PHt * S_inv;
            x_ += K * y;
            // Joseph form: stays symmetric and positive definite with any gain and rounding.
            const Mat9 IKH = Mat9::Identity() - K * H_;
            P_ = IKH * P_ * IKH.transpose() + K * R * K.transpose();
            rejected_ = 0;
            has_fix_ = true;
            last_fix_ = t;
        } else {
            // A u8 counter: stop at 255 rather than wrap to 0, which would read as "no rejections".
            if (rejected_ < 255) ++rejected_;
            if (rejected_ == 1) event(FswEvent::NAV_FIX_REJECTED, 1);
            if (rejected_ >= reset_n_) {
                // The fixes agree with each other but not with the filter: believe the receiver.
                // r = z, whose error is b + noise, so the r and b errors are anticorrelated by σ_b².
                x_ << r_m, v_m, Vec3::Zero();
                P_.setZero();
                P_.block<3, 3>(0, 0) = R.block<3, 3>(0, 0) + sb2_ * Mat3::Identity();
                P_.block<3, 3>(3, 3) = R.block<3, 3>(3, 3);
                P_.block<3, 3>(6, 6) = sb2_ * Mat3::Identity();
                P_.block<3, 3>(0, 6) = -sb2_ * Mat3::Identity();
                P_.block<3, 3>(6, 0) = -sb2_ * Mat3::Identity();
                rejected_ = 0;
                has_fix_ = true;
                last_fix_ = t;
                event(FswEvent::NAV_RESET, 0);
            }
        }
    }
    const KnowledgeSource source = !has_fix_                  ? KnowledgeSource::NAV_PRIOR
                                   : t - last_fix_ <= timeout_ ? KnowledgeSource::NAV_GNSS
                                                               : KnowledgeSource::NAV_PROPAGATED;
    if (source != source_) {
        source_ = source;
        event(FswEvent::NAV_SOURCE, static_cast<std::uint8_t>(source));
    }
    out.r = x_.segment<3>(0);
    out.v = x_.segment<3>(3);
    out.source = source;
    for (std::size_t i = 0; i < 6; ++i) out.sigma[i] = std::sqrt(P_(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(i)));
    out.nis = nis;
    out.fix_age = has_fix_ ? t - last_fix_ : t;
    out.rejected = rejected_;
    return out;
}

}  // namespace ngc
