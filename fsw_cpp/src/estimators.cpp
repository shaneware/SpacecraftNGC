#include "ngc/estimators.hpp"

#include <array>

#include "ngc/attitude_determination.hpp"
#include "ngc/ephemeris.hpp"

namespace ngc {

Knowledge perfect_knowledge(const SensorFrame& f) {
    Knowledge k;
    k.q = quat(f.sim_truth_q);
    k.omega = vec3(f.sim_truth_omega);
    k.B = vec3(f.sim_truth_B);
    return k;   // returned by value: the compiler builds k directly in the caller (RVO)
}

// --------------------------------------------------------------------------- rate from gyro

void RateFromGyro::init(const FswParams& p, const OnboardField& field) {
    use_gyro_ = p.use_gyro;
    use_mag_ = p.use_magnetometer;
    use_star_ = p.use_star_tracker;
    use_vector_ = p.use_vector_method;
    method_ = p.vector_method;
    epoch_jd_ = p.epoch_jd;
    field_ = &field;
    has_q_prev_ = false;
}

Knowledge RateFromGyro::step(const SensorFrame& f, double dt, const Vec3& r_eci) {
    using Src = KnowledgeSource;   // a local alias keeps the lines short
    Knowledge k;
    if (use_gyro_ && f.imu_valid) {
        k.omega = vec3(f.imu_omega);
        k.omega_source = Src::GYRO;
    } else {
        k.omega = vec3(f.sim_truth_omega);
        k.omega_source = use_gyro_ ? Src::TRUTH_NO_GYRO : Src::TRUTH;
    }
    if (use_mag_ && f.mag_valid) {
        k.B = vec3(f.mag_B);
        k.B_source = Src::MAGNETOMETER;
    } else {
        k.B = vec3(f.sim_truth_B);
        k.B_source = use_mag_ ? Src::TRUTH_NO_MAGNETOMETER : Src::TRUTH;
    }

    if (!use_star_ && !use_vector_) {
        k.q = quat(f.sim_truth_q);
        k.q_source = Src::TRUTH;
    } else if (use_star_ && f.star_fresh && f.star_valid) {
        k.q = quat(f.star_q);
        k.q_source = Src::STAR_TRACKER;
    } else if (use_vector_ && f.sun_fresh && f.sun_valid) {
        const Vec3 s_eci = sun_vector_eci(f.t, epoch_jd_);
        const Vec3 B_eci = field_->eci(r_eci, f.t);
        const Vec3 s_body = vec3(f.sun_s);
        if (method_ == VectorMethod::TRIAD) {
            k.q = triad(s_eci, B_eci, s_body, k.B);
            k.q_source = Src::TRIAD;
        } else {
            k.q = quest_sun_mag(s_eci, B_eci, s_body, k.B);
            k.q_source = Src::QUEST;
        }
    } else if (has_q_prev_) {
        // Dead reckoning: rotate the last attitude by the rate over one step.  Any gyro
        // bias b turns into an attitude error that grows as b·t.
        k.q = quat_normalize(quat_mult(q_prev_, small_rotation(k.omega * dt)));
        k.q_source = Src::DEAD_RECKONING;
    } else {
        k.q = quat(f.sim_truth_q);
        k.q_source = Src::INITIALIZED_FROM_TRUTH;
    }
    q_prev_ = k.q;
    has_q_prev_ = true;
    return k;
}

// --------------------------------------------------------------------------- MEKF

void MekfEstimator::init(const FswParams& p, const OnboardField& field) {
    use_star_ = p.mekf_use_star;
    use_sun_ = p.mekf_use_sun;
    use_mag_ = p.mekf_use_mag;
    sigma_v_ = p.mekf_sigma_v;
    sigma_u_ = p.mekf_sigma_u;
    bias_var0_ = p.mekf_bias_var0;
    sun_sigma_ = p.mekf_sun_sigma;
    mag_sigma_ = p.mekf_mag_sigma;
    // The table holds R_star row by row.  Eigen matrices are column-major by default,
    // so copying the 9 doubles in memory order would transpose it.  Element access by
    // (row, col) does not depend on the storage order.
    for (Eigen::Index i = 0; i < 3; ++i)
        for (Eigen::Index j = 0; j < 3; ++j) R_star_(i, j) = p.mekf_R_star[static_cast<std::size_t>(3 * i + j)];
    // The sun model's error angle σ splits over the two axes normal to the Sun: σ²/2 each.
    R_sun_ = sun_sigma_ * sun_sigma_ / 2.0 * Mat3::Identity();
    R_mag_ = mag_sigma_ * mag_sigma_ * Mat3::Identity();
    epoch_jd_ = p.epoch_jd;
    field_ = &field;
    started_ = has_omega_ = has_omega_prev_ = false;
}

Knowledge MekfEstimator::step(const SensorFrame& f, double dt, const Vec3& r_eci) {
    Knowledge k = run(f, dt, r_eci);
    // The gyro sample read this step is the rate held over the next step, as the
    // actuator commands are, so the next propagation uses it.
    omega_prev_ = omega_;
    has_omega_prev_ = has_omega_;
    return k;
}

Knowledge MekfEstimator::run(const SensorFrame& f, double dt, const Vec3& r_eci) {
    using Src = KnowledgeSource;
    if (f.imu_valid) {
        omega_ = vec3(f.imu_omega);
        has_omega_ = true;
    }
    const Vec3 omega_g = has_omega_ ? omega_ : Vec3::Zero();
    Knowledge k;
    if (f.mag_valid) {
        k.B = vec3(f.mag_B);
        k.B_source = Src::MAGNETOMETER;
    } else {
        k.B = vec3(f.sim_truth_B);
        k.B_source = Src::TRUTH_NO_MAGNETOMETER;
    }
    const bool star_ok = use_star_ && f.star_fresh && f.star_valid;
    const bool sun_ok = use_sun_ && f.sun_fresh && f.sun_valid;
    const bool mag_ok = use_mag_ && f.mag_fresh && f.mag_valid;

    if (!started_) {   // wait for a first fix
        Quat q0;
        Mat3 P_att;
        if (star_ok) {
            q0 = quat(f.star_q);
            P_att = R_star_;
            k.q_source = Src::MEKF_STAR;
        } else if (sun_ok && mag_ok) {
            q0 = quest_sun_mag(sun_vector_eci(f.t, epoch_jd_), field_->eci(r_eci, f.t), vec3(f.sun_s), k.B);
            const std::array<Vec3, 2> b{vec3(f.sun_s), unit(k.B)};
            const std::array<double, 2> s{sun_sigma_, mag_sigma_};
            P_att = vector_attitude_covariance(b, s);
            k.q_source = Src::MEKF_SUN;
        } else {
            k.q = quat(f.sim_truth_q);
            k.omega = omega_g;
            k.q_source = Src::INITIALIZED_FROM_TRUTH;
            k.omega_source = Src::GYRO;
            return k;
        }
        Mat6 P0 = Mat6::Zero();
        P0.block<3, 3>(0, 0) = P_att;
        P0.block<3, 3>(3, 3) = bias_var0_ * Mat3::Identity();
        filter_.reset(q0, P0, sigma_v_, sigma_u_);
        started_ = true;
    } else {
        filter_.propagate(has_omega_prev_ ? omega_prev_ : omega_g, dt);
        k.q_source = Src::MEKF_GYRO;
        // Sequential updates: each uses the state the previous one left.  For independent
        // measurement errors this gives the same result as one joint update.
        if (mag_ok) {
            k.nis += filter_.update_vector(unit(vec3(f.mag_B)), unit(field_->eci(r_eci, f.t)), R_mag_);
            k.nis_dof = static_cast<std::uint8_t>(k.nis_dof + 2);   // u8 + int is an int: cast back
            k.q_source = Src::MEKF_MAG;
        }
        if (sun_ok) {
            k.nis += filter_.update_vector(unit(vec3(f.sun_s)), sun_vector_eci(f.t, epoch_jd_), R_sun_);
            k.nis_dof = static_cast<std::uint8_t>(k.nis_dof + 2);
            k.q_source = Src::MEKF_SUN;
        }
        if (star_ok) {
            k.nis += filter_.update_attitude(quat(f.star_q), R_star_);
            k.nis_dof = static_cast<std::uint8_t>(k.nis_dof + 3);
            k.q_source = Src::MEKF_STAR;
        }
    }
    k.q = filter_.q();
    k.omega = omega_g - filter_.b();   // the controller gets the bias-free rate
    k.omega_source = Src::GYRO_BIAS_REMOVED;
    k.bias = filter_.b();
    k.has_cov = true;
    k.P = filter_.P();
    return k;
}

}  // namespace ngc
