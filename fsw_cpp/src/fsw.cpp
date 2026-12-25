#include "ngc/fsw.hpp"

#include <algorithm>
#include <cmath>

namespace ngc {

namespace {

// Knowledge into the telemetry fields every mode reports.  Declared here, defined at the end.
void fill_knowledge(const Knowledge& k, Telemetry& telemetry);
void fill_navigation(const NavSolution& nav, Telemetry& telemetry);

// True if an enum's underlying byte names one of its values.  `last` is the highest value.
// A template works for every enum type; the compiler generates one copy per type used.
template <typename E>
bool in_range(E value, E last) {
    return static_cast<std::uint8_t>(value) <= static_cast<std::uint8_t>(last);
}

// The wheel pointing block: every gain finite, every limit at least zero.  A NaN gain
// would turn every torque command into NaN; std::isfinite rejects NaN and infinity.
// tau_sat may be infinite (no wheels fitted: nothing saturates), so it only needs >= 0.
bool pointing_gains_ok(const FswParams& p) {
    for (std::size_t i = 0; i < 9; ++i)
        if (!std::isfinite(p.wp_Kp[i]) || !std::isfinite(p.wp_Ki[i]) || !std::isfinite(p.wp_Kd[i])) return false;
    return p.wp_p_limit >= 0.0 && p.wp_i_zone >= 0.0 && p.wp_i_max >= 0.0 && p.wp_tau_sat >= 0.0 &&
           p.wp_dump >= 0.0 && p.wp_m_max >= 0.0;   // each comparison is false for NaN
}

// Uploaded sensor calibration (see spacecraft_ngc/fsw/calibration.py).
//   magnetometer  B = T (B_meas − b)     gyro  ω = C ω_meas,  C = K⁻¹
// The table stores T − I and C − I.  Every field of a fresh FswParams is zero, so a table
// sent without a calibration means "no correction" instead of zeroing every reading: a
// parameter table should be safe when a field is left at its default.
//
// The arrays are row by row; Eigen stores matrices column by column unless told otherwise.
// Map<const RowMajor matrix> reads the std::array in place, with no copy, in the order it
// was written.  Reading it as the default (column-major) would silently transpose T.
using RowMat3 = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;

Mat3 correction(const std::array<double, 9>& delta) {
    return Mat3::Identity() + Eigen::Map<const RowMat3>(delta.data());
}

// A correction must be finite and invertible: a singular T or C would collapse a sensor's
// three axes onto a plane, and the estimator would see a field or rate that never happens.
bool calibration_ok(const FswParams& p) {
    for (double x : p.cal_mag_dT) if (!std::isfinite(x)) return false;
    for (double x : p.cal_mag_b) if (!std::isfinite(x)) return false;
    for (double x : p.cal_gyro_dC) if (!std::isfinite(x)) return false;
    return std::abs(correction(p.cal_mag_dT).determinant()) > 1e-6 &&
           std::abs(correction(p.cal_gyro_dC).determinant()) > 1e-6;
}

// Correct the raw readings once, so the estimator and control laws all use the same values.
void correct_sensors(const FswParams& p, SensorFrame& f) {
    store(correction(p.cal_mag_dT) * (vec3(f.mag_B) - vec3(p.cal_mag_b)), f.mag_B);
    store(correction(p.cal_gyro_dC) * vec3(f.imu_omega), f.imu_omega);
}

}  // namespace

InitStatus Fsw::init(const FswParams& p) {
    // !(dt > 0) rather than dt <= 0: it is also true for NaN, where every comparison is false.
    if (!(p.dt > 0.0)) return InitStatus::BAD_PERIOD;
    if (!in_range(p.estimator, EstimatorKind::MEKF) || !in_range(p.vector_method, VectorMethod::TRIAD) ||
        !in_range(p.field_model, FieldModelKind::FIXED_DIPOLE) || !in_range(p.control, ControlLawKind::WHEEL_POINTING))
        return InitStatus::BAD_ENUM;
    if (!in_range(p.nav_kind, NavKind::GNSS_EKF)) return InitStatus::BAD_ENUM;
    // The navigator divides by these; a zero would put infinity in every fix's weight.
    if (p.nav_kind == NavKind::GNSS_EKF && (!(p.nav_tau_b > 0.0) || !(p.nav_pdop_ref > 0.0)))
        return InitStatus::BAD_LIMIT;
    if (p.n_wheels > MAX_WHEELS) return InitStatus::TOO_MANY_WHEELS;
    if (p.n_rods > MAX_RODS) return InitStatus::TOO_MANY_RODS;
    if (!calibration_ok(p)) return InitStatus::BAD_CALIBRATION;
    if ((p.modes_enabled || p.control == ControlLawKind::WHEEL_POINTING) && !pointing_gains_ok(p))
        return InitStatus::BAD_LIMIT;
    if (p.modes_enabled) {
        if (!in_range(p.initial_system_mode, SystemMode::NOMINAL) || !in_range(p.initial_adcs_mode, AdcsMode::INERTIAL))
            return InitStatus::BAD_ENUM;
        if (!allowed(p.initial_system_mode, p.initial_adcs_mode)) return InitStatus::BAD_MODE;
        // Divisors and limits the mode manager relies on.  !(x > 0) also catches NaN.
        if (!(p.slew_rate > 0.0) || !(p.slew_accel > 0.0) || !(p.cal_period > 0.0) || !(p.fdir_drag_time > 0.0))
            return InitStatus::BAD_LIMIT;
    }
    const bool needs_field = p.estimator != EstimatorKind::PERFECT;
    OnboardField field;
    if (needs_field && !field.init(p)) return InitStatus::BAD_IGRF_DEGREE;

    // Everything checked: now change state.
    params_ = p;
    field_ = field;
    rate_from_gyro_.init(p, field_);   // takes the address of the member, which lives as long as *this
    mekf_.init(p, field_);
    navigator_.init(p);
    controller_.init(p);
    actuators_.init(p);
    modes_.init(params_, field_);      // params_, the member copy: `p` may not outlive this call
    return InitStatus::OK;
}

Knowledge Fsw::estimate(const SensorFrame& frame, const Vec3& r_eci) {
    switch (params_.estimator) {
        case EstimatorKind::PERFECT: return perfect_knowledge(frame);
        case EstimatorKind::RATE_FROM_GYRO: return rate_from_gyro_.step(frame, params_.dt, r_eci);
        case EstimatorKind::MEKF: return mekf_.step(frame, params_.dt, r_eci);
    }
    return perfect_knowledge(frame);   // not reached: init() rejected other values
}

void Fsw::step(const SensorFrame& frame, const GroundCommand& command, ActuatorCommand& actuators,
               Telemetry& telemetry) {
    // Outputs start from their defaults, so no field keeps a value from the last step.
    actuators = ActuatorCommand{};
    telemetry = Telemetry{};
    Knowledge k;
    SensorFrame corrected = frame;    // a copy: the struct holds only fixed-size members
    correct_sensors(params_, corrected);
    if (params_.modes_enabled) {
        modes_.mask(corrected);       // isolated units never reach the estimator
        // Navigation first: the attitude estimator evaluates the field model at its position.
        const NavSolution nav = navigator_.step(frame);
        k = estimate(corrected, nav.r);
        fill_knowledge(k, telemetry);
        fill_navigation(nav, telemetry);
        // FDIR gets the raw frame: it judges the hardware, not the ground's corrections.
        modes_.step(frame, corrected, k, navigator_, nav, command, actuators, telemetry);
        return;
    }
    const NavSolution nav = navigator_.step(corrected);
    k = estimate(corrected, nav.r);
    step_direct(corrected, command, k, nav, actuators, telemetry);
    fill_knowledge(k, telemetry);
    fill_navigation(nav, telemetry);
    // Without the mode manager the navigator's events are the only ones.
    for (std::size_t i = 0; i < navigator_.n_events() && i < telemetry.event_kind.size(); ++i) {
        telemetry.event_kind[i] = navigator_.events()[i].kind;
        telemetry.event_arg[i] = navigator_.events()[i].arg;
    }
}

void Fsw::step_direct(const SensorFrame& frame, const GroundCommand& command, const Knowledge& k,
                      const NavSolution& nav, ActuatorCommand& actuators, Telemetry& telemetry) {
    // Stored wheel momentum in body axes: h = Σ axis_i · h_i, from the tachometers.
    // Never index past what both the table and the frame say is fitted.
    const std::size_t n = std::min<std::size_t>({frame.n_wheels, params_.n_wheels, MAX_WHEELS});
    Vec3 h = Vec3::Zero();
    for (std::size_t i = 0; i < n; ++i) {
        const Vec3 axis(params_.wheel_axes[3 * i], params_.wheel_axes[3 * i + 1], params_.wheel_axes[3 * i + 2]);
        h += axis * frame.wheel_h[i];
    }

    // Aggregate initialization: members in declaration order (q, omega, B, ...).  Adding a
    // member to ControlInputs in the middle would shift these silently, so the struct has
    // few members and each line names what it fills.
    ControlInputs inputs{
        k.q,                       // q
        k.omega,                   // omega
        k.B,                       // B
        h,                         // h_wheels
        params_.dt,                // dt
        quat(command.q_target),    // q_target
    };
    // The sun sensors' direction, for the sun-safe law: coarse sensors first (whole sky),
    // else the fine sensor.
    inputs.has_sun = frame.css_valid || frame.sun_valid;
    if (frame.css_valid) inputs.sun = vec3(frame.css_s);
    else if (frame.sun_valid) inputs.sun = vec3(frame.sun_s);
    inputs.has_r = true;                       // navigation: the position for feedforward
    inputs.r = nav.r;
    const ControlOutput u = controller_.step(inputs);
    store(u.tau_int, telemetry.tau_int);
    store(u.tau_ff, telemetry.tau_ff);
    store(u.dipole, actuators.dipole);
    store(u.wheel_torque, actuators.wheel_torque);
    WheelHealth all{};
    all.fill(true);
    rod_dipoles(actuators_, u.dipole, actuators.rod_dipole);
    wheel_motor_torques(actuators_, all, u.wheel_torque, actuators.wheel_motor_torque);
}

// A second `namespace {` block in the same file reopens the same unnamed namespace, so
// this defines the function declared at the top.
namespace {

void fill_knowledge(const Knowledge& k, Telemetry& telemetry) {
    store(k.q, telemetry.q_est);
    store(k.omega, telemetry.omega_est);
    store(k.B, telemetry.B_est);
    telemetry.q_source = k.q_source;
    telemetry.omega_source = k.omega_source;
    telemetry.B_source = k.B_source;
    store(k.bias, telemetry.bias_est);
    telemetry.has_cov = k.has_cov;
    // Upper triangle, row by row: (0,0) (0,1) … (0,5) (1,1) … (5,5).  21 numbers carry the
    // whole symmetric 6×6 matrix.
    std::size_t idx = 0;
    for (Eigen::Index i = 0; i < 6; ++i)
        for (Eigen::Index j = i; j < 6; ++j) telemetry.cov[idx++] = k.has_cov ? k.P(i, j) : 0.0;
    telemetry.nis = k.nis;
    telemetry.nis_dof = k.nis_dof;
}

void fill_navigation(const NavSolution& nav, Telemetry& telemetry) {
    store(nav.r, telemetry.r_est);
    store(nav.v, telemetry.v_est);
    telemetry.nav_source = nav.source;
    telemetry.nav_sigma = nav.sigma;    // std::array assigns element by element
    telemetry.nav_nis = nav.nis;
    telemetry.nav_fix_age = nav.fix_age;
    telemetry.nav_rejected = nav.rejected;
}

}  // namespace

}  // namespace ngc
