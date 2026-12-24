#include "ngc/fsw.hpp"

#include <algorithm>

namespace ngc {

namespace {

// Knowledge into the telemetry fields every mode reports.  Declared here, defined at the end.
void fill_knowledge(const Knowledge& k, Telemetry& telemetry);

// True if an enum's underlying byte names one of its values.  `last` is the highest value.
// A template works for every enum type; the compiler generates one copy per type used.
template <typename E>
bool in_range(E value, E last) {
    return static_cast<std::uint8_t>(value) <= static_cast<std::uint8_t>(last);
}

}  // namespace

InitStatus Fsw::init(const FswParams& p) {
    // !(dt > 0) rather than dt <= 0: it is also true for NaN, where every comparison is false.
    if (!(p.dt > 0.0)) return InitStatus::BAD_PERIOD;
    if (!in_range(p.estimator, EstimatorKind::MEKF) || !in_range(p.vector_method, VectorMethod::TRIAD) ||
        !in_range(p.field_model, FieldModelKind::FIXED_DIPOLE) || !in_range(p.control, ControlLawKind::SUN_SAFE))
        return InitStatus::BAD_ENUM;
    if (p.n_wheels > MAX_WHEELS) return InitStatus::TOO_MANY_WHEELS;
    if (p.n_rods > MAX_RODS) return InitStatus::TOO_MANY_RODS;
    if (p.modes_enabled) {
        if (!in_range(p.initial_system_mode, SystemMode::NOMINAL) || !in_range(p.initial_adcs_mode, AdcsMode::INERTIAL))
            return InitStatus::BAD_ENUM;
        if (!allowed(p.initial_system_mode, p.initial_adcs_mode)) return InitStatus::BAD_MODE;
        // Divisors and limits the mode manager relies on.  !(x > 0) also catches NaN.
        if (!(p.slew_rate > 0.0) || !(p.slew_accel > 0.0) || !(p.cal_period > 0.0)) return InitStatus::BAD_LIMIT;
    }
    const bool needs_field = p.estimator != EstimatorKind::PERFECT;
    OnboardField field;
    if (needs_field && !field.init(p)) return InitStatus::BAD_IGRF_DEGREE;

    // Everything checked: now change state.
    params_ = p;
    field_ = field;
    rate_from_gyro_.init(p, field_);   // takes the address of the member, which lives as long as *this
    mekf_.init(p, field_);
    controller_.init(p);
    actuators_.init(p);
    modes_.init(params_, field_);      // params_, the member copy: `p` may not outlive this call
    return InitStatus::OK;
}

Knowledge Fsw::estimate(const SensorFrame& frame) {
    switch (params_.estimator) {
        case EstimatorKind::PERFECT: return perfect_knowledge(frame);
        case EstimatorKind::RATE_FROM_GYRO: return rate_from_gyro_.step(frame, params_.dt);
        case EstimatorKind::MEKF: return mekf_.step(frame, params_.dt);
    }
    return perfect_knowledge(frame);   // not reached: init() rejected other values
}

void Fsw::step(const SensorFrame& frame, const GroundCommand& command, ActuatorCommand& actuators,
               Telemetry& telemetry) {
    // Outputs start from their defaults, so no field keeps a value from the last step.
    actuators = ActuatorCommand{};
    telemetry = Telemetry{};
    Knowledge k;
    if (params_.modes_enabled) {
        SensorFrame masked = frame;   // a copy: the struct holds only fixed-size members
        modes_.mask(masked);          // isolated units never reach the estimator
        k = estimate(masked);
        fill_knowledge(k, telemetry);
        modes_.step(frame, masked, k, command, actuators, telemetry);
        return;
    }
    k = estimate(frame);
    step_direct(frame, command, k, actuators);
    fill_knowledge(k, telemetry);
}

void Fsw::step_direct(const SensorFrame& frame, const GroundCommand& command, const Knowledge& k,
                      ActuatorCommand& actuators) {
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
    const ControlOutput u = controller_.step(inputs);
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

}  // namespace

}  // namespace ngc
