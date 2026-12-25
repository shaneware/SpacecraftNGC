#include "ngc/modes.hpp"

#include <algorithm>
#include <cmath>

#include "ngc/ephemeris.hpp"

namespace ngc {

namespace {

constexpr double kRateFilter = 20.0;            // s, magnetometer rate low-pass time constant
constexpr double kStarClearMargin = 5.0 * kDeg; // predicted clear: this far outside both keep-outs
constexpr double kNoAttitudeLimit = 60.0;       // s, a wheel mode without attitude: safe mode
constexpr double kWheelSpindown = 100.0;        // s, safe modes: time constant to bring wheels to rest
constexpr double kWheelsAtRest = 1e-3;          // N·m·s, DETUMBLE → SUN_SAFE needs every wheel below this

// Angle between two attitudes: 2·atan2(|vec(q1⁻¹ ⊗ q2)|, |w|).
double angle_q(const Quat& q1, const Quat& q2) {
    const Quat d = quat_mult(quat_conj(q1), q2);
    return 2.0 * std::atan2(d.head<3>().norm(), std::abs(d(3)));
}

Vec3 v3(const std::array<double, 3>& a) { return Vec3(a[0], a[1], a[2]); }

constexpr std::size_t idx(Unit u) { return static_cast<std::size_t>(u); }

// Enums travel in events as bytes.  A template keeps the cast in one place.
template <typename E>
constexpr std::uint8_t as_byte(E e) {
    return static_cast<std::uint8_t>(e);
}

}  // namespace

void ModeManager::init(const FswParams& p, const OnboardField& field) {
    p_ = &p;
    field_ = &field;
    perfect_ = p.estimator == EstimatorKind::PERFECT;
    layout_.init(p);
    act_.init(p);
    for (Eigen::Index i = 0; i < 3; ++i)
        for (Eigen::Index j = 0; j < 3; ++j) I_(i, j) = p.inertia[static_cast<std::size_t>(3 * i + j)];
    slew_.init(p.slew_rate, p.slew_accel);
    fdir_.init(p, act_);
    queue_.clear();
    failed_.fill(false);
    system_ = p.initial_system_mode;
    adcs_ = p.initial_adcs_mode;
    n_events_ = 0;
    cmd_seq_ = 0;
    cmd_status_ = CommandStatus::NONE;
    rate_vec_.setZero();
    has_b_prev_ = false;
    b_prev_t_ = 0.0;
    low_rate_time_ = no_attitude_time_ = 0.0;
    power_hold_ = false;
    roll_ = 0.0;
    t_start_ = t_end_ = cal_end_ = 0.0;
    track_sign_ = 1.0;
    q_inertial_ = identity_quat();
    payload_on_ = false;
    pointing_error_ = 0.0;
    has_prev_ = false;
    rod_prev_.fill(0.0);
    star_off_until_ = star_watch_ = 0.0;
    star_resetting_ = false;
    imu_ok_ = false;
    entry_pending_ = true;
    start_laws();
}

void ModeManager::start_laws(bool keep_pointing) {
    // One controller per mode, each with that mode's gains.  Reconfiguring all four on
    // every mode change resets their state (B-dot's last sample, the maneuver clock), as
    // the Python flight software does by starting fresh laws.
    const FswParams& p = *p_;
    LawConfig c;
    c.law = ControlLawKind::BDOT;
    c.gain = p.bdot_gain;
    c.m_max = p.bdot_m_max;
    detumble_.configure(c, I_);

    c = LawConfig{};
    c.law = ControlLawKind::SUN_SAFE;
    c.gain = p.ss_gain;
    c.kp = p.ss_kp;
    c.spin = p.ss_spin;
    c.m_max = p.ss_m_max;
    c.spin_axis = layout_.array;
    sun_safe_.configure(c, I_);

    if (!keep_pointing) {   // configure() clears the integral; a pointing-to-pointing change keeps it
        c = LawConfig{};
        c.law = ControlLawKind::WHEEL_POINTING;
        c.wp = gains_from_params(p);   // PD, PID or LQR: the ground chose, the code is the same
        pointing_.configure(c, I_);
    }

    c = LawConfig{};
    c.law = ControlLawKind::CAL_MANEUVER;
    c.kp = p.cal_kp;
    c.kd = p.cal_kd;
    c.rate = p.cal_rate;
    c.period = p.cal_period;
    calibration_.configure(c, I_);
}

void ModeManager::event(FswEvent kind, std::uint8_t arg, std::uint8_t detail) {
    if (n_events_ >= EVENTS) return;   // telemetry carries the first EVENTS of a step
    event_kind_[n_events_] = kind;
    event_arg_[n_events_] = arg;
    event_detail_[n_events_] = detail;
    ++n_events_;
}

void ModeManager::report(std::uint8_t seq, CommandStatus status) {
    cmd_seq_ = seq;
    cmd_status_ = status;
    event(FswEvent::COMMAND, seq, as_byte(status));
}

void ModeManager::set_adcs(AdcsMode mode, Reason reason, const Knowledge& k) {
    if (mode == adcs_) return;
    const bool keep = pointing_mode(adcs_) && pointing_mode(mode);
    adcs_ = mode;
    event(FswEvent::ADCS_MODE, as_byte(mode), as_byte(reason));
    enter(k, keep);
}

// Bumpless transfer: between two pointing modes the pointing controller keeps its
// integral, the torque that balances the disturbances.  A slew does not change that
// torque much; restarting from zero would cost a minute of pointing error.
void ModeManager::enter(const Knowledge& k, bool keep_pointing) {
    low_rate_time_ = 0.0;
    no_attitude_time_ = 0.0;
    start_laws(keep_pointing);
    slew_.reset(k.q, k.omega);   // the reference starts where the spacecraft is: no jump
}

void ModeManager::set_system(SystemMode mode, Reason reason) {
    if (mode == system_) return;
    system_ = mode;
    event(FswEvent::SYSTEM_MODE, as_byte(mode), as_byte(reason));
}

void ModeManager::enter_safe(Reason reason, const Knowledge& k, double rate_now) {
    set_system(SystemMode::SAFE, reason);
    queue_.clear();        // a plan made for a healthy spacecraft must not run on a faulty one
    power_hold_ = false;
    bool busy = rate_now > p_->detumble_exit_rate;
    if (has_prev_)
        for (std::size_t i = 0; i < act_.n_wheels; ++i) busy = busy || std::abs(h_prev_[i]) >= kWheelsAtRest;
    const AdcsMode target = busy ? AdcsMode::DETUMBLE : AdcsMode::SUN_SAFE;
    if (!allowed(SystemMode::SAFE, adcs_) || (adcs_ == AdcsMode::SUN_SAFE && target == AdcsMode::DETUMBLE))
        set_adcs(target, reason, k);
}

bool ModeManager::wheels_ok() const {
    WheelHealth healthy{};
    for (std::size_t i = 0; i < act_.n_wheels; ++i) healthy[i] = !failed_[idx(Unit::WHEEL_1) + i];
    return act_.n_wheels > 0 && !failed_[idx(Unit::IMU)] && wheels_span(act_, healthy);
}

double ModeManager::rate(const Knowledge& k) const {
    // The gyro while the IMU is healthy; else the magnetometer rate, which needs no gyro
    // but aliases at high rates (it assumes a small turn per step).
    if (imu_ok_ || failed_[idx(Unit::MAGNETOMETER)]) return k.omega.norm();
    return rate_vec_.norm();
}

// The time is unused since TARGET flies a strip (a fixed roll) instead of tracking a site.
// Leaving the parameter unnamed tells the compiler, and the reader, that this is on purpose.
Quat ModeManager::target(AdcsMode mode, double /*t*/, const Vec3& r, const Vec3& v, const Vec3& sun) const {
    switch (mode) {
        case AdcsMode::SUN_POINT: return sun_point(layout_, r, sun);
        case AdcsMode::NADIR: return nadir(layout_, r, sun);
        case AdcsMode::TARGET:
            return strip(layout_, r, v, roll_, track_sign_);
        default: return q_inertial_;   // INERTIAL; other modes have no target
    }
}

void ModeManager::target_and_rate(AdcsMode mode, double t, const Vec3& r, const Vec3& v, Quat& q, Vec3& w) const {
    // A moving target's rate by finite difference: the target now, and one second ahead
    // with the orbit stepped by a Taylor expansion (r + h v + ½h²a).
    const Vec3 sun = sun_vector_eci(t, p_->epoch_jd);
    q = target(mode, t, r, v, sun);
    if (mode == AdcsMode::INERTIAL) {
        w.setZero();
        return;
    }
    const double h = kTargetRateStep;
    const Vec3 a = accel_two_body(r);
    const Vec3 r1 = r + h * v + (0.5 * h * h) * a;
    const Vec3 v1 = v + h * a;
    w = rate_between(q, target(mode, t + h, r1, v1, sun), h);
}

CommandStatus ModeManager::execute(const StoredCommand& c, double t, const SensorFrame& f, const Knowledge& k,
                                   bool attitude_known) {
    const FswParams& p = *p_;
    const bool wheel_ready = wheels_ok() && attitude_known;
    switch (c.opcode) {
        case Opcode::SET_SYSTEM_MODE: {
            const SystemMode s = c.system_mode;
            if (s == system_) return CommandStatus::EXECUTED;
            if (s == SystemMode::SAFE) {
                enter_safe(Reason::GROUND_COMMAND, k, rate(k));
                return CommandStatus::EXECUTED;
            }
            if ((system_ == SystemMode::SAFE && adcs_ != AdcsMode::SUN_SAFE) || !wheel_ready)
                return CommandStatus::SKIPPED_NOT_ALLOWED;
            set_system(s, Reason::GROUND_COMMAND);
            power_hold_ = false;
            set_adcs(entry_mode(s), Reason::GROUND_COMMAND, k);
            return CommandStatus::EXECUTED;
        }
        case Opcode::SET_ADCS_MODE: {
            const AdcsMode m = c.adcs_mode;
            if (!allowed(system_, m) || m == AdcsMode::TARGET || m == AdcsMode::DIRECT ||
                (wheel_mode(m) && !wheel_ready))
                return CommandStatus::SKIPPED_NOT_ALLOWED;
            power_hold_ = false;
            set_adcs(m, Reason::GROUND_COMMAND, k);
            return CommandStatus::EXECUTED;
        }
        case Opcode::IMAGE_TARGET: {
            const bool from_ok = adcs_ == AdcsMode::NADIR || adcs_ == AdcsMode::SUN_POINT || adcs_ == AdcsMode::INERTIAL;
            if (system_ != SystemMode::NOMINAL || !from_ok || !wheel_ready) return CommandStatus::SKIPPED_NOT_ALLOWED;
            if (f.eps_soc < p.soc_imaging) return CommandStatus::SKIPPED_LOW_POWER;
            if (!layout_.has_star || failed_[idx(Unit::STAR_TRACKER)]) return CommandStatus::SKIPPED_NO_STAR_TRACKER;
            const double lat = c.arg[0] * kDeg, lon = c.arg[1] * kDeg, alt = c.arg[2], dur = c.arg[3];
            const double t_start = (c.exec_time != 0.0 ? c.exec_time : t) + p.imaging_lead;
            const double t_mid = t_start + 0.5 * dur;
            // Where the spacecraft will be at mid-window: propagate the navigation state.
            Vec3 r_mid = nav_.r, v_mid = nav_.v;
            predict(r_mid, v_mid, t_mid - t);
            const Vec3 site = site_eci(lat, lon, alt, t_mid, p.epoch_jd);
            const double roll = strip_roll(r_mid, v_mid, site);
            // The imaging off-nadir angle sets the ground sample distance (MIS-001).
            if (std::abs(roll) > p.max_off_nadir) return CommandStatus::SKIPPED_OUT_OF_REACH;
            // Yaw 0° or 180° about the boresight: either images the same strip; take the one
            // that puts the array closer to the Sun.
            const Vec3 sun = sun_vector_eci(t_mid, p.epoch_jd);
            Quat best = identity_quat();
            double best_lit = 0.0, best_sign = 1.0;
            bool have = false;
            for (const double sign : {1.0, -1.0}) {
                const Quat q = strip(layout_, r_mid, v_mid, roll, sign);
                const double lit = quat_rotate(q, layout_.array).dot(sun);
                if (!have || lit > best_lit) {
                    best = q;
                    best_lit = lit;
                    best_sign = sign;
                    have = true;
                }
            }
            if (keep_out_margins(layout_, best, r_mid, sun).min() < 0.0) return CommandStatus::SKIPPED_KEEP_OUT;
            roll_ = roll;
            t_start_ = t_start;
            t_end_ = t_start + dur;
            track_sign_ = best_sign;
            power_hold_ = false;
            set_adcs(AdcsMode::TARGET, Reason::IMAGING_START, k);
            return CommandStatus::EXECUTED;
        }
        case Opcode::START_CALIBRATION:
            if (system_ != SystemMode::COMMISSIONING || !wheel_ready) return CommandStatus::SKIPPED_NOT_ALLOWED;
            cal_end_ = t + c.arg[0];
            set_adcs(AdcsMode::CALIBRATION, Reason::GROUND_COMMAND, k);
            return CommandStatus::EXECUTED;
        case Opcode::SET_INERTIAL_TARGET:
            if (system_ == SystemMode::SAFE || !wheel_ready) return CommandStatus::SKIPPED_NOT_ALLOWED;
            q_inertial_ = quat_normalize(Quat(c.arg[0], c.arg[1], c.arg[2], c.arg[3]));
            if (adcs_ == AdcsMode::INERTIAL) return CommandStatus::EXECUTED;
            power_hold_ = false;
            set_adcs(AdcsMode::INERTIAL, Reason::GROUND_COMMAND, k);
            return CommandStatus::EXECUTED;
        case Opcode::CLEAR_FAULTS:
            failed_.fill(false);
            fdir_.reset();
            star_off_until_ = 0.0;
            star_resetting_ = false;
            event(FswEvent::FAULTS_CLEARED);
            return CommandStatus::EXECUTED;
        case Opcode::NONE: break;
    }
    return CommandStatus::REJECTED_BAD_ARGUMENT;
}

void ModeManager::mask(SensorFrame& f) const {
    if (failed_[idx(Unit::IMU)]) f.imu_valid = f.imu_fresh = false;
    if (failed_[idx(Unit::MAGNETOMETER)]) f.mag_valid = f.mag_fresh = false;
    if (failed_[idx(Unit::STAR_TRACKER)]) f.star_valid = f.star_fresh = false;
    if (failed_[idx(Unit::CSS)]) f.css_valid = f.css_fresh = false;
    if (failed_[idx(Unit::SUN_SENSOR)]) f.sun_valid = f.sun_fresh = false;
}

void ModeManager::step(const SensorFrame& raw, const SensorFrame& f, const Knowledge& k, const Navigator& navigator,
                       const NavSolution& nav, const GroundCommand& command, ActuatorCommand& out, Telemetry& tlm) {
    const FswParams& p = *p_;
    const double dt = p.dt, t = f.t;
    n_events_ = 0;
    event_kind_.fill(FswEvent::NONE);
    event_arg_.fill(0);
    event_detail_.fill(0);

    // 2. (navigate and estimate: done by the caller.)  Navigation's events come first.
    nav_ = nav;
    for (std::size_t i = 0; i < navigator.n_events(); ++i) event(navigator.events()[i].kind, navigator.events()[i].arg);
    imu_ok_ = f.imu_valid;
    const bool attitude_known = k.q_source != KnowledgeSource::INITIALIZED_FROM_TRUTH;
    if (entry_pending_) {   // boot: start the first mode from the first estimate
        entry_pending_ = false;
        enter(k);
        event(FswEvent::SYSTEM_MODE, as_byte(system_), as_byte(Reason::BOOT));
        event(FswEvent::ADCS_MODE, as_byte(adcs_), as_byte(Reason::BOOT));
    }

    // 3. field for the controller: the onboard model at the estimated attitude once the
    //    magnetometer is isolated
    Vec3 B = k.B;
    KnowledgeSource B_src = k.B_source;
    if (failed_[idx(Unit::MAGNETOMETER)] && !perfect_) {
        B = attitude_known ? quat_rotate_inv(k.q, field_->eci(nav_.r, t)) : Vec3::Zero();
        B_src = KnowledgeSource::MODEL_FIELD;
    }
    const bool has_sun = f.css_valid || f.sun_valid;
    const Vec3 sun_body = f.css_valid ? v3(f.css_s) : f.sun_valid ? v3(f.sun_s) : Vec3::Zero();

    // 4. magnetometer rate: ω⊥ = −(b × ḃ)/|b|², low-pass filtered
    if (f.mag_fresh && f.mag_valid) {
        const Vec3 b = v3(f.mag_B);
        if (has_b_prev_ && t > b_prev_t_) {
            const Vec3 bdot = (b - b_prev_) / (t - b_prev_t_);
            const double B2 = b.dot(b);
            if (B2 > 1e-20) {
                const Vec3 w_perp = -b.cross(bdot) / B2;
                const double alpha = std::min(1.0, (t - b_prev_t_) / kRateFilter);
                rate_vec_ = rate_vec_ + alpha * (w_perp - rate_vec_);
            }
        }
        b_prev_ = b;
        b_prev_t_ = t;
        has_b_prev_ = true;
    }
    const double rate_now = rate(k);

    // Keep-out margins at the estimated attitude
    const Vec3 r = nav_.r, v = nav_.v;
    const Margins margins = keep_out_margins(layout_, k.q, r, sun_vector_eci(t, p.epoch_jd));
    const bool pointing = pointing_mode(adcs_) && attitude_known;
    const bool star_clear = pointing && layout_.has_star && margins.star_sun > kStarClearMargin &&
                            margins.star_earth > kStarClearMargin && k.omega.norm() <= p.slew_rate;

    // 5. fault monitors and responses
    const std::size_t n = act_.n_wheels;
    std::array<double, MAX_WHEELS> h{};
    for (std::size_t i = 0; i < n; ++i) h[i] = raw.wheel_h[i];
    if (p.fdir_enabled) {
        FdirInputs in;
        in.pointing = pointing;
        in.omega_norm = k.omega.norm();
        in.pointing_error = pointing_error_;
        in.star_predicted_clear = star_clear;
        in.has_u_prev = has_prev_;
        in.u_prev = u_prev_;
        in.h_prev = h_prev_;
        in.rod_prev = rod_prev_;
        // The model field is evaluated only when the check will use it: a degree-13 IGRF
        // is the most expensive call in a step.
        if (!perfect_ && raw.mag_fresh && raw.mag_valid && !failed_[idx(Unit::MAGNETOMETER)]) {
            in.has_field_norm = true;
            in.field_norm = field_->eci(nav_.r, t).norm();
        }
        const Trips trips = fdir_.update(raw, dt, failed_, in);
        for (std::size_t j = 0; j < trips.count; ++j) {
            const Trip& trip = trips.items[j];
            event(FswEvent::FAULT, as_byte(trip.monitor), trip.unit);
            if (trip.unit < UNITS) failed_[trip.unit] = true;
            switch (trip.monitor) {
                case Monitor::IMU_NO_DATA:
                case Monitor::RATE_LIMIT:
                case Monitor::POINTING_ERROR: enter_safe(Reason::FAULT, k, rate_now); break;
                case Monitor::LOW_POWER: enter_safe(Reason::LOW_POWER, k, rate_now); break;
                case Monitor::WHEEL_MISMATCH:
                    if (wheel_mode(adcs_) && !wheels_ok()) enter_safe(Reason::FAULT, k, rate_now);
                    break;
                case Monitor::STAR_NO_SOLUTION:
                    if (adcs_ == AdcsMode::TARGET) set_adcs(AdcsMode::NADIR, Reason::FAULT, k);
                    // Then a power cycle: a latch-up clears only when power is removed.
                    star_off_until_ = t + p.fdir_star_reset_time;
                    star_resetting_ = true;
                    star_watch_ = 0.0;
                    event(FswEvent::UNIT_RESET, as_byte(Unit::STAR_TRACKER));
                    break;
                // Isolation is the whole response.  No `default:` label, on purpose: with
                // -Wswitch the compiler then names any Monitor this switch forgets.
                case Monitor::MAG_FROZEN:
                case Monitor::MAG_FIELD_NORM:
                case Monitor::ROD_MISMATCH: break;
            }
        }
        // After the reset: a solution returns the tracker to use; enough predicted-clear
        // time without one leaves it isolated, as a dead tracker would be.
        if (star_resetting_ && t >= star_off_until_) {
            if (raw.star_valid) {
                failed_[idx(Unit::STAR_TRACKER)] = false;
                star_resetting_ = false;
                event(FswEvent::UNIT_RECOVERED, as_byte(Unit::STAR_TRACKER));
            } else if (star_clear) {
                star_watch_ += dt;
                star_resetting_ = star_watch_ < p.fdir_star_time;
            }
        }
    }

    // 6. uplink   7. due commands
    if (command.has_command) report(command.cmd_seq, queue_.receive(command, t));
    StoredCommand due;
    while (queue_.pop_due(t, due)) report(due.seq, execute(due, t, f, k, attitude_known));

    // 8. autonomous transitions
    bool wheels_at_rest = true;
    for (std::size_t i = 0; i < n; ++i) wheels_at_rest = wheels_at_rest && std::abs(h[i]) < kWheelsAtRest;
    if (adcs_ == AdcsMode::DETUMBLE) {
        const bool low = rate_now < p.detumble_exit_rate && wheels_at_rest;
        low_rate_time_ = low ? low_rate_time_ + dt : 0.0;
        if (low_rate_time_ >= p.detumble_exit_time) set_adcs(AdcsMode::SUN_SAFE, Reason::RATE_LOW, k);
    } else if (adcs_ == AdcsMode::SUN_SAFE && rate_now > p.detumble_entry_rate) {
        set_adcs(AdcsMode::DETUMBLE, Reason::RATE_HIGH, k);
    }
    if (system_ == SystemMode::NOMINAL) {
        if (adcs_ == AdcsMode::NADIR && f.eps_soc < p.soc_charge) {
            power_hold_ = true;
            set_adcs(AdcsMode::SUN_POINT, Reason::LOW_POWER, k);
        } else if (adcs_ == AdcsMode::SUN_POINT && power_hold_ && f.eps_soc > p.soc_resume) {
            power_hold_ = false;
            set_adcs(AdcsMode::NADIR, Reason::POWER_RECOVERED, k);
        }
    }
    if (adcs_ == AdcsMode::TARGET && t >= t_end_) set_adcs(AdcsMode::NADIR, Reason::IMAGING_END, k);
    if (adcs_ == AdcsMode::CALIBRATION && t >= cal_end_) set_adcs(AdcsMode::SUN_POINT, Reason::CALIBRATION_END, k);
    if (wheel_mode(adcs_)) {
        no_attitude_time_ = attitude_known ? 0.0 : no_attitude_time_ + dt;
        if (!wheels_ok() || no_attitude_time_ >= kNoAttitudeLimit) enter_safe(Reason::NOT_SUPPORTED, k, rate_now);
    }

    const bool payload = system_ == SystemMode::NOMINAL && adcs_ == AdcsMode::TARGET && t_start_ <= t && t < t_end_;
    if (payload != payload_on_) {
        payload_on_ = payload;
        event(FswEvent::PAYLOAD, static_cast<std::uint8_t>(payload));
    }

    // 9. guidance   10. control law
    Vec3 h_body = Vec3::Zero();
    for (std::size_t i = 0; i < n; ++i) h_body += act_.wheel_axis[i] * h[i];
    Reference ref;
    ref.q = k.q;
    ControlOutput u;
    ControlInputs in{k.q, k.omega, B, h_body, dt, k.q};
    in.has_sun = has_sun;
    in.sun = sun_body;
    in.has_r = true;
    in.r = r;
    switch (adcs_) {
        case AdcsMode::DETUMBLE:
            u = detumble_.step(in);
            pointing_error_ = 0.0;
            break;
        case AdcsMode::SUN_SAFE:
            u = sun_safe_.step(in);
            if (has_sun) pointing_error_ = angle_between(layout_.array, sun_body);
            break;
        case AdcsMode::CALIBRATION:
            if (attitude_known) u = calibration_.step(in);
            pointing_error_ = 0.0;
            break;
        case AdcsMode::SUN_POINT:
        case AdcsMode::NADIR:
        case AdcsMode::TARGET:
        case AdcsMode::INERTIAL: {
            Quat q_tgt;
            Vec3 w_tgt;
            target_and_rate(adcs_, t, r, v, q_tgt, w_tgt);
            ref = slew_.step(q_tgt, w_tgt, dt);
            pointing_error_ = angle_q(ref.q, k.q);
            if (attitude_known) {
                in.q_target = ref.q;
                in.has_ref = true;
                in.omega_ref = ref.omega;
                in.omega_dot_ref = ref.omega_dot;
                u = pointing_.step(in);
            }
            break;
        }
        case AdcsMode::DIRECT: break;   // not a mode-manager mode: init() refuses it
    }

    // allocation
    store(u.dipole, out.dipole);
    RodHealth rods_ok{};
    for (std::size_t i = 0; i < act_.n_rods; ++i) rods_ok[i] = !failed_[idx(Unit::ROD_1) + i];
    rod_dipoles(act_, u.dipole, rods_ok, out.rod_dipole);
    WheelHealth healthy{};
    for (std::size_t i = 0; i < n; ++i) healthy[i] = !failed_[idx(Unit::WHEEL_1) + i];
    out.wheel_motor_torque.fill(0.0);
    if (adcs_ == AdcsMode::DETUMBLE || adcs_ == AdcsMode::SUN_SAFE) {
        // Safe modes: spin the wheels down no faster than the rods can remove the momentum.
        const double rod_torque = 0.5 * p.bdot_m_max * B.norm();
        Vec3 bus = Vec3::Zero();
        for (std::size_t i = 0; i < n; ++i) {
            const double u_max = std::min(act_.wheel_tau_max[i], rod_torque);
            const double ui = healthy[i] ? std::clamp(-h[i] / kWheelSpindown, -u_max, u_max) : 0.0;
            out.wheel_motor_torque[i] = ui;
            bus += act_.wheel_axis[i] * ui;
        }
        store(Vec3(-bus), out.wheel_torque);   // the bus feels −u along each axis
    } else {
        store(u.wheel_torque, out.wheel_torque);
        wheel_motor_torques(act_, healthy, u.wheel_torque, out.wheel_motor_torque);
    }
    out.payload_on = payload_on_;
    out.unit_power_off.fill(false);
    for (std::size_t i = 0; i < act_.n_rods; ++i) out.unit_power_off[idx(Unit::ROD_1) + i] = !rods_ok[i];
    out.unit_power_off[idx(Unit::STAR_TRACKER)] = t < star_off_until_;
    u_prev_ = out.wheel_motor_torque;
    h_prev_ = h;
    rod_prev_ = out.rod_dipole;
    has_prev_ = true;

    // 11. telemetry (knowledge fields are filled by the caller)
    store(B, tlm.B_est);
    tlm.B_source = B_src;
    tlm.system_mode = system_;
    tlm.adcs_mode = adcs_;
    store(ref.q, tlm.q_ref);
    store(ref.omega, tlm.omega_ref);
    tlm.pointing_error = pointing_error_;
    store(u.tau_int, tlm.tau_int);   // zero unless the pointing law ran this step
    store(u.tau_ff, tlm.tau_ff);
    tlm.star_sun_margin = margins.star_sun;
    tlm.star_earth_margin = margins.star_earth;
    tlm.payload_on = payload_on_;
    tlm.unit_failed = failed_;
    tlm.wheel_drag.fill(0.0);
    for (std::size_t i = 0; i < n; ++i) tlm.wheel_drag[i] = fdir_.drag()[i];
    tlm.cmd_last_seq = cmd_seq_;
    tlm.cmd_last_status = cmd_status_;
    tlm.queue_depth = queue_.size();
    tlm.event_kind = event_kind_;
    tlm.event_arg = event_arg_;
    tlm.event_detail = event_detail_;
}

}  // namespace ngc
