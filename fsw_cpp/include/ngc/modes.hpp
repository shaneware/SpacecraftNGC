// The mode manager: system and ADCS modes, guidance, commanding and fault responses.
// Mirrors spacecraft_ngc/fsw/flight.py (ModeFsw) step for step, so the two can be
// compared back to back.
//
// Two levels of mode:
//   system mode  SAFE, COMMISSIONING, NOMINAL: which ADCS modes are allowed, and whether
//                the payload may be powered;
//   ADCS mode    which control law and guidance target run.
// The spacecraft enters SAFE on its own; it leaves only on a ground command.
//
// The transitions are written as tables (allowed(), entry_mode()) and a short list of
// rules in step(), not as flags spread through the code, so each can be read and tested.
#pragma once

#include <array>
#include <cstdint>

#include "ngc/allocation.hpp"
#include "ngc/commands.hpp"
#include "ngc/control_laws.hpp"
#include "ngc/estimators.hpp"
#include "ngc/fdir.hpp"
#include "ngc/geomagnetic.hpp"
#include "ngc/guidance.hpp"
#include "ngc/messages.hpp"
#include "ngc/navigation.hpp"

namespace ngc {

// Which ADCS modes a system mode allows.  constexpr: usable at compile time, and the
// compiler can check every case of the switch.
constexpr bool allowed(SystemMode s, AdcsMode m) {
    switch (s) {
        case SystemMode::SAFE: return m == AdcsMode::DETUMBLE || m == AdcsMode::SUN_SAFE;
        case SystemMode::COMMISSIONING:
            return m == AdcsMode::SUN_SAFE || m == AdcsMode::SUN_POINT || m == AdcsMode::NADIR ||
                   m == AdcsMode::CALIBRATION || m == AdcsMode::INERTIAL;
        case SystemMode::NOMINAL:
            return m == AdcsMode::SUN_POINT || m == AdcsMode::NADIR || m == AdcsMode::TARGET ||
                   m == AdcsMode::INERTIAL;
    }
    return false;
}

// The ADCS mode a system mode starts in when commanded.
constexpr AdcsMode entry_mode(SystemMode s) {
    return s == SystemMode::COMMISSIONING ? AdcsMode::SUN_POINT : AdcsMode::NADIR;
}

// Modes that point with the wheels: they need the wheels, the IMU and an attitude estimate.
constexpr bool wheel_mode(AdcsMode m) {
    return m == AdcsMode::SUN_POINT || m == AdcsMode::NADIR || m == AdcsMode::TARGET ||
           m == AdcsMode::CALIBRATION || m == AdcsMode::INERTIAL;
}

// Modes with a guidance target.
constexpr bool pointing_mode(AdcsMode m) { return wheel_mode(m) && m != AdcsMode::CALIBRATION; }

class ModeManager {
public:
    // The table and the field model belong to the owner (Fsw) and must outlive this object.
    void init(const FswParams& p, const OnboardField& field);
    // Hide isolated units' data from the estimator.
    void mask(SensorFrame& f) const;
    // raw: the frame as received; f: after mask(); k: the estimate from f; nav: this step's
    // orbit and the navigator's events.  Fills the actuator command and every telemetry
    // field the estimator and navigator do not.
    void step(const SensorFrame& raw, const SensorFrame& f, const Knowledge& k, const Navigator& navigator,
              const NavSolution& nav, const GroundCommand& command, ActuatorCommand& out, Telemetry& tlm);

private:
    void start_laws(bool keep_pointing = false);
    void event(FswEvent kind, std::uint8_t arg = 0, std::uint8_t detail = 0);
    void report(std::uint8_t seq, CommandStatus status);
    void set_adcs(AdcsMode mode, Reason reason, const Knowledge& k);
    void enter(const Knowledge& k, bool keep_pointing = false);   // default argument: in the declaration only
    void set_system(SystemMode mode, Reason reason);
    void enter_safe(Reason reason, const Knowledge& k, double rate);
    bool wheels_ok() const;
    double rate(const Knowledge& k) const;
    Quat target(AdcsMode mode, double t, const Vec3& r, const Vec3& v, const Vec3& sun) const;
    void target_and_rate(AdcsMode mode, double t, const Vec3& r, const Vec3& v, Quat& q, Vec3& w) const;
    CommandStatus execute(const StoredCommand& c, double t, const SensorFrame& f, const Knowledge& k,
                          bool attitude_known);

    const FswParams* p_{nullptr};
    const OnboardField* field_{nullptr};
    bool perfect_{false};
    NavSolution nav_{};      // this step's position and velocity, for every use of the orbit
    GuidanceLayout layout_;
    Actuators act_;
    Mat3 I_{Mat3::Identity()};
    Controller detumble_, sun_safe_, pointing_, calibration_;
    Slew slew_;
    Fdir fdir_;
    CommandQueue queue_;
    UnitHealth failed_{};

    SystemMode system_{SystemMode::SAFE};
    AdcsMode adcs_{AdcsMode::DETUMBLE};
    std::array<FswEvent, EVENTS> event_kind_{};
    std::array<std::uint8_t, EVENTS> event_arg_{}, event_detail_{};
    std::size_t n_events_{0};
    std::uint8_t cmd_seq_{0};
    CommandStatus cmd_status_{CommandStatus::NONE};

    Vec3 rate_vec_{Vec3::Zero()};          // magnetometer rate estimate (filtered)
    bool has_b_prev_{false};
    Vec3 b_prev_{Vec3::Zero()};
    double b_prev_t_{0.0};
    double low_rate_time_{0.0}, no_attitude_time_{0.0};
    bool power_hold_{false};
    double roll_{0.0};                      // TARGET: the strip's roll from nadir (rad)
    double t_start_{0.0}, t_end_{0.0}, track_sign_{1.0}, cal_end_{0.0};
    Quat q_inertial_{identity_quat()};
    bool payload_on_{false};
    double pointing_error_{0.0};
    bool has_prev_{false};
    std::array<double, MAX_WHEELS> u_prev_{}, h_prev_{};
    std::array<double, MAX_RODS> rod_prev_{};
    // Star-tracker reset (a latch-up clears only when power is removed): power off until
    // star_off_until_, then watch for a solution while the geometry is predicted clear.
    double star_off_until_{0.0};
    bool star_resetting_{false};
    double star_watch_{0.0};
    bool imu_ok_{false};
    bool entry_pending_{true};
};

}  // namespace ngc
