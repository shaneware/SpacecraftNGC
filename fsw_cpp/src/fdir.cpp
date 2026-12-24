#include "ngc/fdir.hpp"

#include <algorithm>
#include <cmath>

namespace ngc {

void Fdir::init(const FswParams& p, const Actuators& act) {
    p_ = &p;
    act_ = &act;
    reset();
}

void Fdir::reset() {
    imu_seen_ = star_seen_ = low_power_ = false;
    imu_time_ = star_time_ = rate_time_ = point_time_ = 0.0;
    has_mag_last_ = false;
    mag_same_ = 0;
    wheel_time_.fill(0.0);
}

Trips Fdir::update(const SensorFrame& f, double dt, const UnitHealth& failed, const FdirInputs& in) {
    const FswParams& p = *p_;
    Trips trips;
    // Unit is an enum class: it does not convert to an index on its own, which stops a
    // Monitor or a Reason being used by mistake.  idx() makes the conversion explicit.
    auto idx = [](Unit u) { return static_cast<std::size_t>(u); };
    auto byte = [](Unit u) { return static_cast<std::uint8_t>(u); };

    // IMU: no data for fdir_imu_time
    if (f.imu_valid) {
        imu_seen_ = true;
        imu_time_ = 0.0;
    } else if (imu_seen_ && !failed[idx(Unit::IMU)]) {
        imu_time_ += dt;
        if (imu_time_ >= p.fdir_imu_time) {
            trips.add(Monitor::IMU_NO_DATA, byte(Unit::IMU));
            imu_time_ = 0.0;
        }
    }

    // Magnetometer: identical fresh samples.  Sensor noise changes the last bits of every
    // real sample, so exact equality (==, not a tolerance) is the symptom of a frozen output.
    if (f.mag_fresh && f.mag_valid && !failed[idx(Unit::MAGNETOMETER)]) {
        const bool same = has_mag_last_ && f.mag_B == mag_last_;   // std::array == compares every element
        mag_same_ = same ? mag_same_ + 1 : 0;
        mag_last_ = f.mag_B;
        has_mag_last_ = true;
        if (mag_same_ >= p.fdir_mag_samples) {
            trips.add(Monitor::MAG_FROZEN, byte(Unit::MAGNETOMETER));
            mag_same_ = 0;
        }
    }

    // Star tracker: no solution although the predicted geometry is clear
    if (f.star_valid) {
        star_seen_ = true;
        star_time_ = 0.0;
    } else if (star_seen_ && in.star_predicted_clear && !failed[idx(Unit::STAR_TRACKER)]) {
        star_time_ += dt;
        if (star_time_ >= p.fdir_star_time) {
            trips.add(Monitor::STAR_NO_SOLUTION, byte(Unit::STAR_TRACKER));
            star_time_ = 0.0;
        }
    } else {
        star_time_ = 0.0;
    }

    // Wheels: measured ḣ (tachometers) against last step's command.  A wheel at its
    // momentum limit cannot go further, so the hardware gives ḣ = 0 there, as expected.
    const std::size_t n = std::min<std::size_t>(act_->n_wheels, f.n_wheels);
    if (in.has_u_prev) {
        for (std::size_t i = 0; i < n; ++i) {
            if (failed[idx(Unit::WHEEL_1) + i]) continue;
            const double u = in.u_prev[i];
            const double h0 = in.h_prev[i];
            const double expected = (std::abs(h0) >= act_->wheel_h_max[i] && u * h0 > 0.0) ? 0.0 : u;
            const double hdot = (f.wheel_h[i] - h0) / dt;
            if (std::abs(hdot - expected) > p.fdir_wheel_tol) {
                wheel_time_[i] += dt;
                if (wheel_time_[i] >= p.fdir_wheel_time) {
                    trips.add(Monitor::WHEEL_MISMATCH, static_cast<std::uint8_t>(byte(Unit::WHEEL_1) + i));
                    wheel_time_[i] = 0.0;
                }
            } else {
                wheel_time_[i] = 0.0;
            }
        }
    }

    // Rate and pointing error, in the wheel pointing modes only
    if (in.pointing && in.omega_norm > p.fdir_rate_limit) {
        rate_time_ += dt;
        if (rate_time_ >= p.fdir_pointing_time) {
            trips.add(Monitor::RATE_LIMIT, kNoUnit);
            rate_time_ = 0.0;
        }
    } else {
        rate_time_ = 0.0;
    }
    if (in.pointing && in.pointing_error > p.fdir_pointing_limit) {
        point_time_ += dt;
        if (point_time_ >= p.fdir_pointing_time) {
            trips.add(Monitor::POINTING_ERROR, kNoUnit);
            point_time_ = 0.0;
        }
    } else {
        point_time_ = 0.0;
    }

    // Battery: trips once below soc_safe; re-arms 5% above it (hysteresis, so a reading
    // that hovers at the threshold does not trip again every step)
    if (!low_power_ && f.eps_soc < p.soc_safe) {
        low_power_ = true;
        trips.add(Monitor::LOW_POWER, kNoUnit);
    } else if (low_power_ && f.eps_soc >= p.soc_safe + 0.05) {
        low_power_ = false;
    }
    return trips;
}

}  // namespace ngc
