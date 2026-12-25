"""
Fault detection: monitors that watch for symptoms of a failure.

Detection, isolation and recovery (FDIR) in three steps:
  1. detection — a monitor sees a symptom that lasts: data missing, output frozen, a
     wheel that does not follow its command, a rate or error above a limit.
     Persistence (a symptom must last a set time, or repeat a set number of samples)
     keeps one bad sample from triggering a response;
  2. isolation — the unit is marked failed: its data is masked before the estimator sees
     it and it is left out of allocation (flight.py);
  3. recovery — the response: carry on without the unit when the rest can do the job,
     otherwise safe mode.  CLEAR_FAULTS from the ground returns units to use.  A unit
     whose fault a power cycle can clear (the star tracker's latch-up) is reset first;
     the mode manager (flight.py) runs that.

Two kinds of check catch a bad sensor:
  • self-consistency: the output itself looks wrong (missing, frozen);
  • analytical redundancy: the output disagrees with something else the flight software
    knows.  The field strength |B| does not depend on attitude, so the onboard field model
    at the GNSS position predicts it without knowing which way the bus points.  A
    saturated or badly offset magnetometer fails that comparison.

Monitors catch faults that cross a limit.  Slow degradation stays inside the limits for
weeks, so FDIR also reports a filtered wheel-drag estimate for the ground to trend.

A monitor arms only after its unit has reported at least once, so a unit that is not
fitted never trips it.  Monitors skip units already isolated.

The C++ (fsw_cpp/src/fdir.cpp) mirrors this file.
"""

import numpy as np

from .messages import MAX_RODS, MAX_WHEELS, Monitor, Unit

NO_UNIT = 255                    # event detail for monitors that watch the whole spacecraft


class Fdir:
    def __init__(self, p):
        self.p = p
        self.n_wheels = min(int(p.n_wheels), MAX_WHEELS)
        self.wheel_h_max = np.array(p.wheel_h_max[:self.n_wheels], float)
        self.n_rods = min(int(p.n_rods), MAX_RODS)
        self.drag = np.zeros(self.n_wheels)         # filtered wheel drag (N·m), for telemetry
        self.reset()

    def reset(self):
        """Forget every counter (CLEAR_FAULTS)."""
        self.imu_seen = self.star_seen = False
        self.imu_time = self.star_time = self.rate_time = self.point_time = 0.0
        self.mag_last = None
        self.mag_same = 0
        self.wheel_time = np.zeros(self.n_wheels)
        self.rod_time = np.zeros(self.n_rods)
        self.norm_time = 0.0
        self.low_power = False

    def update(self, f, dt, failed, pointing: bool, omega_norm: float, pointing_error: float,
               star_predicted_clear: bool, u_prev, h_prev, rod_prev=None, field_norm=None) -> list:
        """Trips this step: a list of (Monitor, unit index or NO_UNIT).
        rod_prev: last step's rod commands; field_norm: the onboard model's |B| (T) at the
        GNSS position, or None without a field model."""
        p, trips = self.p, []

        # IMU: no data for fdir_imu_time
        if f.imu_valid:
            self.imu_seen, self.imu_time = True, 0.0
        elif self.imu_seen and not failed[Unit.IMU]:
            self.imu_time += dt
            if self.imu_time >= p.fdir_imu_time:
                trips.append((Monitor.IMU_NO_DATA, int(Unit.IMU)))
                self.imu_time = 0.0

        # Magnetometer: fdir_mag_samples identical fresh samples.  A working magnetometer's
        # noise changes the last bits of every sample; a frozen one repeats them exactly.
        if f.mag_fresh and f.mag_valid and not failed[Unit.MAGNETOMETER]:
            same = self.mag_last is not None and bool(np.all(f.mag_B == self.mag_last))
            self.mag_same = self.mag_same + 1 if same else 0
            self.mag_last = np.array(f.mag_B, float)
            if self.mag_same >= p.fdir_mag_samples:
                trips.append((Monitor.MAG_FROZEN, int(Unit.MAGNETOMETER)))
                self.mag_same = 0

        # Magnetometer: measured |B| against the model's.  Persistence rides out a rod
        # firing near the sensor; a saturated axis or a large offset lasts.
        if field_norm is not None and f.mag_fresh and f.mag_valid and not failed[Unit.MAGNETOMETER]:
            off = abs(float(np.linalg.norm(f.mag_B)) - field_norm) > p.fdir_mag_norm_tol * field_norm
            self.norm_time = self.norm_time + dt if off else 0.0
            if self.norm_time >= p.fdir_mag_norm_time:
                trips.append((Monitor.MAG_FIELD_NORM, int(Unit.MAGNETOMETER)))
                self.norm_time = 0.0

        # Star tracker: no solution although the predicted geometry is clear
        if f.star_valid:
            self.star_seen, self.star_time = True, 0.0
        elif self.star_seen and star_predicted_clear and not failed[Unit.STAR_TRACKER]:
            self.star_time += dt
            if self.star_time >= p.fdir_star_time:
                trips.append((Monitor.STAR_NO_SOLUTION, int(Unit.STAR_TRACKER)))
                self.star_time = 0.0
        else:
            self.star_time = 0.0

        # Wheels: measured ḣ from the tachometers against last step's motor command.  A wheel at its
        # momentum limit cannot accelerate further, so the hardware gives 0 there, as expected.
        n = min(self.n_wheels, int(f.n_wheels))
        if u_prev is not None:
            for i in range(n):
                if failed[Unit.WHEEL_1 + i]:
                    continue
                u = u_prev[i]
                expected = 0.0 if (abs(h_prev[i]) >= self.wheel_h_max[i] and u * h_prev[i] > 0.0) else u
                hdot = (f.wheel_h[i] - h_prev[i]) / dt
                # Drag: the torque the wheel failed to deliver, signed so that a force
                # opposing the spin is positive.  A first-order low-pass filter,
                # x += (dt/τ)(sample − x), averages out the step-to-step noise.
                alpha = min(1.0, dt / p.fdir_drag_time)
                self.drag[i] += alpha * ((expected - hdot) * np.sign(h_prev[i]) - self.drag[i])
                if abs(hdot - expected) > p.fdir_wheel_tol:
                    self.wheel_time[i] += dt
                    if self.wheel_time[i] >= p.fdir_wheel_time:
                        trips.append((Monitor.WHEEL_MISMATCH, int(Unit.WHEEL_1) + i))
                        self.wheel_time[i] = 0.0
                else:
                    self.wheel_time[i] = 0.0

        # Rods: the dipole from each driver's current sense against last step's command
        if rod_prev is not None and f.rod_valid:
            for i in range(self.n_rods):
                if failed[Unit.ROD_1 + i]:
                    continue
                if abs(f.rod_m_meas[i] - rod_prev[i]) > p.fdir_rod_tol:
                    self.rod_time[i] += dt
                    if self.rod_time[i] >= p.fdir_rod_time:
                        trips.append((Monitor.ROD_MISMATCH, int(Unit.ROD_1) + i))
                        self.rod_time[i] = 0.0
                else:
                    self.rod_time[i] = 0.0

        # Rate and pointing error, in the wheel pointing modes only
        if pointing and omega_norm > p.fdir_rate_limit:
            self.rate_time += dt
            if self.rate_time >= p.fdir_pointing_time:
                trips.append((Monitor.RATE_LIMIT, NO_UNIT))
                self.rate_time = 0.0
        else:
            self.rate_time = 0.0
        if pointing and pointing_error > p.fdir_pointing_limit:
            self.point_time += dt
            if self.point_time >= p.fdir_pointing_time:
                trips.append((Monitor.POINTING_ERROR, NO_UNIT))
                self.point_time = 0.0
        else:
            self.point_time = 0.0

        # Battery: trips once when the state of charge falls below soc_safe; re-arms 5% above it
        if not self.low_power and f.eps_soc < p.soc_safe:
            self.low_power = True
            trips.append((Monitor.LOW_POWER, NO_UNIT))
        elif self.low_power and f.eps_soc >= p.soc_safe + 0.05:
            self.low_power = False
        return trips
