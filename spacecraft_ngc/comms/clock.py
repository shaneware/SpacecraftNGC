"""
The on-board clock, and how the ground turns its time tags into real time.

A spacecraft has no access to UTC on its own (without GNSS).  It counts seconds since
boot with a crystal oscillator, and every packet carries that count: on-board time (OBT).
Crystals run fast or slow by a few to tens of parts per million, and the rate changes with
temperature and age:

    OBT = (1 + drift) · t          drift 20 ppm  →  1.7 s gained per day

The ground fixes this by time correlation.  When a packet is received in real time, the
ground knows when it arrived (its own clock is GNSS-disciplined) and the range to the
spacecraft from orbit determination, so

    transmit time = receive time − range / c

Pairs of (OBT, transmit time) fitted by a straight line give the conversion for every
packet, including those recorded on board days ago and played back later.  The fit's
residual is the timing error a geolocation or anomaly timeline must carry.
"""

from dataclasses import dataclass

import numpy as np

C_M_S = 299_792_458.0


@dataclass(frozen=True)
class OnboardClock:
    drift_ppm: float = 20.0        # positive: the clock runs fast
    offset_s: float = 0.0          # OBT at simulation time zero (boot)

    def obt(self, t: float) -> float:
        return self.offset_s + (1.0 + self.drift_ppm * 1e-6) * t

    def time(self, obt):
        """The true time of an on-board time: what correlation estimates.  Simulation only."""
        return (np.asarray(obt, float) - self.offset_s) / (1.0 + self.drift_ppm * 1e-6)


@dataclass
class TimeCorrelation:
    """Least-squares fit t = a + b·OBT over the real-time packets received so far."""
    obt: list
    t: list

    @classmethod
    def empty(cls) -> 'TimeCorrelation':
        return cls([], [])

    def add(self, obt: float, t_transmit: float):
        self.obt.append(obt)
        self.t.append(t_transmit)

    def fit(self) -> tuple[float, float]:
        """(a, b).  Before two pairs exist, assume a perfect clock started at zero."""
        if len(self.obt) < 2 or np.ptp(self.obt) <= 0.0:
            return (self.t[0] - self.obt[0], 1.0) if self.obt else (0.0, 1.0)
        b, a = np.polyfit(np.asarray(self.obt), np.asarray(self.t), 1)
        return float(a), float(b)

    def to_time(self, obt) -> np.ndarray:
        a, b = self.fit()
        return a + b * np.asarray(obt, float)

    @property
    def drift_ppm(self) -> float:
        """The clock drift the fit implies: t = a + b·OBT with b = 1/(1 + drift)."""
        return (1.0 / self.fit()[1] - 1.0) * 1e6

    @property
    def residual_s(self) -> float:
        """RMS of the fit residuals: the timing error of a correlated time tag."""
        if len(self.obt) < 3:
            return float('nan')
        r = np.asarray(self.t) - self.to_time(self.obt)
        return float(np.sqrt(np.mean(r ** 2)))


# ---------------------------------------------------------------------------- GNSS time
# A GNSS receiver outputs a pulse per second (PPS) on the true second of GPS time, a few
# nanoseconds from it.  The C&DH's time service compares its own clock with each pulse and
# steers the clock's rate so the difference stays at zero: a phase-locked loop (PLL).
#
#     measured error   x = e + noise          e = on-board time − true time
#     steering         s = u + Kp·x           u: the loop's estimate of the crystal's rate error
#     integrator       u ← u + Ki·x·Δt
#     clock            e ← e + (y − s)·Δt     y: the crystal's real rate error
#
# With Kp = 2ζωn and Ki = ωn², the error obeys ë + 2ζωn ė + ωn² e = ẏ: a damped
# second-order loop.  A constant rate error leaves no error at all (the integrator learns
# it); a slowly changing one leaves e ≈ ẏ/ωn².  The loop time constant 1/ωn trades the PPS
# noise (a long loop averages more pulses) against the crystal's wander (a short loop
# follows it more closely).
#
# Holdover.  With no fix there is no pulse.  The loop stops correcting and keeps steering by
# u, its last estimate of the rate.  The error then grows as the crystal wanders from that
# estimate: here a temperature swing over each orbit, plus a slow random walk.
#
# Acquisition.  At the first pulse the clock is set to GNSS time at once (a "jam"), and after
# a few more seconds its rate too: a loop left to pull a 20 ppm error in would wander by
# milliseconds while it did.  A pulse that returns after holdover more than rejam_s off
# jams the clock again.


@dataclass(frozen=True)
class TimeServiceConfig:
    loop_time_s: float = 20.0           # 1/ωn
    rejam_s: float = 1e-6               # a returning pulse further off than this resets the clock
    damping: float = 0.707              # ζ
    rate_estimate_s: float = 10.0       # seconds of pulses that set the rate after the jam
    thermal_ppm: float = 0.05           # crystal rate swing with temperature over an orbit (TCXO, assumed)
    random_walk: float = 1e-11          # crystal rate random walk (1/√s, assumed)


class TimeService:
    """The on-board time a GNSS-disciplined clock keeps.  `error` is what the simulation logs."""
    FREE, LOCKED, HOLDOVER = 0, 1, 2

    def __init__(self, c: TimeServiceConfig, drift_ppm: float, orbit_period_s: float, pps_sigma_s,
                 rng: np.random.Generator):
        self.c, self.rng = c, rng
        self.drift, self.period, self.pps_sigma = drift_ppm * 1e-6, orbit_period_s, pps_sigma_s
        wn = 1.0 / c.loop_time_s
        self.kp, self.ki = 2.0 * c.damping * wn, wn * wn
        self.error = 0.0        # on-board minus true time (s); Phase 6's free-running clock starts at 0 too
        self.u = 0.0            # the loop's estimate of the crystal's rate error
        self.steer = 0.0        # rate correction applied until the next pulse
        self.walk = 0.0
        self.state = self.FREE
        self.t = None
        self.t_pulse = None
        self.offset = np.nan    # the last measured clock − pulse: what telemetry can report
        self._jam_t = None      # time of the jam, while the rate is being measured

    def rate(self, t: float) -> float:
        """The crystal's fractional rate error at time t (simulation truth)."""
        return self.drift + self.c.thermal_ppm * 1e-6 * np.sin(2.0 * np.pi * t / self.period) + self.walk

    def step(self, t: float, fix: bool, pulse: bool):
        """Advance to t.  fix: the receiver has a fix; pulse: a PPS arrived this step."""
        if self.t is not None and t > self.t:
            dt = t - self.t
            self.error += (self.rate(self.t) - self.steer) * dt
            self.walk += self.c.random_walk * np.sqrt(dt) * self.rng.standard_normal()
        self.t = t
        if self.pps_sigma is None or not fix:
            if self.state == self.LOCKED:
                self.state, self.steer = self.HOLDOVER, self.u
            return
        if not pulse:
            return
        x = self.error + self.pps_sigma * self.rng.standard_normal()     # clock − pulse
        self.offset = x
        if self.state == self.FREE or (self.state == self.HOLDOVER and abs(x) > self.c.rejam_s):
            # Jam: set the clock to GNSS time.  After a long holdover too: the loop would take
            # minutes to pull in a large error, and every packet dated meanwhile would carry it.
            self.error -= x
            if self.state == self.HOLDOVER:          # the rate estimate is still good: keep it
                self.state, self.t_pulse = self.LOCKED, t
                return
            self._jam_t, self.state = t, self.LOCKED
        elif self._jam_t is not None:
            if t - self._jam_t >= self.c.rate_estimate_s:
                self.u += x / (t - self._jam_t)      # the rate error since the jam
                self.error -= x
                self._jam_t = None
            self.steer = self.u
        else:
            self.state = self.LOCKED
            self.u += self.ki * x * (t - self.t_pulse)
            self.steer = self.u + self.kp * x
        self.t_pulse = t
