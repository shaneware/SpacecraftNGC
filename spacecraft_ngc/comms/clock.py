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
