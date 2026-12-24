"""
Ground tools: work done on the ground from downlinked telemetry.

Calibration runs on the ground because the errors it removes (magnetometer hard
and soft iron, gyro scale factor and axis alignment, sensor-to-sensor
alignment) are stable for months, need many samples and a careful fit, and
are worth checking by a person before the new numbers are uploaded.  Errors that
change every power cycle, like the gyro bias, are estimated onboard instead
(the MEKF).

Every tool here takes a `Downlink`: only what the spacecraft sends home (sensor
readings, the star-tracker attitude) plus what the ground knows independently
(the orbit, from tracking or GNSS, and the time).  Never the simulation's truth.
Grading a calibration against truth is the simulation's job (verification.py,
the GUI's Calibration page).
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Downlink:
    t: np.ndarray                 # (n,) s since the epoch
    epoch_jd: float
    r_eci: np.ndarray             # (n, 3) m: orbit determination
    gyro: np.ndarray = None       # (n, 3) rad/s, NaN where invalid
    star_q: np.ndarray = None     # (n, 4) body → ECI, NaN where no solution
    mag_B: np.ndarray = None      # (n, 3) T, NaN where invalid
    gyro_mean: np.ndarray = None  # (n, 3) rad/s: the gyro averaged over the interval ending at each sample


_CHANNELS = {'gyro': ('imu', 'omega'), 'star_q': ('star_tracker', 'q'), 'mag_B': ('magnetometer', 'B'),
             'gyro_mean': ('imu', 'omega_mean')}


def downlink(result) -> Downlink:
    """What telemetry would carry from a run: the first sensor of each kind, as logged."""
    kw = {}
    for name, (kind, channel) in _CHANNELS.items():
        sensor = next((n for n, k in result.sensor_kinds.items() if k == kind), None)
        values = result.sensor_hist.get(f'{sensor}.{channel}') if sensor else None
        kw[name] = None if values is None else values.copy()
    return Downlink(result.t.copy(), result.epoch_jd, result.r_eci.copy(), **kw)
