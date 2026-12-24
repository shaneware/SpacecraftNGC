"""
Sensor calibration on board: what the ground fits, uploads and the flight software applies.

The ground fits each sensor's fixed errors from telemetry (ground/magnetometer.py,
ground/gyro.py) and uploads corrections in the parameter table.  The flight software
applies them once, at the top of its step, to the copy of the readings that the estimator
and the control laws use.  FDIR checks the raw readings: a wrong table must not hide a sensor
fault, or invent one.

    magnetometer   B = T (B_meas − b)        T: soft iron, gains, alignment; b: hard iron
    gyro           ω = C ω_meas              C = K⁻¹: scale factors and axes

The gyro bias is not uploaded: it changes at every power-on, so the MEKF estimates it
on board.  C applied before the filter means the filter sees a bias of C·b, which it
estimates just the same.

The table carries T − I and C − I, not T and C.  A table filled with zeros, the default
of every field, then means "no correction": a missing calibration is harmless instead of
multiplying every reading by zero.  Flight parameter tables are designed so that their
safe default is all zeros.

A calibration only helps if the same hardware flies again.  Fixed errors belong to the
unit (SimConfig.hardware_seed); a calibration from one unit applied to another makes
things worse, as a real swap of a flight spare would.
"""

from dataclasses import dataclass

import numpy as np

_I9 = tuple(np.eye(3).ravel())


@dataclass(frozen=True)
class SensorCalibration:
    mag_T: tuple = _I9                      # 3×3 row by row
    mag_b: tuple = (0.0, 0.0, 0.0)          # T (tesla)
    gyro_C: tuple = _I9                     # 3×3 row by row
    source: str = ''                        # what it was fitted from, for the GUI and reports

    @classmethod
    def from_fits(cls, mag=None, gyro=None, source: str = '') -> 'SensorCalibration':
        """From ground fits: a MagCalibration and/or a GyroCalibration (either may be None)."""
        kw = {}
        if mag is not None:
            kw.update(mag_T=tuple(np.asarray(mag.T, float).ravel()), mag_b=tuple(np.asarray(mag.b, float)))
        if gyro is not None:
            kw.update(gyro_C=tuple(np.linalg.inv(gyro.K).ravel()))      # the ground inverts, not the flight code
        return cls(source=source, **kw)

    def write(self, p) -> None:
        """Into a FswParams, as corrections from identity."""
        p.cal_mag_dT = np.asarray(self.mag_T, float) - np.asarray(_I9)
        p.cal_mag_b = np.asarray(self.mag_b, float)
        p.cal_gyro_dC = np.asarray(self.gyro_C, float) - np.asarray(_I9)


def check(p) -> bool:
    """The table's corrections are finite and leave each sensor invertible (C++ Fsw::init mirrors this)."""
    vals = np.concatenate([p.cal_mag_dT, p.cal_mag_b, p.cal_gyro_dC])
    if not np.all(np.isfinite(vals)):
        return False
    T = np.eye(3) + np.asarray(p.cal_mag_dT).reshape(3, 3)
    C = np.eye(3) + np.asarray(p.cal_gyro_dC).reshape(3, 3)
    return abs(np.linalg.det(T)) > 1e-6 and abs(np.linalg.det(C)) > 1e-6


def apply(frame, p) -> None:
    """Correct the frame's magnetometer and gyro readings in place."""
    T = np.eye(3) + np.asarray(p.cal_mag_dT).reshape(3, 3)
    C = np.eye(3) + np.asarray(p.cal_gyro_dC).reshape(3, 3)
    frame.mag_B = T @ (np.asarray(frame.mag_B, float) - np.asarray(p.cal_mag_b, float))
    frame.imu_omega = C @ np.asarray(frame.imu_omega, float)
