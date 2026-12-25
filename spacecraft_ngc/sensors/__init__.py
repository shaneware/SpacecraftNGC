"""
Sensor models.  To add a sensor type: subclass `base.Sensor` (declare error
parameters with `params.param`, a catalog `kind`, `channels`, `topic`), give it a
`from_datasheet` constructor and a SensorRun, add its datasheet to `catalog.py`,
and append the class to SENSOR_TYPES.  The GUI's sensor dialog and parameter
form, the simulation and the logging pick it up.
"""

import numpy as np

from ..catalog import products_of
from ..physics.magnetorquer import FACE_NORMALS
from .base import Mount, Reading, Sensor, SensorRun, Truth
from .gnss import GnssReceiver
from .imu import IMU
from .magnetometer import Magnetometer
from .optical import CoarseSunSensors, StarTracker, SunSensor

SENSOR_TYPES: tuple[type[Sensor], ...] = (IMU, Magnetometer, StarTracker, SunSensor, CoarseSunSensors, GnssReceiver)


def face_mount(face: str, lengths: tuple) -> Mount:
    """A mount at the center of a bus face ('+X' …), looking out along the face normal."""
    n = FACE_NORMALS[face]
    half = np.asarray(lengths, float) / 2.0
    return Mount(location=f'{face} face', position_m=tuple(n * half), boresight=tuple(n))


def default_sensors(lengths=(0.24, 0.10, 0.34)) -> tuple:
    """
    The starting suite: IMU off-center inside the bus, a magnetometer, a sun sensor, a star tracker
    and a GNSS receiver with its patch antenna on +Z.

    At the J2000 default epoch the Sun is near ECI −Y.  The sun sensor faces −Y
    and the star tracker faces away from the Sun (+Y), so both work while the bus
    holds the default (identity) target.
    """
    return (
        IMU.from_datasheet('Analog Devices ADIS16505-1',
                           Mount('Internal (off-center)', (0.08, 0.03, 0.10), (0.0, 0.0, 1.0))),
        Magnetometer.from_datasheet('PNI RM3100',
                                    Mount('Internal (near -Y face)', (0.0, -0.03, 0.0), (0.0, -1.0, 0.0))),
        SunSensor.from_datasheet('NewSpace Systems NFSS-411', face_mount('-Y', lengths)),
        StarTracker.from_datasheet('Blue Canyon Technologies NST', face_mount('+Y', lengths)),
        GnssReceiver.from_datasheet('NovAtel OEM719 (space-licensed firmware)', face_mount('+Z', lengths)),
    )


def ideal_sensors() -> tuple:
    """Noise-free magnetometer and an all-sky sun sensor: what the engine assumed before sensor models."""
    return (
        Magnetometer(name='Magnetometer', product='ideal', noise_nT=0.0, rate_hz=1e9),
        SunSensor(name='Sun sensor', product='ideal', accuracy_deg=0.0, fov_deg=360.0, rate_hz=1e9),
    )


__all__ = ['GnssReceiver', 'IMU', 'Magnetometer', 'StarTracker', 'SunSensor', 'CoarseSunSensors', 'Sensor', 'SensorRun', 'Mount',
           'Reading', 'Truth', 'SENSOR_TYPES', 'face_mount', 'default_sensors', 'ideal_sensors',
           'products_of']
