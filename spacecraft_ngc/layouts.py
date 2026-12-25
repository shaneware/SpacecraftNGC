"""
Spacecraft layouts: where the sensors, the solar array and the payload sit on the bus.

A layout is a design decision, and the modes depend on it:
  • sun-safe points the array normal at the Sun, so the sun sensors must see the Sun
    from that attitude;
  • nadir pointing points the imager at the Earth, so the star tracker must look
    elsewhere;
  • yaw about the imager's boresight is free, so guidance uses it to keep the array lit
    and the star tracker clear.

To add a layout: write a function (bus lengths) -> Layout and add it to LAYOUTS.
"""

from dataclasses import dataclass, replace
from typing import Callable

import numpy as np

from .physics.magnetorquer import MagnetorquerAssembly, default_rods
from .physics.reaction_wheel import WheelAssembly, default_wheels
from .sensors import (CoarseSunSensors, GnssReceiver, IMU, Magnetometer, Mount, StarTracker, SunSensor,
                      default_sensors, face_mount)


@dataclass(frozen=True)
class Payload:
    """An Earth-observation imager: where it looks, and how its detector lines are oriented."""
    name: str = 'Push-broom imager'
    boresight: tuple = (0.0, 0.0, -1.0)     # body axis it looks along
    track_axis: tuple = (1.0, 0.0, 0.0)     # body axis that must follow the ground track while imaging
    sun_exclusion_deg: float = 30.0         # Sun keep-out half-cone (stray light, detector damage)
    imager: str = 'Simera Sense MultiScape100'   # catalog product: optics and detector (imaging.py)
    tdi_stages: int = 32                    # TDI stages used: more signal, longer integration, more smear

    @property
    def axis(self) -> np.ndarray:
        return np.asarray(self.boresight, float)


@dataclass(frozen=True)
class Layout:
    name: str
    description: str
    sensors: tuple
    solar_panel_normals: tuple
    payload: Payload = None
    rods: tuple = None           # None: keep the configuration's rods
    wheels: tuple = None         # None: keep the configuration's wheels


STAR_CANT_DEG = 40.0


def generic_layout(lengths) -> Layout:
    """The original suite: sun sensor on −Y and star tracker on +Y, panels on ±Z; suits an inertial hold at J2000."""
    return Layout('Generic', 'Sun sensor on −Y, star tracker on +Y, panels on ±Z, no payload.',
                  default_sensors(lengths), ((0.0, 0.0, 1.0), (0.0, 0.0, -1.0)))


def refsat_layout(lengths) -> Layout:
    """
    RefSat-6 as flown:
      • array on +Y, the largest face (0.24 × 0.34 m) and the major inertia axis: sun-safe
        spins about a stable axis with the array on the Sun;
      • coarse sun sensors on every face, fine sun sensor on +Y beside the array;
      • imager on −Z: in nadir pointing +Z is at zenith;
      • star tracker on +Z, canted 40° toward −Y: 140° from nadir, so 72° clear of the Earth
        limb at 500 km, and away from the Sun when yaw puts the array sunward;
      • GNSS patch antenna on +Z, at the zenith while the imager looks at nadir.
    """
    c = np.radians(STAR_CANT_DEG)
    half_z = lengths[2] / 2.0
    star_mount = Mount(f'+Z face, canted {STAR_CANT_DEG:.0f}° toward −Y', (0.0, 0.0, half_z),
                       (0.0, -float(np.sin(c)), float(np.cos(c))))
    sensors = (
        IMU.from_datasheet('Analog Devices ADIS16505-1',
                           Mount('Internal (off-center)', (0.08, 0.03, 0.10), (0.0, 0.0, 1.0))),
        Magnetometer.from_datasheet('PNI RM3100',
                                    Mount('Internal (near -Y face)', (0.0, -0.03, 0.0), (0.0, -1.0, 0.0))),
        SunSensor.from_datasheet('NewSpace Systems NFSS-411', face_mount('+Y', lengths)),
        StarTracker.from_datasheet('Blue Canyon Technologies NST', star_mount),
        CoarseSunSensors.from_datasheet('Generic coarse sun sensors (one per face)',
                                        Mount('One photodiode per face', (0.0, 0.0, 0.0), (0.0, 1.0, 0.0))),
        GnssReceiver.from_datasheet('NovAtel OEM719 (space-licensed firmware)', face_mount('+Z', lengths)),
    )
    return Layout('RefSat-6 flight layout',
                  'Array, fine sun sensor on +Y; coarse sun sensors on every face; imager on −Z; '
                  'star tracker on +Z canted 40° toward −Y; GNSS antenna on +Z.',
                  sensors, ((0.0, 1.0, 0.0),), Payload(),
                  rods=tuple(default_rods(tuple(lengths))), wheels=tuple(default_wheels()))


def apply_layout(cfg, name: str):
    """cfg with the named layout's sensors, array, payload and actuators."""
    sc = cfg.spacecraft
    L = LAYOUTS[name]((sc.length_x, sc.length_y, sc.length_z))
    out = replace(cfg, sensors=L.sensors, solar_panel_normals=[np.array(n, float) for n in L.solar_panel_normals],
                  payload=L.payload)
    if L.rods is not None:
        out = replace(out, magnetorquers=MagnetorquerAssembly(list(L.rods)))
    if L.wheels is not None:
        out = replace(out, wheels=WheelAssembly(list(L.wheels)), h_wheels0=None)
    return out


LAYOUTS: dict[str, Callable] = {
    'RefSat-6 flight layout': refsat_layout,
    'Generic': generic_layout,
}
