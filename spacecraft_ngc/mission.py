"""
RefSat-6: the reference mission every analysis is measured against.

RefSat-6 is fictional: a 6U CubeSat carrying a multispectral imager in a
500 km sun-synchronous orbit.  It exists so that each feature answers a
concrete question ("does detumbling finish in time?", "do the wheels
saturate?") against a written requirement, the way an ADCS engineer works.

Requirements flow down.  A mission requirement states what the user needs
(geolocate an image to 150 m); the ADCS requirement is the share of that
need the attitude system must meet (know the attitude to 0.015°).  Every
requirement has:
  • a rationale: why the number is what it is, so a later change can be judged;
  • a verification method: Analysis (simulation, calculation), Test (run the
    real thing and measure), Inspection (look at the design or code), or
    Demonstration (operate it and observe);
  • the roadmap phase that verifies it, and the check that does (verification.py).

Run the verification matrix:
    python -m spacecraft_ngc.verification
"""

from dataclasses import dataclass
from typing import Optional

import numpy as np

from .buses import REFERENCE_BUS
from .physics.orbit import MU_EARTH, R_EARTH, OrbitalElements
from .utils.frames import sun_vector_eci

J2 = 1.08262668e-3
EARTH_YEAR_S = 365.2422 * 86400.0


def sun_synchronous_inclination(sma_km: float, ecc: float = 0.0) -> float:
    """
    Inclination (deg) whose J2 nodal drift turns the orbit plane once a year,
    keeping the same local solar time at every equator crossing:
        dΩ/dt = −(3/2) J2 (R_E/p)² n cos i = 360°/year.
    """
    a = sma_km * 1e3
    n = np.sqrt(MU_EARTH / a**3)
    p = a * (1 - ecc**2)
    cos_i = -(2 * np.pi / EARTH_YEAR_S) / (1.5 * J2 * (R_EARTH / p) ** 2 * n)
    return float(np.degrees(np.arccos(cos_i)))


def raan_for_ltan(ltan_hours: float, epoch_jd: float) -> float:
    """RAAN (deg) that puts the ascending node at the given local solar time on the epoch."""
    s = sun_vector_eci(0.0, epoch_jd)
    sun_ra = np.degrees(np.arctan2(s[1], s[0]))
    return float((sun_ra + (ltan_hours - 12.0) * 15.0) % 360.0)


@dataclass(frozen=True)
class MissionPhase:
    name: str
    adcs_mode: str          # what the attitude system does
    entry: str              # what starts the phase
    exit: str               # what ends it


@dataclass(frozen=True)
class Requirement:
    id: str
    text: str
    rationale: str
    method: str                     # Analysis | Test | Inspection | Demonstration
    phase: int                      # roadmap phase that verifies it
    parent: Optional[str] = None    # the requirement this one flows down from
    check: Optional[str] = None     # key of a check in verification.CHECKS


@dataclass(frozen=True)
class Mission:
    name: str
    summary: str
    bus: str
    epoch_jd: float
    orbit: OrbitalElements
    payload: dict
    conops: tuple[MissionPhase, ...]


EPOCH_JD = 2461406.5                # 2027-01-01 00:00 UTC
SMA_KM = 6878.137                   # 500 km circular
LTAN_H = 10.5                       # 10:30 ascending node: morning light, less cloud

REFERENCE_MISSION = Mission(
    name='RefSat-6',
    summary=('A fictional 6U Earth-observation CubeSat: a multispectral push-broom imager '
             '(5 m ground sample distance, 10 km swath) in a 500 km sun-synchronous orbit '
             'with a 10:30 ascending node, operated for 3 years.'),
    bus=REFERENCE_BUS,
    epoch_jd=EPOCH_JD,
    orbit=OrbitalElements(sma_km=SMA_KM, ecc=0.0005, inc_deg=round(sun_synchronous_inclination(SMA_KM), 3),
                          raan_deg=round(raan_for_ltan(LTAN_H, EPOCH_JD), 3), argp_deg=0.0, nu_deg=0.0),
    payload={'instrument': 'multispectral push-broom imager', 'gsd_m': 5.0, 'swath_km': 10.0,
             'line_time_ms': 0.7},
    conops=(
        MissionPhase('Separation and detumble', 'B-dot with magnetometer and magnetorquers',
                     'deployer separation, up to 5 °/s per axis', 'body rate < 0.5 °/s'),
        MissionPhase('Sun-safe', 'point the solar panel at the Sun with sun sensors and magnetorquers',
                     'detumbled, or any fault', 'ground command, battery charged'),
        MissionPhase('Commissioning', 'calibrate the magnetometer and gyro; check out the star tracker '
                     'and wheels', 'ground command', 'calibrations uploaded'),
        MissionPhase('Nominal: nadir', 'nadir pointing with wheels and star tracker; magnetic momentum '
                     'dumping', 'commissioning complete', 'imaging window'),
        MissionPhase('Nominal: imaging', 'slew to and track a ground target', 'imaging window',
                     'target pass complete'),
    ),
)


R = Requirement
REQUIREMENTS: tuple[Requirement, ...] = (
    # ---- Mission level: what the users need
    R('MIS-001', 'RefSat-6 shall image ground targets between 60°S and 60°N at 5 m ground sample distance.',
      'The users\' agricultural survey areas; 5 m resolves individual fields.', 'Analysis', 5),
    R('MIS-002', 'Images shall be geolocated to 150 m (3σ) without ground control points.',
      'Lets images be mapped automatically; 150 m is 30 pixels.', 'Analysis', 5),
    R('MIS-003', 'Each commanded target shall fall within the central 60% of the 10 km swath (3σ).',
      'Leaves 2 km on each side for pointing error.', 'Analysis', 5),
    R('MIS-004', 'RefSat-6 shall recover from deployer separation without ground contact.',
      'The first ground pass may be hours after separation.', 'Analysis', 4, check='separation_recovery'),
    R('MIS-005', 'RefSat-6 shall operate for 3 years in its 500 km sun-synchronous orbit.',
      'Mission lifetime; drives momentum management and wear.', 'Analysis', 6),

    # ---- ADCS: the share of each mission need the attitude system owns
    R('ADCS-001', 'The ADCS shall reduce body rate from up to 5 °/s per axis to below 0.5 °/s within 3 orbits, '
      'using only the magnetometer and magnetorquers.',
      'Tip-off rates from CubeSat deployers are typically a few °/s; 3 orbits keeps the battery positive '
      'while the panels are not Sun-pointed.  Rods and magnetometer are the most reliable hardware.',
      'Analysis', 1, parent='MIS-004', check='detumble'),
    R('ADCS-002', 'The ADCS shall hold the commanded attitude to 0.1° absolute pointing error (3σ) while imaging.',
      'MIS-003 allows 2 km at 500 km = 0.23°; ADCS gets 0.1°, the rest goes to payload alignment, '
      'thermal distortion and orbit knowledge.',
      'Analysis', 5, parent='MIS-003', check='pointing_hold'),
    R('ADCS-003', 'The ADCS shall know the attitude to 0.015° (3σ) while imaging.',
      'MIS-002: 150 m at 500 km = 0.017°; a little is reserved for timing and alignment.',
      'Analysis', 2, parent='MIS-002', check='knowledge_hold'),
    R('ADCS-004', 'Relative pointing error shall be below 0.01° (3σ) over any 10 s while imaging.',
      'Push-broom images distort if the line of sight wanders during a strip.', 'Analysis', 5, parent='MIS-001'),
    R('ADCS-005', 'The ADCS shall slew 30° and settle within 0.1° in 120 s.',
      'Lets the imager reach targets off the ground track on one pass.', 'Analysis', 4, parent='MIS-001',
      check='slew_settle'),
    R('ADCS-006', 'The wheels shall store one orbit of disturbance momentum, with no dumping, using at most '
      '50% of their capacity.',
      'Momentum dumping can be paused (rods off near the magnetometer, eclipse power limits); 2× margin.',
      'Analysis', 1, parent='MIS-005', check='momentum_one_orbit'),
    R('ADCS-007', 'With magnetic momentum dumping, every wheel shall stay below 80% of its capacity '
      '(verified over 6 orbits).',
      'A wheel near saturation cannot absorb a slew or a disturbance; 80% leaves room for both.',
      'Analysis', 1, parent='MIS-005', check='momentum_dumping'),
    R('ADCS-008', 'In sun-safe mode the solar panel shall point within 30° of the Sun using only sun sensors, '
      'magnetometer and magnetorquers.',
      'cos 30° = 87% power: enough to charge after any single fault.', 'Analysis', 4, parent='MIS-004',
      check='sun_safe'),
    R('ADCS-009', 'All data between the ADCS flight software and the spacecraft shall pass through the '
      'messages defined in the ICD (spacecraft_ngc/fsw/ICD.md).',
      'One interface lets the same flight software run in Python, in C++ and on the flight processor.',
      'Test', 1, check='fsw_interface'),
    R('ADCS-010', 'The ADCS flight software shall run in C++ on the flight processor, completing each 10 Hz '
      'step in under 10 ms.',
      'Leaves 90% of the processor for the rest of the flight software.', 'Test', 7),
    R('ADCS-011', 'After on-orbit calibration the magnetometer residual error shall be below 300 nT (3σ).',
      'Field error turns directly into B-dot and momentum-dump error.', 'Analysis', 2,
      check='mag_calibration'),
    R('ADCS-012', 'After ground calibration, every element of the gyro scale-factor and alignment matrix '
      'shall be known to 0.1% (1e-3).',
      'A 0.1% error turns a 30° slew into 0.03° of attitude error, which the next star-tracker update '
      'removes; uncalibrated (0.5%), the same slew costs 0.15°, ten times the knowledge budget.',
      'Analysis', 2, parent='MIS-002', check='gyro_calibration'),
    R('ADCS-013', 'The ADCS shall detect a failed gyro, a frozen magnetometer, a failed star tracker or a failed '
      'reaction wheel within 3 minutes, isolate it, and continue without ground contact in the most capable '
      'mode the remaining hardware supports.',
      'Contacts cover minutes per orbit; a fault must be contained before the next pass.  3 minutes is 3% of an '
      'orbit, and at the 2 °/s rate limit the attitude cannot wander far.',
      'Analysis', 4, parent='MIS-005', check='fault_response'),

    # ---- Simulation: why the analysis can be believed
    R('SIM-001', 'The truth geomagnetic field shall match an independent IGRF implementation within 1 nT.',
      'Every magnetic analysis inherits this error.', 'Test', 1, check='sim_igrf'),
    R('SIM-002', 'Disturbance torques shall change the angular momentum by their integrated impulse, '
      'within 0.5%.',
      'Proves the disturbances enter the dynamics correctly, not just that they are computed.',
      'Test', 1, check='sim_impulse'),
    R('SIM-003', 'The flight attitude estimator shall be statistically consistent: over the reference hold its '
      'mean attitude NEES shall lie between 0.5 and 2 times its 3 degrees of freedom.',
      'Knowledge budgets, fault detection and the controller all trust the filter\'s covariance.  An '
      'overconfident filter ignores good measurements and can diverge without warning.',
      'Analysis', 2, check='mekf_consistency'),
    R('SIM-004', 'The C++ flight software shall reproduce the Python reference flight software: on the same '
      'inputs every real-valued output shall agree within 1e-9 (relative), and every knowledge source shall match.',
      'The C++ is what flies; the Python is what every analysis was run on.  Agreement lets the analyses stand '
      'for the flight code.', 'Test', 3, check='cpp_back_to_back'),
)
del R

REQUIREMENTS_BY_ID = {r.id: r for r in REQUIREMENTS}
