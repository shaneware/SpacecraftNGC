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
    summary=('A fictional 6U Earth-observation CubeSat: a real multispectral push-broom imager '
             '(Simera Sense MultiScape100: 4.75 m ground sample distance, 19.4 km swath) in a 500 km '
             'sun-synchronous orbit with a 10:30 ascending node, operated for 3 years.'),
    bus=REFERENCE_BUS,
    epoch_jd=EPOCH_JD,
    orbit=OrbitalElements(sma_km=SMA_KM, ecc=0.0005, inc_deg=round(sun_synchronous_inclination(SMA_KM), 3),
                          raan_deg=round(raan_for_ltan(LTAN_H, EPOCH_JD), 3), argp_deg=0.0, nu_deg=0.0),
    payload={'instrument': 'Simera Sense MultiScape100 multispectral push-broom imager', 'gsd_m': 4.75,
             'swath_km': 19.4, 'line_time_ms': 0.67},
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
    R('MIS-001', 'RefSat-6 shall image ground targets between 60°S and 60°N at 5 m ground sample distance '
      'or finer.',
      'The users\' agricultural survey areas; 5 m resolves individual fields.  The imager gives 4.75 m at '
      'nadir; off nadir the pixels grow, so this sets how far the spacecraft may roll to reach a target.',
      'Analysis', 5, check='imaging_gsd'),
    R('MIS-002', 'Images shall be geolocated to 150 m (3σ) without ground control points.',
      'Lets images be mapped automatically; 150 m is 32 pixels.', 'Analysis', 5, check='geolocation'),
    R('MIS-003', 'Each commanded target shall pass within 2 km of the centre line of the imaged strip (3σ).',
      'The users\' survey parcels are up to 15 km across; 2 km off centre keeps a 15 km parcel inside the '
      '19.4 km swath: (19.4 − 15) / 2 = 2.2 km.', 'Analysis', 5, check='target_in_swath'),
    R('MIS-004', 'RefSat-6 shall recover from deployer separation without ground contact.',
      'The first ground pass may be hours after separation.', 'Analysis', 4, check='separation_recovery'),
    R('MIS-005', 'RefSat-6 shall operate for 3 years in its 500 km sun-synchronous orbit.',
      'Mission lifetime; drives momentum management and wear.', 'Analysis', 6, check='mission_lifetime'),
    R('MIS-006', 'Operators shall have RefSat-6\'s recorded housekeeping for at least 99% of the mission, each '
      'sample on the ground within 24 hours of being recorded.',
      'Anomaly investigation starts from the record before the anomaly, which is usually out of contact.  A day '
      'keeps an investigation in step with the next day\'s plan; 99% allows the link\'s scattered losses but no '
      'long hole.', 'Analysis', 6, check='housekeeping_delivery'),

    # ---- ADCS: the share of each mission need the attitude system owns
    R('ADCS-001', 'The ADCS shall reduce body rate from up to 5 °/s per axis to below 0.5 °/s within 3 orbits, '
      'using only the magnetometer and magnetorquers.',
      'Tip-off rates from CubeSat deployers are typically a few °/s; 3 orbits keeps the battery positive '
      'while the panels are not Sun-pointed.  Rods and magnetometer are the most reliable hardware.',
      'Analysis', 1, parent='MIS-004', check='detumble'),
    R('ADCS-002', 'The ADCS shall hold the commanded attitude to 0.1° absolute pointing error (3σ) while imaging.',
      'MIS-003 allows 2 km at 500 km = 0.23°; ADCS gets 0.1°, the rest goes to payload alignment, '
      'thermal distortion and orbit knowledge (the pointing budget: analysis/pointing_budget.py).',
      'Analysis', 5, parent='MIS-003', check='pointing_hold'),
    R('ADCS-003', 'The ADCS shall know the attitude to 0.015° (3σ) while imaging.',
      'MIS-002: 150 m at 500 km = 0.017°; a little is reserved for timing and alignment.',
      'Analysis', 2, parent='MIS-002', check='knowledge_hold'),
    R('ADCS-004', 'Relative pointing error shall be below 0.01° (3σ) over any 10 s while imaging.',
      'Push-broom images distort if the line of sight wanders during a strip: 0.01° is 87 m, 18 pixels, '
      'over 10 s (70 km of strip).  The ground removes slower wander using the attitude telemetry.',
      'Analysis', 5, parent='MIS-001', check='relative_pointing'),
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
      'Leaves 90% of the processor for the rest of the flight software.', 'Test', 8),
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
    R('ADCS-014', 'Every axis of the attitude pointing loop shall have at least 6 dB of gain margin and 30° of '
      'phase margin, analyzed in discrete time at the flight-software rate.',
      'Margins cover what the model leaves out: inertia error, actuator lag, sensor delay.  6 dB lets the loop '
      'gain double (or halve) before instability; 30° tolerates extra delay of PM/ωc.  NASA GSFC-STD-1000 Rev G, '
      'rule 1.30 (Controller Stability Margins); the rule names sample-data and delay effects for the analysis.',
      'Analysis', 5, parent='ADCS-002', check='loop_margins'),

    # ---- Simulation: why the analysis can be believed
    R('ADCS-015', 'While imaging, the line-of-sight rate error shall be below 0.008 °/s (3σ).',
      'The image of a point must move less than 1/3 pixel during one integration: 32 TDI stages of 0.67 ms '
      'lines take 21.5 ms, and 1/3 of a 9.48 µrad pixel in 21.5 ms is 1.5e-4 rad/s = 0.0084 °/s.',
      'Analysis', 5, parent='MIS-001', check='smear'),
    R('ADCS-016', 'With the star tracker lost, the ADCS shall know the attitude to 2° (3σ) from the sun sensor, '
      'magnetometer and gyro, using the calibration uploaded after commissioning.',
      'A star-tracker outage must not end the mission: 2° keeps the array on the Sun and the imager out of '
      'it while the ground recovers.  Uncalibrated, the magnetometer\'s hard and soft iron alone put the '
      'field direction several degrees off.  The calibration is fitted once on the ground (ADCS-011, '
      'ADCS-012) and only holds for the unit it was fitted on.',
      'Analysis', 5, parent='ADCS-013', check='calibration_upload'),
    R('ADCS-017', 'From any tip-off within ADCS-001 (up to 5 °/s per axis), at any attitude and any point in '
      'the orbit, autonomous separation recovery shall keep the battery above the safe-mode trip (25%).',
      'MIS-004 asks for recovery; this asks for it with margin.  Until sun-safe turns the array to the Sun '
      'the battery only drains, and how far depends on the tip-off, the attitude and when eclipse comes.  '
      'One worst-looking case cannot show the margin: a Monte Carlo over all of them, plus the corners of '
      'the rate box, can.', 'Analysis', 5, parent='MIS-004', check='tipoff_battery'),

    # ---- Navigation: where the spacecraft is, and when
    R('NAV-001', 'With GNSS fixes, the onboard position shall be known to 10 m (3σ).',
      'The geolocation budget (MIS-002) carries the position error straight onto the ground: 10 m of the '
      '150 m.  A single-frequency receiver gives a few metres in open sky; 10 m leaves room for poor geometry '
      'when the antenna tilts away from the zenith.',
      'Analysis', 7, parent='MIS-002', check='nav_with_fixes'),
    R('NAV-002', 'Through a GNSS outage of one orbit, the onboard position shall stay within 100 m (3σ), and '
      'the navigation\'s own 3σ shall bound the error.',
      'A receiver reset or a long tilt away from the sky must not stop imaging.  100 m in place of NAV-001\'s '
      '10 m keeps geolocation inside MIS-002\'s 150 m (root sum of squares with the attitude terms).  The '
      'bound matters as much as the size: the planner and the ground decide from the reported 3σ, and a '
      'filter that claims more than it knows misleads both.',
      'Analysis', 7, parent='MIS-002', check='nav_outage'),

    # ---- C&DH and communications: the record operators work from
    R('CDH-001', 'The recorder shall hold twice the largest backlog of housekeeping predicted over two days of '
      'contacts.',
      'Data waiting for a contact are lost if the recorder fills.  The backlog is not just the longest gap '
      'between contacts: passes too low to play back let data pile up across several gaps.',
      'Analysis', 6, parent='MIS-006', check='recorder_sizing'),
    R('CDH-002', 'Pointing at nadir, the downlink shall have at least 3 dB of margin above 10° elevation.',
      'Between 3 dB and −3 dB of margin, packet loss rises from 4 in 10 million to one in two.  The 3 dB covers '
      'what the budget leaves out: fades, interference, errors in the antenna pattern.  Playback starts at 10°.',
      'Analysis', 6, parent='MIS-006', check='link_margin'),
    R('CDH-003', 'After time correlation, housekeeping time tags shall be within 50 ms of UTC (3σ).',
      'An anomaly timeline puts on-board events beside ground commands and passes.  50 ms is half a 10 Hz '
      'control step, so the order of on-board steps is kept.',
      'Test', 6, parent='MIS-006', check='telemetry_timing'),
    R('CDH-004', 'Locked to GNSS, on-board time shall be within 1 µs of GPS time (3σ); through a one-orbit GNSS '
      'outage, within 1 ms.',
      'Image time tags place the image along the track: at 7 km/s ground speed, 1 ms is 7 m, the timing '
      'allocation in the geolocation budget (MIS-002).  Ground correlation alone (CDH-003) gives tens of '
      'milliseconds; the GNSS pulse per second gives nanoseconds while the receiver has a fix, and the '
      'crystal must hold 1 ms through an outage.',
      'Analysis', 7, parent='MIS-002', check='gnss_time'),
    R('SIM-001', 'The truth geomagnetic field shall match an independent IGRF implementation within 1 nT.',
      'Every magnetic analysis inherits this error.', 'Test', 1, check='sim_igrf'),
    R('SIM-002', 'Disturbance torques shall change the angular momentum by their integrated impulse, '
      'within 0.5%.',
      'Proves the disturbances enter the dynamics correctly, not just that they are computed.',
      'Test', 1, check='sim_impulse'),
    R('SIM-003', 'The flight attitude estimator shall be statistically consistent: over 20 Monte Carlo runs of the '
      'reference hold, its ensemble-average attitude NEES shall lie between 0.5 and 2 times its 3 degrees of '
      'freedom.',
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
