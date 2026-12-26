"""
Anomaly drills: a hidden fault, telemetry only, and a graded diagnosis.

An on-call engineer gets a call: something is wrong with the spacecraft.  They have the
telemetry that has reached the ground, the event log, and their knowledge of the design.
The work is the same every time:

  1. Establish the timeline: when did the first symptom appear, and when could the
     ground first have seen it (the next contact's playback)?
  2. List what changed: which parameters left their trend, which events fired.
  3. Find the one cause that explains every symptom, and check it against the
     symptoms each other candidate would have produced (a dead star tracker and a
     latched-up one both stop giving solutions; only one draws extra current).
  4. Recommend the response.

A drill picks a fault, a unit and an onset time from its number (the same number
always gives the same drill), flies three orbits of routine operations, and hides
every truth plot.  The diagnosis names the unit, the fault and the onset:

    unit 30 points, fault 40 (15 for the right kind on the right unit), onset 30
    (full within a minute, none beyond 30 minutes).

The onset is the hardest part: FDIR events come after their persistence time, and a
fault that starts out of contact is seen only in 10-second playback samples.
"""

from dataclasses import dataclass, replace

import numpy as np

from ..faults import FAULT_TYPES, FAULTS_BY_KEY, fault

DIFFICULTIES = {
    'Any fault': tuple(f.key for f in FAULT_TYPES),
    'Quiet faults only': ('wheel_friction', 'gyro_bias_jump'),
}
UNIT_POINTS, FAULT_POINTS, KIND_POINTS, ONSET_POINTS = 30, 40, 15, 30
ONSET_FULL_S, ONSET_ZERO_S = 60.0, 1800.0

GYRO, MAG, STAR, GNSS, BUS = 'gyro (IMU)', 'magnetometer', 'star tracker', 'GNSS receiver', 'whole bus (no one unit)'
_FAMILY = {'wheel_failure': 'wheel', 'wheel_friction': 'wheel', 'star_tracker_loss': 'star',
           'star_latchup': 'star', 'mag_stuck': 'mag', 'mag_saturation': 'mag', 'gyro_failure': 'gyro',
           'gyro_bias_jump': 'gyro', 'rod_stuck': 'rod', 'external_torque': 'bus', 'gnss_outage': 'gnss',
           'gnss_position_jump': 'gnss'}

# What each fault looks like from the ground: the evidence a diagnosis should rest on.
SIGNATURES = {
    'wheel_failure': 'The wheel\'s momentum stops following its torque command (Telemetry: '
                     'ADCS_ACTUATORS.wheel_h against wheel_torque_cmd).  A seized wheel brakes to zero within '
                     'seconds and its momentum goes into the bus; a wheel whose driver is off coasts.  FDIR\'s '
                     'WHEEL_MISMATCH follows 10 s later, then SAFE: three wheels cannot lose one.',
    'wheel_friction': 'Nothing trips.  The wheel\'s drag (Trends: wheel drag) leaves zero and climbs in a '
                      'straight line; the pointing loop hides it by commanding a little more torque.  A ramp '
                      'fit gives the rate, the onset where it leaves zero, and the time left before the red '
                      'limit.',
    'gyro_bias_jump': 'Nothing trips.  One axis of the estimated gyro bias steps and settles over a few '
                      'minutes (Trends: gyro bias, step fit), with a burst of large NIS as the star tracker '
                      'corrects the attitude the gyro drifted.  The other axes do not move.',
    'rod_stuck': 'The rod\'s current-sense dipole disagrees with its command (Telemetry: '
                 'ADCS_ACTUATORS.rod_meas against rod_cmd), then FDIR\'s ROD_MISMATCH isolates it and '
                 'opens its power switch (ADCS_STATUS.power_off).  Pointing holds: the wheels absorb the '
                 'stuck dipole\'s torque for the few seconds before isolation.',
    'mag_saturation': 'One magnetometer axis sits at exactly the same value, sample after sample, while '
                      'the other two still move (Telemetry: ADCS_SENSORS.mag).  The field strength is then '
                      'far above the 20-50 µT of low orbit, and FDIR\'s MAG_FIELD_NORM isolates the sensor; '
                      'MAG_FROZEN does not trip, because two axes still change.',
    'mag_stuck': 'All three magnetometer axes repeat exactly (Telemetry: ADCS_SENSORS.mag): no noise at '
                 'all.  FDIR\'s MAG_FROZEN trips after 10 identical samples.',
    'star_latchup': 'The star tracker stops giving solutions (ADCS_SENSORS.valid bit 3) and the load '
                    'rises by a watt or two that no switch state explains (Trends: load residual).  FDIR '
                    'isolates it, power-cycles it (UNIT_RESET) and, after the boot, returns it to use '
                    '(UNIT_RECOVERED); the residual drops back to zero at the power cycle.',
    'star_tracker_loss': 'The star tracker stops giving solutions while the predicted geometry is clear, '
                         'with no change in the load.  FDIR isolates it and power-cycles it, but it never '
                         'comes back.',
    'gyro_failure': 'The IMU stops reporting (ADCS_SENSORS.valid bit 0, gyro readings absent).  FDIR\'s '
                    'IMU_NO_DATA trips after 5 s and the spacecraft goes SAFE: the wheel modes need the gyro.',
    'gnss_outage': 'Nothing trips and the attitude is unaffected.  Navigation reports NAV_SOURCE '
                   'PROPAGATED 10 s after the last fix, the satellite count drops to zero while the antenna '
                   'still faces the sky (Telemetry: NAV.sats, NAV.fix_age), and the 3σ position grows '
                   'slowly (Trends: navigation 3σ).  When fixes return the source goes back to GNSS and '
                   'the 3σ falls within a minute.',
    'gnss_position_jump': 'The receiver still reports a full set of satellites, but navigation rejects '
                          'its fixes (NAV_FIX_REJECTED, NAV.rejected counting up) and propagates.  If the '
                          'bad fixes last 60 s, NAV_RESET follows: the filter believes the receiver and the '
                          'onboard position steps by the offset, then steps back with a second reset when '
                          'the fixes recover.',
    'external_torque': 'Every unit is healthy, but the body rate and pointing error jump and the wheels '
                       'take up momentum on one axis together (Telemetry: ADCS_ATTITUDE.omega_est, '
                       'ADCS_ACTUATORS.wheel_h); RATE_LIMIT or POINTING_ERROR sends it SAFE.  The cause is '
                       'outside the ADCS: a stuck thruster, an impact, a deployable released.',
}
RESPONSES = {
    'wheel_failure': 'Keep the spacecraft in sun-safe; plan two-wheel operations or magnetic-only pointing '
                     'and ask the payload team which images are still possible.',
    'wheel_friction': 'Trend the drag every pass and forecast the red limit; run the wheel at a speed where '
                      'drag is lowest, warm the bearing if a heater is fitted, and plan for the wheel\'s loss '
                      'before FDIR has to isolate it.',
    'gyro_bias_jump': 'No action needed on board while the MEKF tracks it; note the new bias, and consider '
                      'a calibration maneuver to confirm it and upload a correction.',
    'rod_stuck': 'Leave the rod isolated; check the wheels\' momentum trend, since dumping now lacks one '
                 'axis, and lower the pointing duty if momentum grows.',
    'mag_saturation': 'Leave the magnetometer isolated (the estimator uses the field model); try a power '
                      'cycle from the ground, and check whether a rod near the sensor is stuck on.',
    'mag_stuck': 'Leave it isolated and try a power cycle from the ground; detumble would need the model '
                 'field and the gyro.',
    'star_latchup': 'Nothing more on board: the reset worked.  Log the latch-up time and orbit position: '
                    'latch-ups cluster in the South Atlantic Anomaly and at high latitude.',
    'star_tracker_loss': 'Plan operations without fine attitude: no imaging; sun sensor and magnetometer '
                         'keep nadir to about a degree.',
    'gyro_failure': 'Stay in sun-safe on the magnetometer; ask whether rate can be estimated from the star '
                    'tracker to allow wheel modes again.',
    'gnss_outage': 'Nothing urgent: gravity and J2 carry the orbit for hours.  Check whether imaging '
                   'targets still fall inside the propagated 3σ, power-cycle the receiver from the ground if '
                   'it does not recover, and uplink a ground orbit (TLE or state vector) for a long outage.',
    'gnss_position_jump': 'Compare the onboard orbit with ground tracking or the TLE; if the receiver is '
                          'wrong, disable it (navigation then propagates) and reload its ephemeris or reset '
                          'it.  Images taken while the position was wrong will be mislocated.',
    'external_torque': 'Recover from SAFE once the rate is steady, and look outside the ADCS: propulsion '
                       'valves, deployables, debris.  Check the orbit for a change.',
}


@dataclass(frozen=True)
class Drill:
    number: int
    difficulty: str
    fault: object            # the hidden faults.Fault, its start_s the onset
    unit: str                # the unit the answer should name
    duration_s: float

    @property
    def onset_s(self) -> float:
        return float(self.fault.start_s)


@dataclass(frozen=True)
class Answer:
    unit: str
    fault_key: str
    onset_s: float           # nan: no onset given


@dataclass(frozen=True)
class Grade:
    unit_points: int
    fault_points: int
    onset_points: int
    onset_error_s: float
    debrief: tuple           # lines of text

    @property
    def total(self) -> int:
        return self.unit_points + self.fault_points + self.onset_points


def unit_choices(n_wheels: int, n_rods: int) -> list[str]:
    return [GYRO, MAG, STAR, GNSS, *(f'wheel {i + 1}' for i in range(n_wheels)),
            *(f'rod {i + 1}' for i in range(n_rods)), BUS]


def fault_choices() -> list[tuple[str, str]]:
    """(key, label) of every fault a drill can hide."""
    return [(f.key, f.label) for f in FAULT_TYPES]


def answer_unit(f) -> str:
    family = _FAMILY[f.key]
    return {'wheel': lambda: f'wheel {f.wheel}', 'rod': lambda: f'rod {f.rod}', 'star': lambda: STAR,
            'mag': lambda: MAG, 'gyro': lambda: GYRO, 'gnss': lambda: GNSS, 'bus': lambda: BUS}[family]()


def make(number: int, difficulty: str, duration_s: float, n_wheels: int, n_rods: int,
         wheel_tol_Nm: float = 5e-5) -> Drill:
    """The drill with this number: the same number always gives the same fault."""
    rng = np.random.default_rng(number)
    key = str(rng.choice(DIFFICULTIES[difficulty]))
    onset = float(np.round(rng.uniform(0.15, 0.55) * duration_s))
    axis = str(rng.choice(list('xyz')))
    sign = float(rng.choice([-1.0, 1.0]))
    kw = {}
    if key == 'wheel_failure':
        kw = dict(wheel=int(rng.integers(1, n_wheels + 1)), mode=str(rng.choice(['seized', 'off'])))
    elif key == 'wheel_friction':
        # Grows to 50-85% of the FDIR tolerance by the end: nothing on board trips
        hours = (duration_s - onset) / 3600.0
        kw = dict(wheel=int(rng.integers(1, n_wheels + 1)),
                  growth_Nm_per_h=float(rng.uniform(0.5, 0.85) * wheel_tol_Nm / hours))
    elif key == 'gyro_bias_jump':
        kw = dict(axis=axis, jump_deg_s=float(sign * rng.uniform(0.01, 0.03)))
    elif key == 'rod_stuck':
        on = bool(rng.random() < 0.7)
        kw = dict(rod=int(rng.integers(1, n_rods + 1)), mode='on' if on else 'open', level=sign)
    elif key == 'mag_saturation':
        kw = dict(axis=axis)
    elif key == 'star_latchup':
        kw = dict(excess_W=float(np.round(rng.uniform(1.0, 2.0), 2)))
    elif key == 'gnss_outage':
        kw = dict(duration_s=float(np.round(rng.uniform(0.1, 0.3) * duration_s)))
    elif key == 'gnss_position_jump':
        d = rng.normal(size=3)
        kw = dict(jump_m=float(np.round(rng.uniform(200.0, 1000.0))), direction=tuple(d / np.linalg.norm(d)),
                  duration_s=float(rng.choice([30.0, 300.0])))
    elif key == 'external_torque':
        kw = {'torque_x_Nm': 0.0, 'torque_y_Nm': 0.0, 'torque_z_Nm': 0.0, f'torque_{axis}_Nm': 0.01 * sign}
    f = fault(key, start_s=onset, **kw)
    return Drill(number, difficulty, f, answer_unit(f), float(duration_s))


def config(drill: Drill, base):
    """The run a drill flies: routine imaging operations from nominal nadir, the fault hidden in it."""
    from .phases import mission_config
    cfg = mission_config(replace(base, faults=(drill.fault,)), 5, 5, routine=True)
    return replace(cfg, duration_s=drill.duration_s)


def parse_time(text: str) -> float:
    """Seconds from 'h:mm:ss' (as the event logs print it) or minutes (as the plots' axes)."""
    text = text.strip()
    if not text:
        return float('nan')
    if ':' in text:
        parts = [float(x) for x in text.split(':')]
        if len(parts) != 3:
            raise ValueError(f'{text!r}: give h:mm:ss, or minutes')
        return parts[0] * 3600.0 + parts[1] * 60.0 + parts[2]
    return float(text) * 60.0


def _hms(t: float) -> str:
    t = int(round(t))
    return f'{t // 3600}:{t % 3600 // 60:02d}:{t % 60:02d}'


def _describe(f) -> str:
    """The fault's parameters, in words."""
    from ..params import tunable_fields
    parts = []
    for field in tunable_fields(f):
        value = getattr(f, field.name)
        if field.name in ('enabled', 'start_s', 'wheel', 'rod') or (isinstance(value, float) and value == 0.0):
            continue
        label = field.metadata['label']
        parts.append(f'{label} {value:.3g}' if isinstance(value, float) else f'{label} {value}')
    return '; '.join(parts)


def grade(drill: Drill, answer: Answer, result=None) -> Grade:
    """Score a diagnosis and write the debrief."""
    from ..fsw.events import describe
    f = drill.fault
    unit_pts = UNIT_POINTS if answer.unit == drill.unit else 0
    if answer.fault_key == f.key:
        fault_pts = FAULT_POINTS
    elif answer.fault_key in _FAMILY and _FAMILY[answer.fault_key] == _FAMILY[f.key] and unit_pts:
        fault_pts = KIND_POINTS
    else:
        fault_pts = 0
    err = abs(answer.onset_s - drill.onset_s) if np.isfinite(answer.onset_s) else np.inf
    onset_pts = int(round(ONSET_POINTS * np.clip((ONSET_ZERO_S - err) / (ONSET_ZERO_S - ONSET_FULL_S), 0.0, 1.0)))

    label = FAULTS_BY_KEY[f.key].label
    given = FAULTS_BY_KEY[answer.fault_key].label if answer.fault_key in FAULTS_BY_KEY else '—'
    unit = drill.unit if drill.unit[-1].isdigit() else f'the {drill.unit}'      # 'wheel 2', 'the magnetometer'
    lines = [f'Drill #{drill.number}: {label.lower()} on {unit} from {_hms(drill.onset_s)} '
             f'(t = {drill.onset_s:.0f} s).',
             f'   {_describe(f)}' if _describe(f) else '',
             '',
             # Points first, so a long answer wraps after the score rather than through it
             f'Unit   {unit_pts:3d} / {UNIT_POINTS:<3d}  {answer.unit or "—"}',
             f'Fault  {fault_pts:3d} / {FAULT_POINTS:<3d}  {given}' +
             ('  (right kind, right unit)' if fault_pts == KIND_POINTS else ''),
             f'Onset  {onset_pts:3d} / {ONSET_POINTS:<3d}  ' +
             (f'{_hms(answer.onset_s)}  ({err / 60:.1f} min off)' if np.isfinite(err) else '—'),
             f'Total  {unit_pts + fault_pts + onset_pts:3d} / 100',
             '',
             'What it looked like',
             '   ' + SIGNATURES[f.key]]
    if result is not None:
        lines += ['', 'Timeline'] + [f'   {x}' for x in _timeline(drill, result, describe)]
    lines += ['', 'What the team would do next', '   ' + RESPONSES[f.key]]
    return Grade(unit_pts, fault_pts, onset_pts, float(err), tuple(lines))


def _timeline(drill: Drill, result, describe) -> list[str]:
    """When the fault began, when the ground could first know, and what FDIR did, in time order."""
    out = [(drill.onset_s, 'the fault begins')]
    contact = np.array([bool(c) for c in result.contact_hist])
    t = result.t
    in_contact = contact[np.searchsorted(t, drill.onset_s).clip(0, len(t) - 1)] if len(t) else False
    if in_contact:
        out.append((drill.onset_s + 0.1, 'a station is in view: real-time telemetry shows it at once'))
    else:
        aos = t[(t > drill.onset_s) & contact]
        out.append((aos[0], 'next contact: playback brings the first samples down') if len(aos) else
                   (np.inf, 'no contact before the end: the ground could not know'))
    a = result.archive
    if a is not None:
        for e in sorted(a.events.values(), key=lambda e: e.obt):
            text, fault = describe(e.kind, e.arg, e.detail)
            t_e = float(a.to_time(np.array([e.obt]))[0])
            if t_e >= drill.onset_s - 1.0 and (fault or 'mode' in text or 'back in use' in text):
                out.append((t_e, text + (f'  ({t_e - drill.onset_s:.0f} s after the onset)' if fault else '')))
    return [f'{_hms(t) if np.isfinite(t) else "  —   "}  {text}' for t, text in sorted(out, key=lambda x: x[0])]
