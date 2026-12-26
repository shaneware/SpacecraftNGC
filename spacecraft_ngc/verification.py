"""
The verification matrix: run the check behind every requirement that has one.

    python -m spacecraft_ngc.verification                 # every check (a few minutes)
    python -m spacecraft_ngc.verification --fast          # only the checks that take seconds
    python -m spacecraft_ngc.verification ADCS-001 SIM-002
    python -m spacecraft_ngc.verification --markdown verify-artifacts/verification.md

A requirement with no check yet shows the roadmap phase that will verify it.
A check measures, compares against the requirement's number, and says why it
passed or failed.  A failure is a finding, not a bug in the check: ADCS-002
fails today because a PD controller leaves a steady error against a constant
disturbance torque, and fixing that is control design (Phase 5).

Mission checks run single nominal cases of the reference mission; dispersions
(Monte Carlo over tip-off, inertia, sensor errors) arrive with Phase 5.
"""

import sys
import time
from dataclasses import dataclass, replace
from functools import lru_cache
from typing import Callable, Optional

import numpy as np

from .buses import bus_preset
from .control.laws import BdotDetumble, PDWheels
from .consistency import consistency
from .estimation import MekfEstimator, PerfectKnowledge
from .fidelity import FIDELITIES
from .mission import REFERENCE_MISSION, REQUIREMENTS, REQUIREMENTS_BY_ID, Requirement
from .physics.magnetorquer import MagnetorquerAssembly, default_rods
from .physics.orbit import MU_EARTH
from .physics.reaction_wheel import WheelAssembly, default_wheels
from .sensors import default_sensors
from .fsw.messages import AdcsMode, FswEvent, Monitor, Opcode
from .simulation import SimConfig, run_simulation


@dataclass(frozen=True)
class CheckResult:
    passed: bool
    measured: str      # the number compared against the requirement
    detail: str = ''   # why, and what to look at


def orbit_period_s(mission=REFERENCE_MISSION) -> float:
    a = mission.orbit.sma_km * 1e3
    return float(2 * np.pi * np.sqrt(a**3 / MU_EARTH))


def reference_config(**overrides) -> SimConfig:
    """The reference mission's spacecraft, orbit and epoch, with overrides."""
    m = REFERENCE_MISSION
    bus = bus_preset(m.bus)
    lengths = (bus.length_x, bus.length_y, bus.length_z)
    base = dict(spacecraft=bus, magnetorquers=MagnetorquerAssembly(default_rods(lengths)),
                sensors=default_sensors(lengths), orbital_elements=m.orbit, epoch_jd=m.epoch_jd)
    base.update(overrides)
    return SimConfig(**base)


def flight_config(**overrides) -> SimConfig:
    """The reference mission as flown: the RefSat-6 flight layout and the MEKF, with overrides."""
    from .layouts import apply_layout
    return replace(apply_layout(reference_config(), 'RefSat-6 flight layout'), estimator=MekfEstimator(),
                   **overrides)


def _three_sigma(x: np.ndarray) -> float:
    return float(np.percentile(np.abs(x), 99.73))


def _run(cfg, seed=0):
    return run_simulation(cfg, rng=np.random.default_rng(seed))


# --------------------------------------------------------------------------- mission checks

def check_detumble() -> CheckResult:
    """ADCS-001: B-dot from 5 °/s per axis to below 0.5 °/s within 3 orbits."""
    period = orbit_period_s()
    limit = np.radians(0.5)
    cfg = reference_config(control=BdotDetumble(settle_threshold=limit),
                           omega0=np.radians([5.0, -5.0, 5.0]), duration_s=3 * period, dt_out=10.0)
    r = _run(cfg)
    t = r.settling_time_s
    final = np.degrees(np.linalg.norm(r.omega_hist[-1]))
    if t is None:
        return CheckResult(False, f'not below 0.5 °/s after 3 orbits (final {final:.2f} °/s)')
    return CheckResult(t <= 3 * period, f'{t / period:.2f} orbits ({t / 60:.0f} min)',
                       f'nominal tip-off 8.7 °/s; final rate {final:.3f} °/s')


def _hold(estimator, **kw):
    """One orbit holding the epoch attitude with wheels, on the original reference spacecraft."""
    control = kw.pop('control', None) or PDWheels(**kw.pop('law', {}))
    cfg = reference_config(control=control, estimator=estimator,
                           wheels=WheelAssembly(default_wheels()), omega0=np.zeros(3),
                           duration_s=kw.pop('duration_s', orbit_period_s()), dt_out=kw.pop('dt_out', 5.0), **kw)
    return cfg, _run(cfg)


def check_pointing_hold() -> CheckResult:
    """
    ADCS-002 (preliminary): control error alone, with perfect knowledge and every
    disturbance, flying the mode manager's pointing law (PID by default since Phase 5).
    The PD run alongside shows what the integral removed.
    """
    from .fsw.modes import ModeConfig
    law = ModeConfig().pointing()
    cfg, r = _hold(PerfectKnowledge(), control=law)
    err = _three_sigma(r.angle_error_hist)
    pd_cfg, pd = _hold(PerfectKnowledge())
    pd_err = _three_sigma(pd.angle_error_hist)
    tau = np.sqrt(np.mean(sum(np.linalg.norm(v, axis=1) ** 2 for v in r.disturbance_hist.values())))
    return CheckResult(err <= 0.1, f'{err:.3f}° (3σ control error, {law.label})',
                       f'PD on the same run: {pd_err:.3f}°, the steady error ≈ 2τ/Kp = '
                       f'{np.degrees(2 * tau / pd_cfg.control.kp):.2f}° that a spring leaves against the '
                       f'disturbance torque (RMS {tau:.1e} N·m, mostly residual dipole).  The integral '
                       'supplies that torque itself; knowledge error adds to what remains.')


@lru_cache(maxsize=1)
def _mekf_hold():
    """One orbit of nadir pointing (mission phase 4) on the flight layout: the imaging attitude family."""
    return _modes_run(4, orbit_period_s())


def check_knowledge_hold() -> CheckResult:
    """ADCS-003: knowledge error of the MEKF over a whole orbit of nadir pointing, the attitude imaging starts from."""
    cfg, r = _mekf_hold()
    err = _three_sigma(r.knowledge_error_deg)
    sources = np.array(r.q_source_hist)
    share = ', '.join(f'{src} {np.mean(sources == src) * 100:.0f}% (3σ {_three_sigma(r.knowledge_error_deg[sources == src]):.3f}°)'
                      for src in sorted(set(sources), key=lambda x: -np.mean(sources == x)))
    blind = ', '.join(f'{name}: {", ".join(reasons)}' for name, reasons in r.unavailable_reasons.items() if reasons)
    return CheckResult(err <= 0.015, f'{err:.3f}° (3σ knowledge error)',
                       f'RefSat-6 flight layout in nadir pointing (star tracker toward zenith).  MEKF, last '
                       f'update from {share}.  Unavailable: {blind or "none"}.')


NEES_RUNS = 20


@lru_cache(maxsize=1)
def _nees_ensemble():
    """NEES_RUNS runs of the nadir hold with independent noise, in parallel: their ensemble NEES."""
    from .analysis.campaign import child_seeds, run_parallel, simulate
    from .analysis.monte_carlo import MCResult
    cfg = _modes_config(4, orbit_period_s())
    return MCResult(run_parallel(simulate, [(cfg, s) for s in child_seeds(3, NEES_RUNS)])).ensemble_nees()


def check_mekf_consistency() -> CheckResult:
    """
    SIM-003: over NEES_RUNS runs of the nadir hold with independent noise, the ensemble-average
    attitude NEES is within a factor of 2 of its 3 degrees of freedom.  One run's NEES samples
    are correlated in time; independent runs are not, so the ensemble gives a sharp χ² band.
    """
    e = _nees_ensemble()
    ratio = e.mean / 3.0
    one = consistency(_mekf_hold()[1])
    return CheckResult(0.5 <= ratio <= 2.0,
                       f'ensemble NEES {e.mean:.2f} for 3 dof ({ratio:.2f}×), {e.in_band * 100:.0f}% in band',
                       f'{e.n_runs} runs; at each sample the mean NEES of the runs is tested against '
                       f'χ²(3N)/N, 95% band {e.lo[-1]:.2f} to {e.hi[-1]:.2f}.  A consistent filter stays inside '
                       f'about 95% of the time.  One run alone: mean {one.mean_attitude:.2f}, '
                       f'NIS {one.nis_per_dof:.2f} per dof.')


CAL_DRAWS = 8          # noise draws of the calibration pass: each requirement must hold on every one


def _calibrate_one(seed) -> dict:
    """
    Worker: one calibration pass of unit 7 with the noise from `seed`.  Fit on the first 60%,
    grade on the rest against truth.  Returns the fits and grades, not the run (it is large).
    """
    from .ground import downlink
    from .ground.gyro import calibrate_gyro
    from .ground.magnetometer import calibrate_magnetometer
    from .scenarios import SCENARIOS
    cfg = SCENARIOS['Calibration pass: maneuver for ground calibration'].to_config(reference_config())
    r = run_simulation(cfg, rng=np.random.default_rng(seed))
    d = downlink(r)
    fit = np.arange(len(r.t)) < 0.6 * len(r.t)
    mag, gyro = calibrate_magnetometer(d, mask=fit), calibrate_gyro(d, mask=fit)
    imu = next(n for n, k in r.sensor_kinds.items() if k == 'imu')
    K_true = r.sensor_errors[imu]['gyro_K']
    return dict(unit=r.hardware_seed, mag=mag, gyro=gyro,
                mag_before=_three_sigma(np.linalg.norm(d.mag_B - r.B_body_hist, axis=1)[~fit] * 1e9),
                mag_after=_three_sigma(np.linalg.norm(mag.apply(d.mag_B) - r.B_body_hist, axis=1)[~fit] * 1e9),
                K_before=float(np.abs(K_true - np.eye(3)).max()), K_after=float(np.abs(gyro.K - K_true).max()))


@lru_cache(maxsize=1)
def _calibration_campaign() -> list[dict]:
    """CAL_DRAWS calibration passes of flight unit 7, in parallel processes."""
    from .analysis.campaign import child_seeds, run_parallel
    return run_parallel(_calibrate_one, child_seeds(0, CAL_DRAWS))


def check_mag_calibration() -> CheckResult:
    """ADCS-011: magnetometer residual after the two-step ground calibration, on samples it did not see."""
    runs = _calibration_campaign()
    worst = max(runs, key=lambda c: c['mag_after'])
    return CheckResult(worst['mag_after'] <= 300.0,
                       f'{worst["mag_after"]:.0f} nT (3σ, worst of {len(runs)}), from {worst["mag_before"]:.0f} nT '
                       'uncalibrated',
                       f'ellipsoid fit to |B| from IGRF, then alignment to the star tracker; unit {worst["unit"]}, '
                       f'{len(runs)} noise draws, each fitted on the first 60% of the pass and graded on the rest; '
                       f'median {np.median([c["mag_after"] for c in runs]):.0f} nT')


def check_gyro_calibration() -> CheckResult:
    """ADCS-012: gyro scale-factor and alignment matrix from the calibration maneuver vs the star tracker."""
    runs = _calibration_campaign()
    worst = max(runs, key=lambda c: c['K_after'])
    return CheckResult(worst['K_after'] <= 1e-3,
                       f'{worst["K_after"] * 100:.3f}% worst element (worst of {len(runs)}), from '
                       f'{worst["K_before"] * 100:.2f}% uncalibrated',
                       f'{worst["gyro"].n_pairs} star-tracker rate pairs at {np.degrees(worst["gyro"].rate_rms):.2f} '
                       f'°/s RMS; median {np.median([c["K_after"] for c in runs]) * 100:.3f}%.  Telemetry carries '
                       'the gyro averaged over each 2 s frame (20 samples at 10 Hz): the mean of the two end samples '
                       'reads a 120 s sinusoid (ωΔt)²/12 = 0.09% low, which the fit took for scale factor.  The '
                       'maneuver tracks an attitude profile, so the star tracker sees the same sky on every pass.')


def check_calibration_upload() -> CheckResult:
    """
    ADCS-016: upload the fit of calibration pass 1 of flight unit 7, and fly one orbit on the
    same unit with new noise and no star tracker.  Also flown: no calibration, and the
    calibration on another unit, to show it belongs to the hardware it was fitted on.
    """
    from .consistency import attitude_error_vector
    from .fsw.calibration import SensorCalibration
    from .scenarios import SCENARIOS
    first = _calibration_campaign()[0]
    unit = first['unit']
    cal = SensorCalibration.from_fits(first['mag'], first['gyro'], f'calibration pass, unit {unit}')
    base = SCENARIOS[f'{REFERENCE_MISSION.name}: star-tracker outage on unit 7 (ADCS-016)'].to_config(
        reference_config())

    def knowledge(cfg) -> float:
        rr = _run(cfg, seed=2)                                  # new noise: not the calibration pass's
        e = np.degrees([np.linalg.norm(attitude_error_vector(a, b)) for a, b in zip(rr.q_est_hist, rr.q_hist)])
        return _three_sigma(np.asarray(e)[rr.t > 0.3 * rr.t[-1]])     # after the filter has converged

    cal_deg = knowledge(replace(base, calibration=cal))
    raw_deg = knowledge(base)
    other_deg = knowledge(replace(base, calibration=cal, hardware_seed=unit + 1))
    return CheckResult(cal_deg <= 2.0, f'{cal_deg:.2f}° (3σ) calibrated; {raw_deg:.1f}° uncalibrated',
                       f'Sun sensor, magnetometer and gyro on unit {unit}, after the filter converges.  The same '
                       f'calibration on unit {unit + 1}: {other_deg:.1f}°, worse than none, because a calibration '
                       'is a property of one unit.')


def _peak_fraction(cfg, r) -> tuple[float, int]:
    h_max = np.array([w.h_max for w in cfg.wheels.wheels])
    frac = np.abs(r.h_wheels_hist).max(axis=0) / h_max
    return float(frac.max()), int(frac.argmax())


def check_momentum_one_orbit() -> CheckResult:
    """ADCS-006: one orbit of disturbance momentum with no dumping, within 50% of capacity."""
    cfg, r = _hold(PerfectKnowledge(), law=dict(k_dump=0.0))
    peak, i = _peak_fraction(cfg, r)
    end = np.abs(r.h_wheels_hist[-1]) / np.array([w.h_max for w in cfg.wheels.wheels])
    return CheckResult(peak <= 0.5, f'{peak * 100:.1f}% of capacity (wheel {i + 1})',
                       f'end of orbit {np.round(end * 100, 1)}%: the secular part a whole day would add up')


def check_momentum_dumping() -> CheckResult:
    """ADCS-007: with magnetic dumping, every wheel below 80% of capacity over 6 orbits."""
    fid = replace(FIDELITIES['Quick'], field_model='igrf13')
    cfg, r = _hold(PerfectKnowledge(), fidelity=fid, duration_s=6 * orbit_period_s(), dt_out=20.0)
    peak, i = _peak_fraction(cfg, r)
    return CheckResult(peak <= 0.8, f'{peak * 100:.1f}% of capacity (wheel {i + 1})',
                       'Quick fidelity (2 s steps) with the full IGRF field and every disturbance')


# --------------------------------------------------------------------------- interface and simulation checks

def check_fsw_interface() -> CheckResult:
    """ADCS-009: generated code matches the ICD, and the byte wire format changes no result."""
    from .fsw import generate
    stale = generate.main(['--check']) != 0
    kw = dict(control=PDWheels(), wheels=WheelAssembly(default_wheels()), omega0=np.zeros(3),
              q0=np.array([0.1, 0.0, 0.0, 0.995]), duration_s=120.0, dt_out=5.0)
    a = _run(reference_config(fsw_target='python', **kw))
    b = _run(reference_config(fsw_target='python_wire', **kw))
    identical = all(np.array_equal(getattr(a, k), getattr(b, k))
                    for k in ('q_hist', 'omega_hist', 'm_cmd_hist', 'wheel_tau_hist', 'q_est_hist'))
    ok = identical and not stale
    return CheckResult(ok, 'bit-identical' if identical else 'results differ',
                       'generated code is stale: run python -m spacecraft_ngc.fsw.generate' if stale else
                       'in-process and byte-loopback runs agree to the last bit; '
                       'tests/test_fsw_interface.py also checks C++ reads the same bytes')


def check_sim_igrf() -> CheckResult:
    """SIM-001: IGRF within 1 nT of an independent implementation."""
    from .physics.geomagnetic import reference_errors_nT
    worst = float(reference_errors_nT().max())
    return CheckResult(worst <= 1.0, f'{worst:.1e} nT worst component',
                       'against ppigrf at three LEO points (physics/geomagnetic.py PPIGRF_REFERENCE)')


def check_sim_impulse(duration_s: float = 600.0) -> CheckResult:
    """SIM-002: with no actuators, ΔH (inertial) equals the integrated disturbance torque."""
    from .control.laws import FreeTumble
    from .physics.orbit import OrbitalElements
    from .utils.quaternions import quat_rotate
    cfg = SimConfig(magnetorquers=MagnetorquerAssembly([]), control=FreeTumble(), estimator=PerfectKnowledge(),
                    omega0=np.array([0.002, -0.001, 0.003]), duration_s=duration_s, dt_out=1.0,
                    fidelity=replace(FIDELITIES['Standard'], rtol=1e-9, atol=1e-12),
                    orbital_elements=OrbitalElements(sma_km=6678.0))   # 300 km: strong drag
    r = _run(cfg)
    I = cfg.spacecraft.I
    H = np.array([quat_rotate(q, I @ w) for q, w in zip(r.q_hist, r.omega_hist)])
    tau = np.array([quat_rotate(q, sum(v[i] for v in r.disturbance_hist.values())) for i, q in enumerate(r.q_hist)])
    impulse = np.trapezoid(tau, r.t, axis=0)
    rel = float(np.linalg.norm(H[-1] - H[0] - impulse) / np.linalg.norm(impulse))
    return CheckResult(rel <= 0.005, f'{rel * 100:.3f}% mismatch',
                       f'|impulse| {np.linalg.norm(impulse):.2e} N·m·s over {duration_s:.0f} s at 300 km')


# --------------------------------------------------------------------------- modes and operations (Phase 4)
# On the RefSat-6 flight layout, through the mode manager: each run starts in a mission
# phase's state, and a scripted ground sends commands at set times (or none at all).

def _modes_run(phase: int, duration_s: float, script=(), start=None, **overrides):
    """A run from `phase`'s state; `start` = (q0, ω0) replaces that state (mission_config sets it)."""
    cfg = _modes_config(phase, duration_s, script, start, **overrides)
    return cfg, _run(cfg, seed=1)


def _modes_config(phase: int, duration_s: float, script=(), start=None, **overrides):
    from .ops.phases import mission_config
    from .ops.segment import ScriptedGround
    cfg = mission_config(flight_config(**overrides), phase, phase)
    cfg = replace(cfg, duration_s=duration_s, ground=ScriptedGround(tuple(script), stations=(), need_contact=False))
    if start is not None:
        cfg = replace(cfg, q0=np.asarray(start[0], float), omega0=np.asarray(start[1], float))
    return cfg


def _last_orbit_sun_safe(r) -> tuple[float, float]:
    """
    (largest array–Sun angle in sunlight, net energy in Wh) over the last orbit.  Energy,
    not the change in charge: a full battery cannot charge further, yet is power positive.
    """
    last = r.t >= r.t[-1] - orbit_period_s()
    lit = last & ~r.eclipse_hist & (r.adcs_mode_hist == AdcsMode.SUN_SAFE)
    worst = float(np.nanmax(r.angle_error_hist[lit])) if lit.any() else float('nan')
    dt = np.diff(r.t, prepend=r.t[0])
    net_Wh = float(np.sum(((r.power_in_hist - r.load_hist) * dt)[last]) / 3600.0)
    return worst, net_Wh


def check_separation_recovery() -> CheckResult:
    """MIS-004: from 5 °/s tip-off, with no ground contact, to sun-safe and charging."""
    period = orbit_period_s()
    cfg, r = _modes_run(1, 5 * period, omega0=np.radians([5.0, -5.0, 5.0]))
    entered = [t for t, k, a, _ in r.events if k == FswEvent.ADCS_MODE and a == AdcsMode.SUN_SAFE]
    if not entered:
        return CheckResult(False, 'never reached SUN_SAFE in 5 orbits')
    worst, net = _last_orbit_sun_safe(r)
    commands = sum(1 for _, k, _, _ in r.events if k == FswEvent.COMMAND)
    ok = worst <= 30.0 and net > 0.0 and commands == 0
    return CheckResult(ok, f'sun-safe at {entered[0] / period:.2f} orbits; last orbit {worst:.1f}°, '
                           f'{net:+.1f} Wh',
                       f'tip-off 5 °/s per axis, no ground contact, {commands} commands; detumble then sun-safe '
                       f'are autonomous.  Last orbit: largest array–Sun angle in sunlight, and net energy; '
                       f'lowest charge {r.soc_hist.min():.0%}.')


TIPOFF_RUNS = 19      # random draws; the 8 corners of the rate box are flown as well


@lru_cache(maxsize=1)
def _tipoff_campaign():
    """Separation recovery, phases 1–2 for 3 orbits: TIPOFF_RUNS random tip-offs and the 8 corners."""
    from .analysis.tipoff import tipoff_campaign
    from .ops.phases import mission_config
    base = replace(mission_config(flight_config(), 1, 2), duration_s=3 * orbit_period_s())
    return tipoff_campaign(base, TIPOFF_RUNS, seed=0)


def check_tipoff_battery() -> CheckResult:
    """ADCS-017: lowest battery charge over a tip-off Monte Carlo of separation recovery."""
    from .analysis.tipoff import CORNERS
    mc, s = _tipoff_campaign()
    corner = s.soc_min[TIPOFF_RUNS:]
    ok = s.tripped == 0 and s.recovered == s.n
    return CheckResult(ok, f'lowest charge {s.soc_min.min():.3f} of {s.n} separations; {s.tripped} tripped',
                       f'{TIPOFF_RUNS} random tip-offs (±5 °/s per axis, any attitude, any orbit position, a new '
                       f'unit each) and the {len(CORNERS)} corners of the rate box, 3 orbits each from '
                       f'{s.soc0:.0%} charge.  Random: lowest {s.soc_min[:TIPOFF_RUNS].min():.3f}, median '
                       f'{np.median(s.soc_min[:TIPOFF_RUNS]):.3f}.  Corners: lowest {corner.min():.3f}.  '
                       f'{s.recovered}/{s.n} reached sun-safe, 95th percentile '
                       f'{np.nanpercentile(s.sun_safe_s, 95) / 60:.0f} min.')


def check_sun_safe() -> CheckResult:
    """ADCS-008: from the array turned away from the Sun, with the gyro, star tracker and a wheel failed."""
    from .faults import fault
    from .fsw import guidance as g
    from .fsw.uplink import fsw_params
    from .ops.phases import mission_config
    from .physics.orbit import elements_to_eci
    from .utils.frames import sun_vector_eci
    from .utils.quaternions import quat_mult
    period = orbit_period_s()
    base = mission_config(flight_config(), 2, 2)
    L = g.Layout(fsw_params(base))
    r0, _ = elements_to_eci(base.orbital_elements)
    away = g.unit(np.cross(L.array, [1.0, 0.0, 0.0]) if abs(L.array[0]) < 0.9 else np.cross(L.array, [0, 0, 1.0]))
    tilt = np.concatenate([np.sin(np.radians(75.0)) * away, [np.cos(np.radians(75.0))]])   # 150° about `away`
    q0 = quat_mult(g.sun_point(L, r0, sun_vector_eci(0.0, base.epoch_jd)), tilt)
    faults = (fault('gyro_failure', start_s=0.0), fault('star_tracker_loss', start_s=0.0),
              fault('wheel_failure', start_s=0.0, mode='off'))
    cfg, r = _modes_run(2, 3 * period, faults=faults, start=(q0, np.zeros(3)))
    worst, net = _last_orbit_sun_safe(r)
    start = float(r.angle_error_hist[np.flatnonzero(r.adcs_mode_hist == AdcsMode.SUN_SAFE)[0]])
    return CheckResult(worst <= 30.0 and net > 0.0, f'{worst:.1f}° (largest in sunlight, 3rd orbit)',
                       f'starts {start:.0f}° from the Sun with the gyro, star tracker and a wheel failed; '
                       f'net energy over the last orbit {net:+.1f} Wh.')


def check_slew_settle() -> CheckResult:
    """
    ADCS-005: a commanded 30° slew, settled within 0.1° (true attitude), timed from the
    command.  From nadir pointing, where the star tracker looks near zenith: a 30° roll
    of the nadir attitude at the command time, held inertially.
    """
    from .fsw import guidance as g
    from .fsw.uplink import fsw_params
    from .ops.phases import mission_config
    from .ops.segment import Scripted
    from .physics.orbit import elements_to_eci
    from .utils.frames import sun_vector_eci
    from .utils.quaternions import attitude_error_angle_deg, quat_mult
    t_cmd = 100.0
    base = mission_config(flight_config(), 4, 4)
    r, v = elements_to_eci(base.orbital_elements)
    r, _ = g.predict(r, v, t_cmd)
    q_nadir = g.nadir(g.Layout(fsw_params(base)), r, sun_vector_eci(t_cmd, base.epoch_jd))
    axis = np.array([1.0, 0.0, 0.0])                                   # roll about the track axis
    q_tgt = quat_mult(q_nadir, np.concatenate([np.sin(np.radians(15.0)) * axis, [np.cos(np.radians(15.0))]]))
    _, r = _modes_run(4, 600.0, [Scripted(t_cmd, Opcode.SET_INERTIAL_TARGET, arg=tuple(q_tgt))])
    err = np.array([attitude_error_angle_deg(q, q_tgt) for q in r.q_hist])
    inside = np.flatnonzero((err <= 0.1) & (r.t >= t_cmd))
    if not len(inside):
        return CheckResult(False, 'never within 0.1°', f'final error {err[-1]:.3f}°')
    reached = float(r.t[inside[0]] - t_cmd)
    hold = _three_sigma(err[inside[0]:])                    # 'settled' means it then stays within 0.1°
    know = _three_sigma(r.knowledge_error_deg[inside[0]:])
    return CheckResult(reached <= 120.0 and hold <= 0.1, f'within 0.1° at {reached:.0f} s; holds {hold:.3f}° (3σ)',
                       f'30° roll from nadir pointing, wheels and MEKF.  Rest to rest at 0.5 °/s and 0.05 °/s² '
                       f'takes 70 s.  Knowledge error after it {know:.3f}° (3σ); the rest of the hold error is '
                       'control.')


_FAULT_CASES = (   # (fault key, kwargs, monitor that must trip, ADCS mode at the end)
    ('gyro_failure', {}, 'IMU_NO_DATA', 'SUN_SAFE'),
    ('mag_stuck', {}, 'MAG_FROZEN', 'NADIR'),
    ('star_tracker_loss', {}, 'STAR_NO_SOLUTION', 'NADIR'),
    ('wheel_failure', {}, 'WHEEL_MISMATCH', 'SUN_SAFE'),
)


def check_loop_margins() -> CheckResult:
    """
    ADCS-014: every axis of the flight pointing loop has 6 dB of gain margin each way and
    30° of phase margin, in the discrete-time model at every flight-software rate offered.
    """
    from .analysis.linear import analyze
    from .fidelity import FSW_RATES_HZ
    from .fsw.modes import ModeConfig
    base = flight_config(modes=ModeConfig())
    reports = [analyze(replace(base, fsw_rate_hz=hz)) for hz in FSW_RATES_HZ]
    worst = min(reports, key=lambda rep: min(a.pm_deg for a in rep.axes))
    slowest = reports[0]
    gm = min(min(a.gm_upper_db, -a.gm_lower_db) for a in slowest.axes)
    return CheckResult(all(rep.meets() for rep in reports), worst.summary(),
                       f'Rates {", ".join(f"{hz:g}" for hz in FSW_RATES_HZ)} Hz.  At {1 / slowest.dt:g} Hz the '
                       f'smallest gain margin is {gm:.1f} dB: the zero-order hold delays each correction by '
                       'half a step, so the slower the flight software, the less margin.  Model: one axis, '
                       'rigid body, exact knowledge (analysis/linear.py).')


@lru_cache(maxsize=1)
def _imaging_budget():
    """
    The worst imaging geometry the flight software accepts: a 120 s strip at the
    off-nadir limit (the largest roll, so the longest slant range and coarsest pixels),
    flown from nadir pointing with the flight PID law and the MEKF.
    """
    from .analysis.pointing_budget import budget, imaging_pass
    from .fsw.modes import ModeConfig
    limit = ModeConfig().max_off_nadir_deg
    run, r, site = imaging_pass(flight_config(), limit, 120.0)
    return budget(run, r, site), limit


STRIP_SEEDS = tuple(range(100, 108))


@lru_cache(maxsize=1)
def _imaging_ensemble():
    """The same strip as _imaging_budget with STRIP_SEEDS independent noise draws, pooled."""
    from .analysis.pointing_budget import imaging_strips
    from .fsw.modes import ModeConfig
    return imaging_strips(flight_config(), ModeConfig().max_off_nadir_deg, STRIP_SEEDS)


def check_imaging_gsd() -> CheckResult:
    """MIS-001: GSD ≤ 5 m at the largest off-nadir angle the flight software accepts."""
    from .analysis.pointing_budget import GSD_REQ_M
    from .imaging import Imager, max_off_nadir_for_gsd
    b, limit = _imaging_budget()
    alt = REFERENCE_MISSION.orbit.sma_km * 1e3 - 6378137.0
    allowed = np.degrees(max_off_nadir_for_gsd(Imager.from_datasheet(), alt, GSD_REQ_M))
    return CheckResult(b.gsd_worst_m <= GSD_REQ_M and limit <= allowed,
                       f'{b.gsd_worst_m:.2f} m at {limit:.1f}° off nadir',
                       f'{b.imager.product}: {b.imager.ifov * 1e6:.2f} µrad pixels give '
                       f'{b.imager.gsd(alt)[0]:.2f} m at nadir; the GSD reaches {GSD_REQ_M:g} m at '
                       f'{allowed:.1f}°, so the flight software refuses targets beyond '
                       f'{limit:g}° (max_off_nadir_deg).')


def check_geolocation() -> CheckResult:
    """MIS-002: the geolocation budget, knowledge simulated, the rest allocated, within 150 m (3σ)."""
    from .analysis.pointing_budget import GEOLOCATION_REQ_M
    b, limit = _imaging_budget()
    worst = max(b.geo_rows, key=lambda row: row.value)
    return CheckResult(b.geolocation_3s_m <= GEOLOCATION_REQ_M, f'{b.geolocation_3s_m:.0f} m (3σ)',
                       f'Root sum of squares of {len(b.geo_rows)} terms at {limit:.0f}° off nadir; the '
                       f'largest is {worst.contributor.lower()} ({worst.value:.0f} m, {worst.kind}).  '
                       'Only the knowledge term is simulated (analysis/pointing_budget.py).')


def check_target_in_swath() -> CheckResult:
    """MIS-003: a commanded target passes within 2 km of the strip's centre line (3σ)."""
    from .analysis.pointing_budget import MISS_REQ_M
    b, _ = _imaging_budget()
    return CheckResult(b.miss_budget_m <= MISS_REQ_M and b.miss_m <= MISS_REQ_M,
                       f'{b.miss_budget_m:.0f} m budget (3σ); {b.miss_m:.0f} m flown',
                       f'Line-of-sight error {b.angle_3s_deg:.3f}° (3σ, with allocations) × '
                       f'{np.mean(b.slant_m) / 1e3:.0f} km slant range, with the GNSS error.  The flown '
                       'strip passed the site at the measured distance.')


def check_relative_pointing() -> CheckResult:
    """ADCS-004: RPE over any 10 s window below 0.01° (3σ) while imaging."""
    from .analysis.pointing_budget import RPE_REQ_DEG, RPE_WINDOW_S
    e = _imaging_ensemble()
    rpe = e.rpe_3s_deg
    lo, hi = e.spread(lambda b: b.rpe_3s_deg(RPE_WINDOW_S))
    return CheckResult(rpe <= RPE_REQ_DEG, f'{rpe:.4f}° (3σ over {len(e.strips)} strips)',
                       f'APE minus its {RPE_WINDOW_S:g} s running mean, on the line of sight, pooled over '
                       f'{e.n_samples} samples; one strip alone gives {lo:.4f} to {hi:.4f}°.  The APE itself is '
                       f'{e.ape_3s_deg:.3f}°.  The slow part of the error moves the strip; only the fast part '
                       'distorts it.')


def check_smear() -> CheckResult:
    """ADCS-015: line-of-sight rate error below 0.008 °/s (3σ): smear under 1/3 pixel."""
    from .analysis.pointing_budget import RATE_REQ_DEG_S
    e = _imaging_ensemble()
    b = e.strips[0]
    lo, hi = e.spread(lambda s: s.rate_3s_deg_s)
    return CheckResult(e.rate_3s_deg_s <= RATE_REQ_DEG_S,
                       f'{e.rate_3s_deg_s:.4f} °/s (3σ over {len(e.strips)} strips): {e.smear_3s_px:.2f} px smear',
                       f'Pooled over {e.n_samples} samples; one strip alone gives {lo:.4f} to {hi:.4f} °/s, '
                       f'because one strip\'s 3σ is nearly its largest sample.  {b.tdi} TDI stages integrate '
                       f'for {b.integration_s * 1e3:.1f} ms.  The rate is the difference of the {b.dt:g} s APE '
                       'samples: it sees wander at the control bandwidth, not jitter faster than the samples.')


def check_fault_response() -> CheckResult:
    """ADCS-013: each fault, injected in nadir pointing, found within 3 minutes and contained."""
    from .faults import fault
    start, rows, found_s, ok = 100.0, [], [], True
    for key, kw, monitor, end_mode in _FAULT_CASES:
        _, r = _modes_run(4, 900.0, faults=(fault(key, start_s=start, **kw),))
        trips = [t for t, k, a, _ in r.events if k == FswEvent.FAULT and Monitor(a).name == monitor]
        found = trips[0] - start if trips else None
        final = AdcsMode(int(r.adcs_mode_hist[-1])).name
        ok &= found is not None and found <= 180.0 and final == end_mode
        if found is not None:
            found_s.append(found)
        rows.append(f'{key}: {monitor} {"never" if found is None else f"+{found:.0f} s"} → {final}')
    return CheckResult(ok, f'slowest detection {max(found_s, default=float("nan")):.0f} s', '; '.join(rows))


def check_cpp_back_to_back() -> CheckResult:
    """SIM-004: replay Python runs' inputs into the C++ flight software; every output must agree."""
    from .fsw import back_to_back as bb
    from .fsw.cpp import CppUnavailable
    try:
        results = [(name, bb.back_to_back(cfg)) for name, cfg in bb.cases()]
    except CppUnavailable as e:
        return CheckResult(False, 'not run', f'no C++ build: {str(e).splitlines()[0]}')
    failed = [name for name, c in results if not c.passed]
    worst = max(c.worst_relative for _, c in results)
    steps = sum(c.steps for _, c in results)
    return CheckResult(not failed, f'{worst:.1e} worst relative difference',
                       f'{len(results)} estimator/law pairings, {steps} steps; tolerance {bb.TOLERANCE:.0e}' +
                       (f'; failed: {", ".join(failed)}' if failed else '; sources and counts identical'))


# --------------------------------------------------------------------------- telemetry checks

@lru_cache(maxsize=1)
def _data_budget():
    from .analysis.data_budget import data_budget
    return data_budget(flight_config())


@lru_cache(maxsize=1)
def _operations_run():
    """Phases 2–5 under MissionOperations: every contact through the C&DH and the link."""
    from .ops.phases import mission_config
    return _run(mission_config(flight_config(), 2, 5), seed=1)


def check_housekeeping_delivery() -> CheckResult:
    """MIS-006: the data budget's worst wait, and what a flown run delivered."""
    b, r = _data_budget(), _operations_run()
    s, tot = r.cdh_stats, r.archive.totals()
    left = s['recorded'] - s['backlog_packets']          # sent down; the rest is still on board
    delivered = tot['playback'] / left
    ok = (b.max_latency_s <= 86400.0 and not b.overwritten_bytes and not s['overwritten'] and delivered >= 0.99)
    return CheckResult(ok, f'{delivered:.2%} delivered; worst wait {b.max_latency_s / 3600:.1f} h',
                       f'Data budget over 2 days of contacts at nadir: {b.summary()}.  Flown phases 2–5 '
                       f'({r.t[-1] / 3600:.1f} h): {tot["playback"]:,} of {left:,} recorded packets played back '
                       f'intact, {s["backlog_packets"]} still on board at the end, none overwritten.')


def check_mission_lifetime() -> CheckResult:
    """MIS-005: wear and orbit decay over 3 years, from three orbits of routine operations."""
    from .analysis.lifetime import LifetimeAnalysis
    w = LifetimeAnalysis().run(reference_config(), lambda f, s: None).lifetime
    items = '; '.join(f'{name} {"✓" if ok else "✗"} {measured}' for name, ok, measured in w.checks())
    return CheckResult(w.passed, f'{w.alt_end_km:.0f} km after {w.years:g} y; battery {w.battery_life_used:.0%} '
                                 f'of cycle life',
                       f'{items}.  Orbit decay through the solar cycle from {w.epoch_year:.1f}: re-entry after '
                       f'{w.life_cycle_years:.1f} y.  The margin is the launch date: starting at solar maximum it '
                       f'would re-enter after {w.life_max_years:.1f} y.  Nadir pointing leads with the largest face '
                       f'({w.area_m2:.3f} m²); the smallest face forward ({w.min_area_m2:.3f} m²) gives '
                       f'{w.life_low_drag_years:.1f} y.')


def check_recorder_sizing() -> CheckResult:
    """CDH-001: recorder capacity against the largest backlog over two days."""
    b = _data_budget()
    peak, margin = b.peak_backlog_bytes, b.recorder_margin
    return CheckResult(margin >= 2.0, f'{margin:.1f}× the largest backlog',
                       f'{b.capacity_bytes / 1024:.0f} KiB recorder; largest backlog {peak / 1024:.0f} KiB.  Sizing '
                       f'from the longest gap ({b.longest_gap_s / 3600:.1f} h, {b.gap_bytes / 1024:.0f} KiB) would '
                       f'give half that: low passes add to the backlog without playing it back.')


def check_link_margin() -> CheckResult:
    """CDH-002: lowest link margin above the playback elevation, nadir pointing."""
    b = _data_budget()
    used = [c for c in b.contacts if c.playback_s > 0]
    return CheckResult(b.min_margin_db >= 3.0, f'{b.min_margin_db:.1f} dB lowest',
                       f'{len(used)} of {len(b.contacts)} contacts in 2 days rise above '
                       f'{b.playback_min_elevation_deg:.0f}°; the margin is lowest near 10° (range '
                       f'1,700 km), and is set mainly by range, then by the antenna gain toward the station.')


def check_telemetry_timing() -> CheckResult:
    """CDH-003: correlated time tags against the true time, over every packet of a flown run."""
    from .comms.clock import OnboardClock
    r = _operations_run()
    a = r.archive
    obt = np.array([row[0] for rows in a.rows.values() for row in rows])
    err = a.to_time(obt) - OnboardClock(flight_config().cdh.clock_drift_ppm).time(obt)
    worst = _three_sigma(err)
    passes = sum(1 for _, text in r.ops_log if text.startswith('AOS'))
    return CheckResult(worst <= 0.05, f'{worst * 1000:.2f} ms (3σ)',
                       f'{len(obt):,} packets; drift fitted {a.correlation.drift_ppm:.2f} ppm (true 20) from '
                       f'{len(a.correlation.obt):,} real-time packets over {passes} passes.  Each pair is off by '
                       f'{a.correlation.residual_s * 1000:.1f} ms (1σ, the time-stamp-to-transmit delay), but the '
                       f'fitted line averages them all.')


@lru_cache(maxsize=1)
def _navigation_run():
    """Routine operations at nadir: half an orbit of fixes, a one-orbit GNSS outage, then fixes again."""
    from .faults import fault
    from .ops.phases import mission_config
    period = orbit_period_s()
    start, outage = 3000.0, period
    cfg = flight_config(dt_out=10.0, faults=(fault('gnss_outage', start_s=start, duration_s=outage),))
    cfg = replace(mission_config(cfg, 5, 5, routine=True), duration_s=start + outage + 1500.0)
    return _run(cfg, seed=1), start, outage


def _nav_errors(r):
    from .fsw.messages import KnowledgeSource as K
    err = np.linalg.norm(r.r_nav_hist - r.r_eci, axis=1)
    sigma3 = 3.0 * np.linalg.norm(r.nav_sigma_hist[:, :3], axis=1)
    return err, sigma3, r.nav_source_hist == K.NAV_GNSS, r.nav_source_hist == K.NAV_PROPAGATED


def check_nav_with_fixes() -> CheckResult:
    """NAV-001: onboard position error while navigation uses GNSS fixes, after the first 5 minutes."""
    r, _, _ = _navigation_run()
    err, sigma3, gnss, _ = _nav_errors(r)
    use = gnss & (r.t > 300.0)
    worst = _three_sigma(err[use])
    e = r.r_nav_hist - r.r_eci
    nees = np.sum((e / r.nav_sigma_hist[:, :3]) ** 2, axis=1)[use].mean()
    return CheckResult(worst <= 10.0, f'{worst:.1f} m (3σ)',
                       f'{use.sum():,} samples on GNSS over {r.t[-1] / 3600:.1f} h of routine nadir operations; the '
                       f'filter reports {np.median(sigma3[use]):.1f} m (3σ, median).  Its NEES is {nees:.2f} '
                       f'against 3 for an honest covariance: the error runs {np.sqrt(nees / 3):.2f}× the reported σ.  '
                       'The uploaded prior was 700 m off.')


def check_nav_outage() -> CheckResult:
    """NAV-002: position error while propagating through a one-orbit outage, and whether the 3σ bounds it."""
    r, start, outage = _navigation_run()
    err, sigma3, _, prop = _nav_errors(r)
    span = prop & (r.t >= start) & (r.t <= start + outage + 10.0)
    worst, bound = float(err[span].max()), float((err[span] / sigma3[span]).max())
    back = r.t[(r.t > start + outage) & ~prop]
    again = (f'Fixes taken again {back[0] - start - outage:.0f} s after the outage ended.' if len(back)
             else 'Fixes did not return.')
    return CheckResult(worst <= 100.0 and bound <= 1.0, f'{worst:.0f} m worst; {bound:.2f} of the reported 3σ',
                       f'Propagated with gravity and J2 for {outage / 60:.0f} min; the reported 3σ grew to '
                       f'{sigma3[span].max():.0f} m.  {again}')


def check_gnss_time() -> CheckResult:
    """CDH-004: the GNSS-disciplined clock's error while locked, and its worst in holdover."""
    from .comms.clock import TimeService
    r, start, outage = _navigation_run()
    e, s = r.clock_error_hist, r.clock_state_hist
    locked = (s == TimeService.LOCKED) & (r.t > 120.0)
    hold = s == TimeService.HOLDOVER
    lk, ho = _three_sigma(e[locked]), float(np.abs(e[hold]).max()) if hold.any() else 0.0
    return CheckResult(lk <= 1e-6 and ho <= 1e-3, f'{lk * 1e9:.0f} ns locked (3σ); {ho * 1e6:.0f} µs worst holdover',
                       f'A 20 ppm crystal, swinging {flight_config().cdh.time_service.thermal_ppm} ppm with '
                       f'temperature each orbit, steered by a {flight_config().cdh.time_service.loop_time_s:.0f} s '
                       f'loop on the receiver\'s pulse per second; holdover lasted {hold.sum() * (r.t[1] - r.t[0]) / 60:.0f} '
                       'min.  Ground correlation alone gives CDH-003\'s figure.')


CHECKS: dict[str, Callable[[], CheckResult]] = {
    'detumble': check_detumble,
    'pointing_hold': check_pointing_hold,
    'knowledge_hold': check_knowledge_hold,
    'mekf_consistency': check_mekf_consistency,
    'mag_calibration': check_mag_calibration,
    'gyro_calibration': check_gyro_calibration,
    'momentum_one_orbit': check_momentum_one_orbit,
    'momentum_dumping': check_momentum_dumping,
    'fsw_interface': check_fsw_interface,
    'sim_igrf': check_sim_igrf,
    'sim_impulse': check_sim_impulse,
    'cpp_back_to_back': check_cpp_back_to_back,
    'separation_recovery': check_separation_recovery,
    'sun_safe': check_sun_safe,
    'slew_settle': check_slew_settle,
    'loop_margins': check_loop_margins,
    'fault_response': check_fault_response,
    'imaging_gsd': check_imaging_gsd,
    'geolocation': check_geolocation,
    'target_in_swath': check_target_in_swath,
    'relative_pointing': check_relative_pointing,
    'smear': check_smear,
    'calibration_upload': check_calibration_upload,
    'tipoff_battery': check_tipoff_battery,
    'housekeeping_delivery': check_housekeeping_delivery,
    'mission_lifetime': check_mission_lifetime,
    'recorder_sizing': check_recorder_sizing,
    'link_margin': check_link_margin,
    'telemetry_timing': check_telemetry_timing,
    'nav_with_fixes': check_nav_with_fixes,
    'nav_outage': check_nav_outage,
    'gnss_time': check_gnss_time,
}
FAST_CHECKS = ('fsw_interface', 'sim_igrf', 'sim_impulse', 'loop_margins')


@dataclass(frozen=True)
class Row:
    requirement: Requirement
    result: Optional[CheckResult]
    seconds: float = 0.0

    @property
    def status(self) -> str:
        if self.result is None:
            return f'Phase {self.requirement.phase}' if self.requirement.check is None else 'not run'
        return 'PASS' if self.result.passed else 'FAIL'


def run_matrix(ids=None, fast=False, progress=print) -> list[Row]:
    rows = []
    for req in REQUIREMENTS:
        selected = (ids is None or req.id in ids) and req.check and (not fast or req.check in FAST_CHECKS)
        if not selected:
            rows.append(Row(req, None))
            continue
        progress(f'{req.id}: running {req.check} ...')
        t0 = time.perf_counter()
        result = CHECKS[req.check]()
        rows.append(Row(req, result, time.perf_counter() - t0))
    return rows


def markdown(rows: list[Row], title: bool = True) -> str:
    """The matrix as a Markdown table; title=False leaves out the heading and mission summary
    (for a document that already has them, such as the design-review report)."""
    head = [f'# {REFERENCE_MISSION.name} verification matrix', '', REFERENCE_MISSION.summary, ''] if title else []
    out = head + ['| ID | Requirement | Parent | Method | Status | Measured | Notes |', '|---|---|---|---|---|---|---|']
    for row in rows:
        r, res = row.requirement, row.result
        out.append(f'| {r.id} | {r.text} | {r.parent or ""} | {r.method} | **{row.status}** | '
                   f'{res.measured if res else ""} | {res.detail if res else ""} |')
    return '\n'.join(out) + '\n'


def as_json(rows: list[Row]) -> str:
    """The matrix as JSON, dated: what was run, what it measured, and how long it took."""
    import json
    from datetime import datetime, timezone
    return json.dumps({
        'generated': datetime.now(timezone.utc).isoformat(timespec='seconds'),
        'mission': REFERENCE_MISSION.name,
        'rows': [dict(id=r.requirement.id, text=r.requirement.text, parent=r.requirement.parent or '',
                      method=r.requirement.method, status=r.status,
                      measured=r.result.measured if r.result else '', detail=r.result.detail if r.result else '',
                      seconds=round(r.seconds, 1)) for r in rows],
    }, indent=1, ensure_ascii=False) + '\n'


def main(argv) -> int:
    import argparse
    from pathlib import Path
    parser = argparse.ArgumentParser(prog='python -m spacecraft_ngc.verification', description=__doc__.split('\n\n')[0])
    parser.add_argument('ids', nargs='*', help='requirement IDs to check (default: all)')
    parser.add_argument('--fast', action='store_true', help='only the checks that take seconds')
    parser.add_argument('--markdown', metavar='PATH', help='also write the matrix as a Markdown table')
    parser.add_argument('--json', metavar='PATH', help='also write the results as JSON (the web GUI\'s evidence page)')
    args = parser.parse_args(argv)
    sys.stdout.reconfigure(encoding='utf-8', errors='replace')   # Windows consoles default to cp1252
    unknown = set(args.ids) - set(REQUIREMENTS_BY_ID)
    if unknown:
        parser.error(f'unknown requirement(s): {sorted(unknown)}')
    rows = run_matrix(set(args.ids) or None, fast=args.fast)
    print()
    for row in rows:
        res = row.result
        line = f'{row.requirement.id:9s} {row.status:8s}'
        if res:
            line += f' {res.measured}  ({row.seconds:.0f} s)\n{"":18s}{res.detail}'
        print(line)
    if args.markdown:
        Path(args.markdown).parent.mkdir(parents=True, exist_ok=True)
        Path(args.markdown).write_text(markdown(rows), encoding='utf-8', newline='\n')
        print(f'\nwrote {args.markdown}')
    if args.json:
        Path(args.json).parent.mkdir(parents=True, exist_ok=True)
        Path(args.json).write_text(as_json(rows), encoding='utf-8', newline='\n')
        print(f'\nwrote {args.json}')
    return 1 if any(row.status == 'FAIL' for row in rows) else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
