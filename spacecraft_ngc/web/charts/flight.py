"""
Flight charts: the physics of one run.  Each builder returns the cards of one page.

    attitude      attitude error, body rates, control torque, solar power (+ campaign bands)
    estimation    knowledge error by source, rate error and gyro bias, NEES, sensor availability
    navigation    orbit error in RTN against the filter's 3σ, satellites and source, GNSS time
    actuators     commanded against delivered per actuator, wheel momentum
    disturbances  each disturbance torque, and the momentum it would store
    calibration   the ground calibration fitted to this run's telemetry, graded against truth
"""

from __future__ import annotations

import numpy as np
import plotly.graph_objects as go

from ...comms.clock import TimeService
from ...consistency import chi2_band, consistency
from ...fsw.messages import KnowledgeSource as Src
from ...physics.disturbances import DISTURBANCES
from ...utils.quaternions import quat_rotate
from .common import Chart, band, empty, figure, line, minutes, series, spans, step, threshold, tokens


def attitude(ar, theme: str) -> list[Chart]:
    r, bands = ar.nominal, ar.bands
    t, c, k = minutes(r.t), series(theme), tokens(theme)
    x, y, z = c[:3]
    out = []

    fig = figure(theme, 'deg', log=True)
    if 'angle_error' in bands:
        b = bands['angle_error']
        band(fig, minutes(b.t), np.maximum(b.lo, 1e-4), b.hi, 'campaign 5–95%', x)
        line(fig, minutes(b.t), b.med, 'campaign median', x, width=1, dash='dot')
    line(fig, t, np.maximum(r.angle_error_hist, 1e-4), 'error', c[7])
    threshold(fig, 5.0, '5°', k['muted'])
    err = r.angle_error_hist
    stats = [('final', f'{err[-1]:.3g}°')] if len(err) else []
    detumble = not r.modes_enabled and getattr(r.config.control, 'key', '') in ('bdot', 'rate_damping', 'none')
    out.append(Chart('chart.attitude_error', 'Attitude error', fig, stats=stats,
                     subtitle='No target while detumbling: this only shows the tumble; watch the body rates'
                     if detumble else 'Angle between where the spacecraft points and where it should'))

    fig = figure(theme, 'deg/s')
    w = np.degrees(r.omega_hist)
    if 'omega' in bands:
        b = bands['omega']
        band(fig, minutes(b.t), np.degrees(b.lo), np.degrees(b.hi), 'campaign 5–95% |ω|', x)
    for i, (name, col) in enumerate(zip('xyz', (x, y, z))):
        line(fig, t, w[:, i], f'ω{name}', col, width=1.2)
    line(fig, t, np.linalg.norm(w, axis=1), '|ω|', k['neutral'], width=1.4, dash='dash')
    rate = np.linalg.norm(w, axis=1)
    out.append(Chart('chart.body_rates', 'Body rates', fig, subtitle='Spin about each body axis',
                     stats=[('final |ω|', f'{rate[-1]:.3g} °/s')] if len(rate) else []))

    fig = figure(theme, 'µN·m')
    tau = (r.tau_hist + r.wheel_tau_hist) * 1e6
    for i, (name, col) in enumerate(zip('xyz', (x, y, z))):
        line(fig, t, tau[:, i], f'τ{name}', col, width=1.1)
    out.append(Chart('chart.control_torque', 'Control torque', fig,
                     subtitle='Magnetic (m×B) plus wheel torque on the body'))

    fig = figure(theme, 'P / P max')
    spans(fig, t, r.eclipse_hist, k['faint'], 'eclipse', opacity=0.22)
    if 'power' in bands:
        b = bands['power']
        band(fig, minutes(b.t), b.lo, b.hi, 'campaign 5–95%', c[3])
    line(fig, t, r.power_hist, 'array power', c[3])
    fig.update_yaxes(range=[0, 1.05])
    out.append(Chart('chart.solar_power', 'Solar power', fig, subtitle='Array output as a fraction of full sun',
                     stats=[('mean', f'{np.mean(r.power_hist) * 100:.0f}%')] if len(r.power_hist) else []))
    return out


def _source_color(label: str, c) -> str | None:
    if 'truth' in label:
        return None
    if 'star' in label:
        return c[5]
    if 'dead reckoning' in label or 'gyro' in label:
        return c[7]
    if 'magnetometer' in label:
        return c[1]
    return c[3]


def estimation(ar, theme: str) -> list[Chart]:
    r = ar.nominal
    t, c, k = minutes(r.t), series(theme), tokens(theme)
    out = []

    fig = figure(theme, 'deg', log=True)
    src = np.array(r.q_source_hist)
    for s in dict.fromkeys(r.q_source_hist):
        col = _source_color(s, c)
        if col:
            spans(fig, t, src == s, col, s if s.startswith('MEKF') else f'from {s}', opacity=0.12)
    line(fig, t, np.maximum(r.knowledge_error_deg, 1e-4), 'knowledge error', c[6])
    ke = r.knowledge_error_deg
    out.append(Chart('chart.knowledge_error', 'Attitude knowledge error', fig,
                     subtitle='What the flight software believes against the truth, shaded by its source',
                     stats=[('3σ', f'{np.percentile(np.abs(ke), 99.73):.3g}°')] if len(ke) else []))

    fig = figure(theme, 'deg/s')
    err = np.degrees(r.omega_est_hist - r.omega_hist)
    for i, (name, col) in enumerate(zip('xyz', c[:3])):
        line(fig, t, err[:, i], f'ω{name} error', col, width=0.9, opacity=0.75)
    bias = next((v for key, v in r.sensor_hist.items() if key.endswith('.gyro_bias')), None)
    if bias is not None and any(s != 'truth' for s in r.omega_source_hist):
        for i, col in enumerate(c[:3]):
            line(fig, t, np.degrees(bias[:, i]), 'true gyro bias', col, width=2, dash='dash', showlegend=i == 0)
    if np.any(r.bias_est_hist):
        for i, col in enumerate(c[:3]):
            line(fig, t, np.degrees(r.bias_est_hist[:, i]), 'estimated bias', col, width=1.2, dash='dot',
                 showlegend=i == 0)
    out.append(Chart('chart.rate_error', 'Rate error and gyro bias', fig,
                     subtitle='Rate the flight software used minus the true rate'))

    check = consistency(r)
    if check:
        fig = figure(theme, 'NEES', log=True)
        lo, hi = chi2_band(3)
        tc = minutes(check.t)
        band(fig, tc, np.full(len(tc), lo), np.full(len(tc), hi), '95% band if consistent', c[5])
        e = ar.nees
        if e is not None:
            band(fig, minutes(e.t), e.lo, e.hi, f'95% band, mean of {e.n_runs} runs', c[3], opacity=0.25)
            line(fig, minutes(e.t), e.anees, f'campaign mean NEES ({e.in_band * 100:.0f}% in band)', c[3])
        line(fig, tc, np.maximum(check.nees_attitude, 1e-3), 'NEES', c[6], width=0.8)
        threshold(fig, 3.0, 'expected mean 3', k['muted'], dash='dash')
        out.append(Chart('chart.nees', 'Is the filter honest?', fig,
                         subtitle=f'Attitude NEES: mean {check.mean_attitude:.2f} for 3 dof — '
                                  f'{check.verdict().split(":")[0]}',
                         stats=[('mean NEES', f'{check.mean_attitude:.2f}')]))

    names = [key[:-len('.valid')] for key in r.sensor_hist if key.endswith('.valid')]
    fig = figure(theme, '', height=max(160, 46 + 30 * len(names)))
    spans(fig, t, r.eclipse_hist, k['faint'], 'eclipse', opacity=0.25)
    for i, name in enumerate(names):
        valid = np.asarray(r.sensor_hist[f'{name}.valid']).astype(bool).ravel()
        y = np.where(valid, i, np.nan)
        fig.add_trace(go.Scatter(x=t, y=y, mode='lines', line=dict(color=c[0], width=14), name=name,
                                 showlegend=False, hovertemplate=f'{name}: valid<extra></extra>'))
    fig.update_yaxes(tickvals=list(range(len(names))), ticktext=names, range=[-0.7, len(names) - 0.3],
                     showgrid=False)
    out.append(Chart('chart.sensor_availability', 'Sensor availability', fig,
                     subtitle='Bars where each sensor gave a valid reading', height=max(160, 46 + 30 * len(names))))
    return out


def rtn_frames(r: np.ndarray, v: np.ndarray) -> np.ndarray:
    """(n, 3, 3) rows R̂, T̂, N̂ per sample: radial, along-track (in the orbit plane), orbit normal."""
    R = r / np.linalg.norm(r, axis=1, keepdims=True)
    N = np.cross(r, v)
    N /= np.linalg.norm(N, axis=1, keepdims=True)
    return np.stack([R, np.cross(N, R), N], axis=1)


def rtn_errors(result):
    """Position and velocity errors in RTN, and a per-axis 3σ envelope (the ECI σ's root sum of squares)."""
    M = rtn_frames(result.r_eci, result.v_eci)
    dr = np.einsum('nij,nj->ni', M, result.r_nav_hist - result.r_eci)
    dv = np.einsum('nij,nj->ni', M, result.v_nav_hist - result.v_eci)
    s = result.nav_sigma_hist
    return dr, dv, 3.0 * np.linalg.norm(s[:, :3], axis=1), 3.0 * np.linalg.norm(s[:, 3:], axis=1)


SOURCES = {Src.NAV_PRIOR: ('uploaded prior', 1), Src.NAV_GNSS: ('GNSS fixes', 5), Src.NAV_PROPAGATED: ('propagating', 3)}


def navigation(ar, theme: str) -> list[Chart]:
    r = ar.nominal
    cfg = r.config
    title = 'Onboard orbit'
    if cfg is None or getattr(cfg, 'navigation', None) is None or not len(r.r_nav_hist):
        return [empty('chart.nav_position', title, 'No navigation in this run.')]
    if cfg.navigation.kind == 'truth':
        return [empty('chart.nav_position', title, 'Navigation is set to truth (Navigation panel): the flight '
                      'software is handed the true orbit, so there is no error to show.')]
    t, c, k = minutes(r.t), series(theme), tokens(theme)
    dr, dv, sr3, sv3 = rtn_errors(r)
    late = r.t > min(300.0, r.t[-1] / 2)
    out = []
    for key, name, unit, scale, err, s3 in (('chart.nav_position', 'Position error (RTN)', 'm', 1.0, dr, sr3),
                                            ('chart.nav_velocity', 'Velocity error (RTN)', 'mm/s', 1e3, dv, sv3)):
        fig = figure(theme, unit)
        band(fig, t, -scale * s3, scale * s3, '±3σ the filter reports', c[0], opacity=0.16)
        for i, (axis, col) in enumerate(zip(('radial', 'along-track', 'cross-track'), c[:3])):
            line(fig, t, scale * err[:, i], axis, col, width=1.1)
        if late.any():
            top = max(1.5 * scale * float(np.abs(err[late]).max()), 1.2 * scale * float(s3[late].min()))
            fig.update_yaxes(range=[-top, top])
        stats = [('3σ error', f'{np.percentile(np.linalg.norm(err[late], axis=1), 99.73) * scale:.3g} {unit}')] \
            if late.any() else []
        out.append(Chart(key, name, fig, subtitle='Onboard minus truth, inside the filter\'s own ±3σ', stats=stats))

    fig = figure(theme, 'satellites')
    src = r.nav_source_hist
    for s, (label, slot) in SOURCES.items():
        spans(fig, t, src == s, c[slot], label, opacity=0.16)
    rx = next((s for s in cfg.sensors if s.kind == 'gnss' and s.enabled), None)
    sats = r.sensor_hist.get(f'{rx.name}.sats') if rx is not None else None
    if sats is not None:
        step(fig, t, np.nan_to_num(np.asarray(sats)[:, 0]), 'satellites', k['neutral'])
        threshold(fig, 4, '4: fewest for a fix', c[7])
    fig.update_yaxes(range=[0, 13])
    out.append(Chart('chart.nav_satellites', 'GNSS satellites and source', fig,
                     subtitle='Satellites in each fix; shading: fixes, propagating or the uploaded prior'))

    fig = figure(theme, 'µs', log=True)
    hold = r.clock_state_hist == TimeService.HOLDOVER
    spans(fig, t, hold, c[3], 'holdover (no pulse)', opacity=0.16)
    line(fig, t, np.maximum(np.abs(r.clock_error_hist) * 1e6, 1e-4), '|clock error|', c[0])
    threshold(fig, 1.0, '1 µs: CDH-004 locked', c[5])
    threshold(fig, 1e3, '1 ms: CDH-004 holdover', c[7])
    fig.update_yaxes(range=[-4, 4])
    out.append(Chart('chart.clock_error', 'GNSS-disciplined clock', fig,
                     subtitle='On-board time minus true time'))
    return out


def actuators(ar, theme: str) -> list[Chart]:
    r = ar.nominal
    t, c = minutes(r.t), series(theme)
    out = []
    for tr in r.actuators():
        fig = figure(theme, tr.unit)
        for i, (name, col) in enumerate(zip('xyz', c[:3])):
            line(fig, t, tr.requested[:, i], f'{name} commanded', col, width=1, dash='dash', opacity=0.8)
            line(fig, t, tr.delivered[:, i], f'{name} delivered', col, width=1.4)
        slug = tr.name.lower().replace(' ', '_').replace('-', '_')
        out.append(Chart(f'chart.actuator_{slug}', f'{tr.name}: commanded vs delivered', fig,
                         learn='chart.actuator_rods' if 'dipole' in tr.name.lower() or 'rod' in tr.name.lower()
                         else 'chart.actuator_wheels',
                         subtitle='Dashed: what the flight software asked for; solid: what the hardware gave'))
    h = r.h_wheels_hist
    if h.shape[1]:
        fig = figure(theme, 'N·m·s')
        for i in range(h.shape[1]):
            line(fig, t, h[:, i], f'wheel {i + 1}', c[i % len(c)], width=1.4)
        out.append(Chart('chart.wheel_momentum', 'Wheel momentum', fig,
                         subtitle='Each wheel saturates at its ±h max; magnetorquers dump it'))
    return out


def disturbances(ar, theme: str) -> list[Chart]:
    r = ar.nominal
    if not r.disturbance_hist:
        return [empty('chart.disturbance_torque', 'Disturbance torques',
                      'No disturbance torques in this run (Bus panel → disturbances).')]
    t, c = minutes(r.t), series(theme)
    labels = {d.key: d.label for d in DISTURBANCES}
    f1, f2 = figure(theme, 'N·m', log=True), figure(theme, 'N·m·s')
    dt = np.diff(r.t, prepend=r.t[0])[:, None]
    peaks = []
    for (key, tau), col in zip(r.disturbance_hist.items(), c):
        name = labels.get(key, key)
        mag = np.linalg.norm(tau, axis=1)
        peaks.append((name, float(np.max(mag))))
        line(f1, t, np.maximum(mag, 1e-12), name, col, width=1.2)
        ti = np.array([quat_rotate(q, x) for q, x in zip(r.q_hist, tau)])
        H = np.cumsum(0.5 * (ti + np.vstack([ti[:1], ti[:-1]])) * dt, axis=0)
        line(f2, t, np.linalg.norm(H, axis=1), name, col, width=1.4)
    top = max(peaks, key=lambda p: p[1])
    return [Chart('chart.disturbance_torque', 'Disturbance torque', f1,
                  subtitle='Size of each environmental torque', stats=[('largest', top[0])]),
            Chart('chart.disturbance_momentum', 'Momentum each would store', f2,
                  subtitle='|∫τ dt| in inertial axes: what the actuators must remove')]


def _polar_scale(K: np.ndarray) -> np.ndarray:
    _, s, Vt = np.linalg.svd(K)
    return np.diag(Vt.T @ np.diag(s) @ Vt) - 1.0


def calibration(ar, theme: str):
    """The calibration cards, and the fits (mag, gyro, hardware seed) for the Upload button."""
    from ...ground import downlink
    from ...ground.gyro import calibrate_gyro
    from ...ground.magnetometer import calibrate_magnetometer
    r = ar.nominal
    if not r.config.fidelity.full_sensor_errors:
        # Quick flies white noise only: no bias, hard iron or scale factor exists, so a fit would only chase noise.
        note = (f'{r.config.fidelity.name} fidelity models white sensor noise only, so this run had no fixed '
                'errors (bias, hard iron, scale factor) to calibrate.  Fly it at Standard.')
        return [empty('chart.cal_magnetometer', 'Ground calibration', note)], None, [note]
    d = downlink(r)
    n = len(r.t)
    fit = np.arange(n) < 0.6 * n
    mag = gyro = None
    notes = []
    if d.mag_B is not None:
        try:
            mag = calibrate_magnetometer(d, mask=fit)
        except (ValueError, np.linalg.LinAlgError) as e:
            notes.append(f'Magnetometer: {e}')
    else:
        notes.append('Magnetometer: no telemetry (no enabled magnetometer)')
    if d.gyro is not None and d.star_q is not None:
        try:
            gyro = calibrate_gyro(d, mask=fit)
        except (ValueError, np.linalg.LinAlgError) as e:
            notes.append(f'Gyro: {e}')
    else:
        notes.append('Gyro: needs gyro and star-tracker telemetry')
    if mag is None and gyro is None:
        return [empty('chart.cal_magnetometer', 'Ground calibration',
                      'Nothing to calibrate in this run. ' + ' '.join(notes) +
                      ' Try the scenario “Calibration pass: maneuver for ground calibration”.')], None, notes
    t, c, k = minutes(r.t), series(theme), tokens(theme)
    held = t[~fit][0] if (~fit).any() else t[-1]
    sigma3 = lambda v: float(np.nanpercentile(v[~fit], 99.73))
    out = []
    if mag is not None:
        fig = figure(theme, 'nT', log=True)
        raw = np.linalg.norm(d.mag_B - r.B_body_hist, axis=1) * 1e9
        cal = np.linalg.norm(mag.apply(d.mag_B) - r.B_body_hist, axis=1) * 1e9
        line(fig, t, raw, 'as measured', c[7], width=1)
        line(fig, t, cal, 'calibrated', c[5], width=1)
        fig.add_vline(x=held, line=dict(color=k['muted'], dash='dash', width=1))
        name = next(kk for kk, v in r.sensor_kinds.items() if v == 'magnetometer')
        true_b = r.sensor_errors[name]['mag_hard_iron'] * 1e9
        out.append(Chart('chart.cal_magnetometer', 'Magnetometer error vs true field', fig,
                         subtitle=f'Fit left of the dashed line, graded right of it.  Hard iron fit '
                                  f'{np.round(mag.b * 1e9).astype(int)} nT, true {np.round(true_b).astype(int)} nT',
                         stats=[('3σ', f'{sigma3(raw):.0f} → {sigma3(cal):.0f} nT'), ('ADCS-011', '≤ 300 nT')]))
    if gyro is not None:
        fig = figure(theme, 'deg/s', log=True)
        raw = np.degrees(np.linalg.norm(d.gyro - r.omega_hist, axis=1))
        cal = np.degrees(np.linalg.norm(gyro.apply(d.gyro) - r.omega_hist, axis=1))
        line(fig, t, raw, 'as measured', c[7], width=0.8)
        line(fig, t, cal, 'calibrated', c[5], width=0.8)
        fig.add_vline(x=held, line=dict(color=k['muted'], dash='dash', width=1))
        name = next(kk for kk, v in r.sensor_kinds.items() if v == 'imu')
        K_true = r.sensor_errors[name]['gyro_K']
        out.append(Chart('chart.cal_gyro', 'Gyro rate error vs true rate', fig,
                         subtitle=f'{gyro.n_pairs} star-tracker rate pairs; scale factors fit '
                                  f'{np.round(gyro.decompose()[1] * 100, 2)} %, true '
                                  f'{np.round(_polar_scale(K_true) * 100, 2)} %',
                         stats=[('worst K', f'{np.abs(K_true - np.eye(3)).max() * 100:.2f}% → '
                                            f'{np.abs(gyro.K - K_true).max() * 100:.3f}%'), ('ADCS-012', '≤ 0.1%')]))
    return out, (mag, gyro, r.hardware_seed), notes
