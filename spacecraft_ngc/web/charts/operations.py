"""
Operations charts: the mode manager and the ground's view.

    modes       mode timeline, pointing error in each mode, battery with contacts, isolated units
    log         flight-software events and the ground's actions in one time-ordered list
    telemetry   one housekeeping field as received, the link margin, the recorder
    trends      the limit table rows, one trend with its limits and a fit, per-orbit statistics
    data_budget the two-day recorder, the wait to the ground, margin against elevation, contacts
"""

from __future__ import annotations

import numpy as np
import plotly.graph_objects as go

from ...analysis.data_budget import LATENCY_REQ_S, MARGIN_REQ_DB
from ...fsw.events import describe
from ...fsw.messages import AdcsMode, FswEvent, SystemMode, Unit
from ...fsw.modes import ModeConfig
from ...ops import trending as tr
from ...ops.phases import orbit_period
from .. import theme as T
from .common import Chart, band, empty, figure, line, minutes, series, spans, step, threshold, tokens

SYSTEM_STATUS = {SystemMode.SAFE: 'critical', SystemMode.COMMISSIONING: 'warning', SystemMode.NOMINAL: 'good'}


def hms(t: float) -> str:
    t = int(round(t))
    return f'{t // 3600}:{t % 3600 // 60:02d}:{t % 60:02d}'


def _phase_lines(fig, r, theme):
    t, ph = minutes(r.t), r.phase_hist
    overran = {n for n, _, _, done in r.phases if not done}
    col = series(theme)[6]
    for i in (np.r_[0, np.flatnonzero(np.diff(ph)) + 1] if len(ph) else []):
        if ph[i] > 0:
            fig.add_vline(x=t[i], line=dict(color=col, width=1, dash='dot'),
                          annotation=dict(text=f'P{ph[i]}' + (' ✗' if ph[i] in overran else ''),
                                          font=dict(size=10, color=col)), annotation_position='top right')


def modes(ar, theme: str) -> list[Chart]:
    r = ar.nominal
    if not r.modes_enabled:
        return [empty('chart.modes', 'Modes', 'Direct run: one control law, no mode manager.  Turn on '
                      '“Fly mission phases” in the Mission panel to see modes, the ground team and FDIR.')]
    m = r.modes or ModeConfig()
    t, c, k = minutes(r.t), series(theme), tokens(theme)
    out = []

    fig = figure(theme, '', height=240)
    sm = r.system_mode_hist
    for s, status in SYSTEM_STATUS.items():
        spans(fig, t, sm == s, T.STATUS[status], s.name, opacity=0.13)
    used = sorted(set(int(x) for x in r.adcs_mode_hist))
    step(fig, t, r.adcs_mode_hist.astype(float), 'ADCS mode', c[0], width=2)
    on = r.payload_on_hist
    if on.any():
        fig.add_trace(go.Scatter(x=t[on], y=r.adcs_mode_hist[on], mode='markers', name='payload on',
                                 marker=dict(symbol='line-ns-open', size=10, color=c[1])))
    fig.update_yaxes(tickvals=used, ticktext=[AdcsMode(x).name for x in used])
    _phase_lines(fig, r, theme)
    out.append(Chart('chart.modes', 'Mode timeline', fig, height=240,
                     subtitle='ADCS mode as a trace; bands: system mode (SAFE, COMMISSIONING, NOMINAL)'))

    fig = figure(theme, 'deg', log=True)
    err = np.where(r.angle_error_hist > 0, r.angle_error_hist, np.nan)
    line(fig, t, err, 'pointing error', c[7], width=1.1)
    threshold(fig, 0.1, '0.1° ADCS-002', c[3])
    threshold(fig, 30.0, '30° ADCS-008', c[1])
    _phase_lines(fig, r, theme)
    out.append(Chart('chart.mode_pointing', 'Pointing error in each mode', fig,
                     subtitle='Against the mode\'s reference; in sun-safe, the array to the Sun'))

    fig = figure(theme, 'state of charge')
    contact = np.array([bool(x) for x in r.contact_hist])
    spans(fig, t, contact, c[5], 'ground contact', opacity=0.13)
    b = ar.bands.get('soc')
    if b is not None and len(b.t) == len(t):
        band(fig, minutes(b.t), b.lo, b.hi, 'campaign 5–95%', c[3])
    line(fig, t, r.soc_hist, 'battery', c[3], width=1.6)
    for level, label, col in ((m.soc_safe, 'safe', T.STATUS['critical']),
                              (m.soc_charge, 'sun-point', T.STATUS['serious']),
                              (m.soc_resume, 'resume', T.STATUS['good'])):
        threshold(fig, level, f'{label} {level:.0%}', col)
    fig.update_yaxes(range=[0, 1.02], tickformat='.0%')
    out.append(Chart('chart.battery', 'Battery', fig, subtitle='State of charge with the mode manager\'s thresholds',
                     stats=[('lowest', f'{np.min(r.soc_hist):.0%}')] if len(r.soc_hist) else []))

    failed = r.unit_failed_hist
    rows = [u for u in range(failed.shape[1]) if failed[:, u].any()]
    if rows:
        fig = figure(theme, '', height=max(140, 60 + 30 * len(rows)))
        for i, u in enumerate(rows):
            y = np.where(failed[:, u], i, np.nan)
            fig.add_trace(go.Scatter(x=t, y=y, mode='lines', line=dict(color=T.STATUS['critical'], width=14),
                                     name=Unit(u).name, showlegend=False,
                                     hovertemplate=f'{Unit(u).name}: isolated<extra></extra>'))
        fig.update_yaxes(tickvals=list(range(len(rows))), ticktext=[Unit(u).name for u in rows],
                         range=[-0.7, len(rows) - 0.3], showgrid=False)
        out.append(Chart('chart.isolated_units', 'Units isolated by FDIR', fig, height=max(140, 60 + 30 * len(rows)),
                         subtitle='Bars while fault protection has taken a unit out of use'))
    return out


_NAV_EVENTS = (FswEvent.NAV_SOURCE, FswEvent.NAV_FIX_REJECTED, FswEvent.NAV_RESET)   # hidden unless asked for


def event_log(r) -> list[dict]:
    """Flight-software events and the ground's actions, in time order (for the log list)."""
    rows = []
    for t_, kind, a, d in r.events:
        if kind != FswEvent.NONE:
            text, fault = describe(kind, a, d)
            rows.append(dict(t=float(t_), text=text,
                             kind='fault' if fault else 'nav' if kind in _NAV_EVENTS else 'fsw'))
    rows += [dict(t=float(t_), text=text, kind='ground') for t_, text in r.ops_log]
    return sorted(rows, key=lambda x: x['t'])


def telemetry_fields(r) -> list[str]:
    a = r.archive
    return [f'{d.name}.{f.name}' for d in a.defs.values() if d.name != 'EVENTS' for f in d.fields] if a else []


def telemetry_totals(r) -> dict | None:
    a = r.archive
    tot = a.totals() if a is not None else None
    if a is None or not (tot['rt'] or tot['playback']):
        return None
    s = r.cdh_stats
    return dict(tot, drift_ppm=a.correlation.drift_ppm, residual_ms=a.correlation.residual_s * 1000,
                backlog_packets=s['backlog_packets'], backlog_kib=s['backlog_bytes'] / 1024,
                overwritten=s['overwritten'], capacity_kib=s['capacity_bytes'] / 1024)


def telemetry(ar, theme: str, param: str = 'EPS.soc') -> list[Chart]:
    r = ar.nominal
    tot = telemetry_totals(r)
    if tot is None:
        return [empty('chart.telemetry_param', 'Telemetry', 'No packets reached the ground: no station was in view.  '
                      'Fly mission phases with ground stations (Mission panel).')]
    a = r.archive
    c, k = series(theme), tokens(theme)
    contact = np.array([bool(x) for x in r.contact_hist])
    tm = minutes(r.t)
    out = []
    packet, field = param.split('.', 1)
    f = a.packet(packet).field(field)
    t, v, rt = a.series(packet, field)
    v = v.reshape(len(t), -1)
    fig = figure(theme, f.unit or '')
    spans(fig, tm, contact, c[5], 'station in view', opacity=0.1)
    for i in range(v.shape[1]):
        col = c[i % len(c)] if v.shape[1] > 1 else c[0]
        suffix = f'[{i}] ' if v.shape[1] > 1 else ''
        fig.add_trace(go.Scattergl(x=minutes(t[rt]), y=v[rt, i], mode='markers', name=f'{suffix}real time',
                                   marker=dict(size=4, color=col)))
        fig.add_trace(go.Scattergl(x=minutes(t[~rt]), y=v[~rt, i], mode='markers', name=f'{suffix}playback',
                                   marker=dict(size=6, color=col if v.shape[1] > 1 else c[1], symbol='x-thin',
                                               line=dict(width=1.2, color=col if v.shape[1] > 1 else c[1]))))
    out.append(Chart('chart.telemetry_param', f'{packet}.{field}', fig, learn='chart.telemetry_param',
                     subtitle=(f.desc or 'As the ground archive holds it') + ' — dots: real time, crosses: playback',
                     stats=[('packets', f"{tot['rt']:,} + {tot['playback']:,}"),
                            ('missing', str(tot['rt_missing'] + tot['playback_missing'])),
                            ('failed CRC', str(tot['rejected']))]))

    fig = figure(theme, 'dB')
    spans(fig, tm, contact, c[5], 'station in view', opacity=0.1)
    line(fig, tm, r.link_margin_db_hist, 'link margin', c[0], width=1.2, connectgaps=False)
    threshold(fig, MARGIN_REQ_DB, '3 dB CDH-002', c[3], dash='dash')
    threshold(fig, 0.0, '0 dB: 1 packet in 200 lost', k['muted'])
    out.append(Chart('chart.link_margin', 'Link margin', fig, subtitle='Radio margin while a station is in view'))

    fig = figure(theme, 'KiB')
    spans(fig, tm, contact, c[5], 'station in view', opacity=0.1)
    line(fig, tm, r.recorder_hist / 1024.0, 'recorder', c[0], width=1.4)
    fig.update_yaxes(rangemode='tozero')
    out.append(Chart('chart.recorder', 'On-board recorder', fig,
                     subtitle=f"In use, of {tot['capacity_kib']:.0f} KiB; it empties during playback",
                     stats=[('clock drift fit', f"{tot['drift_ppm']:.2f} ppm"),
                            ('still on board', f"{tot['backlog_kib']:.0f} KiB")]))
    return out


def trend_rows(r) -> tuple[list, list[dict]]:
    """The Trend objects and their limit-table rows (status words, never colour alone)."""
    trends = tr.trends(r) if r is not None else []
    rows = []
    for x in trends:
        n = x.counts()
        ever = x.worst_status
        rows.append(dict(
            name=x.name, unit=x.unit or '', now=_fmt(x.latest), worst=_fmt(x.worst),
            yellow=_limits(x.limit.yellow), red=_limits(x.limit.red),
            status=x.status if x.limit.checked else 'trend',
            ever=(f'{n[tr.RED]} red' if ever == tr.RED else f'{n[tr.YELLOW]} yellow' if ever == tr.YELLOW else 'OK')
            if x.limit.checked else '',
            first=hms(x.first_out) if np.isfinite(x.first_out) else ''))
    return trends, rows


def _fmt(v: float) -> str:
    if not np.isfinite(v):
        return '—'
    return f'{v:.3g}' if abs(v) < 1e4 else f'{v:,.0f}'


def _limits(pair) -> str:
    lo, hi = pair
    if np.isfinite(lo) and np.isfinite(hi):
        return f'{_fmt(lo)} … {_fmt(hi)}'
    if np.isfinite(hi):
        return f'≤ {_fmt(hi)}'
    if np.isfinite(lo):
        return f'≥ {_fmt(lo)}'
    return '—'


def describe_fit(f, x) -> str:
    unit = f' {x.unit}' if x.unit else ''
    if f.kind == 'step':
        return f'step of {f.b:+.3g}{unit} at {hms(f.t0)}; RMS {f.rms:.2g}'
    text = f'{f.b * 3600:+.3g}{unit}/h' + (f' from {hms(f.t0)}' if f.kind == 'ramp' else '') + f'; RMS {f.rms:.2g}'
    level = f.heading_for(x.limit)
    if np.isfinite(level):
        left = f.time_to(level, float(x.t[-1]))
        text += ('; red limit reached' if left == 0 else f'; red limit in {left / 3600:.1f} h' if np.isfinite(left) else '')
    return text


def trend(r, x, theme: str, fit_kind: str = 'none') -> tuple[list[Chart], str]:
    """One trend: its samples, limits and fit, and its per-orbit statistics; plus the fit's note."""
    c, k = series(theme), tokens(theme)
    if x is None or not len(x.t):
        return [empty('chart.trend', 'Trend', 'No housekeeping on the ground yet.  Fly mission phases with ground '
                      'stations (Mission panel).')], ''
    tm = minutes(x.t)
    fig = figure(theme, x.unit or '', xtitle='Time (min, from the time correlation)')
    fig.add_trace(go.Scattergl(x=tm, y=x.v, mode='markers', name='received', marker=dict(size=4, color=c[0])))
    for side, status, dash in (('yellow', 'warning', 'dash'), ('red', 'critical', 'solid')):
        for level in (lv for lv in getattr(x.limit, side) if np.isfinite(lv)):
            threshold(fig, level, f'{side} limit', T.STATUS[status], dash=dash)
    note = ''
    if fit_kind != 'none' and len(x.t) >= 8:
        try:
            f = tr.fit(x.t, x.v, fit_kind)
        except ValueError:
            f = None
        if f is not None:
            tt = np.linspace(x.t[0], x.t[-1], 400)
            line(fig, minutes(tt), f(tt), f'{fit_kind} fit', c[6], width=2)
            note = describe_fit(f, x)
    out = [Chart('chart.trend', x.name, fig, subtitle=x.why, timeseries=True)]
    period = orbit_period(r.config) if r.config is not None else None
    if period:
        starts, lo, mean, hi = tr.orbit_stats(x.t, x.v, period)
        mid = minutes(starts + 0.5 * period)
        fig = figure(theme, x.unit or '', height=200)
        fig.add_trace(go.Scatter(x=mid, y=mean, mode='markers', name='mean', marker=dict(size=8, color=c[0]),
                                 error_y=dict(type='data', symmetric=False, array=hi - mean, arrayminus=mean - lo,
                                              color=k['muted'], thickness=2, width=6)))
        out.append(Chart('chart.orbit_stats', f'Per orbit ({period / 60:.1f} min)', fig, height=200,
                         subtitle='Mean, with each orbit\'s minimum and maximum as the bar'))
    return out, note


def ground_events(r) -> list[dict]:
    a = r.archive if r is not None else None
    if a is None or not a.events:
        return []
    events = sorted(a.events.values(), key=lambda e: e.obt)
    times = a.to_time(np.array([e.obt for e in events]))
    out = []
    for t, e in zip(times, events):
        text, fault = describe(e.kind, e.arg, e.detail)
        out.append(dict(t=float(t), text=text, counter=e.counter, kind='fault' if fault else 'fsw'))
    return out


def data_budget(b, theme: str) -> list[Chart]:
    c, k = series(theme), tokens(theme)
    th = b.t / 3600.0
    out = []
    fig = figure(theme, 'KiB', xtitle='hours')
    line(fig, th, b.fill / 1024.0, 'recorder', c[0], width=1.4)
    threshold(fig, b.capacity_bytes / 2048.0, 'half the recorder CDH-001', c[3], dash='dash')
    threshold(fig, b.gap_bytes / 1024.0, "longest gap's data", k['muted'])
    out.append(Chart('chart.db_recorder', f'Recorder over two days ({b.capacity_bytes / 1024:.0f} KiB)', fig,
                     timeseries=False, subtitle=b.summary()))
    first = b.t <= b.t[-1] / 2.0
    fig = figure(theme, 'hours', xtitle='recorded at (hours)')
    line(fig, th[first], b.latency_s[first] / 3600.0, 'wait', c[0], width=1.2)
    threshold(fig, LATENCY_REQ_S / 3600, 'MIS-006', c[3], dash='dash')
    fig.update_yaxes(rangemode='tozero')
    out.append(Chart('chart.db_wait', 'Wait from recording to the ground', fig, timeseries=False))
    fig = figure(theme, 'dB', xtitle='elevation (°)')
    fig.add_trace(go.Scattergl(x=b.elevation, y=b.margin_db, mode='markers', name='margin',
                               marker=dict(size=3, color=c[0])))
    threshold(fig, MARGIN_REQ_DB, '3 dB CDH-002', c[3], dash='dash')
    fig.add_vline(x=b.playback_min_elevation_deg, line=dict(color=k['muted'], dash='dot'))
    out.append(Chart('chart.db_margin', 'Link margin against elevation', fig, timeseries=False))
    fig = figure(theme, '°', xtitle='hours')
    for i, name in enumerate(sorted({x.station for x in b.contacts})):
        cs = [x for x in b.contacts if x.station == name]
        fig.add_trace(go.Bar(x=[x.aos / 3600.0 for x in cs], y=[x.max_elevation_deg for x in cs], name=name,
                             marker_color=c[i % len(c)], width=0.25))
    fig.add_hline(y=b.playback_min_elevation_deg, line=dict(color=k['muted'], dash='dot'))
    out.append(Chart('chart.db_contacts', 'Contacts: highest elevation', fig, timeseries=False))
    return out
