"""
Analysis charts: the design tools' results.

    frequency   Bode magnitude and phase, Nichols, Nyquist, sensitivity, validation (ADCS-014)
    pointing    focal plane, APE components, geolocation budget, RPE against window (MIS-001..003)
    design      actuator sizing margins, the PID gain trade
    lifetime    allowances used in three years, orbit decay through the solar cycle (MIS-005)
"""

from __future__ import annotations

import numpy as np
import plotly.graph_objects as go

from ...analysis.linear import GM_REQUIRED_DB, PM_REQUIRED_DEG
from ...analysis.pointing_budget import APE_REQ_DEG, GEOLOCATION_REQ_M, RPE_REQ_DEG, RPE_WINDOW_S, three_sigma
from ...analysis.sizing import PHASE_MARGIN
from .. import theme as T
from .common import Chart, figure, series, threshold, tokens


def _phase_deg(L, w, wc):
    ph = np.degrees(np.unwrap(np.angle(L)))
    at_c = np.interp(wc, w, ph) if np.isfinite(wc) else ph[0]
    return ph - 360.0 * np.ceil(at_c / 360.0)


def frequency(rep, theme: str) -> list[Chart]:
    c, k = series(theme), tokens(theme)
    w = rep.w
    mag = figure(theme, 'dB', xtitle='rad/s')
    pha = figure(theme, 'deg', xtitle='rad/s')
    nic = figure(theme, 'gain (dB)', xtitle='phase (deg)')
    nyq = figure(theme, 'Im', xtitle='Re')
    sen = figure(theme, 'dB', xtitle='rad/s')
    for a, col in zip(rep.axes, c[:3]):
        db = 20 * np.log10(np.abs(a.L))
        ph = _phase_deg(a.L, w, a.w_crossover)
        label = f'{a.axis}: PM {a.pm_deg:.0f}°, GM +{a.gm_upper_db:.1f}/{a.gm_lower_db:.1f} dB'
        mag.add_trace(go.Scatter(x=w, y=db, name=label, line=dict(color=col, width=1.6)))
        pha.add_trace(go.Scatter(x=w, y=ph, name=a.axis, line=dict(color=col, width=1.6), showlegend=False))
        if np.isfinite(a.w_crossover):
            pha.add_trace(go.Scatter(x=[a.w_crossover] * 2, y=[-180, -180 + a.pm_deg], mode='lines',
                                     line=dict(color=col, width=5), opacity=0.6, name=f'{a.axis} PM',
                                     showlegend=False))
            mag.add_trace(go.Scatter(x=[a.w_crossover], y=[0], mode='markers', marker=dict(color=col, size=8),
                                     showlegend=False, name=f'{a.axis} crossover'))
        nic.add_trace(go.Scatter(x=ph, y=db, name=a.axis, line=dict(color=col, width=1.6)))
        nyq.add_trace(go.Scatter(x=a.L.real, y=a.L.imag, name=a.axis, line=dict(color=col, width=1.6)))
        sen.add_trace(go.Scatter(x=w, y=20 * np.log10(np.abs(a.S)), name=f'{a.axis} |S|: Ms {a.ms_db:.2f} dB',
                                 line=dict(color=col, width=1.6)))
        sen.add_trace(go.Scatter(x=w, y=20 * np.log10(np.abs(a.T)), name=f'{a.axis} |T|',
                                 line=dict(color=col, width=1.2, dash='dash')))
    for f in (mag, pha, sen):
        f.update_xaxes(type='log')
        f.add_vline(x=np.pi / rep.dt, line=dict(color=k['faint'], dash='dash', width=1),
                    annotation=dict(text='Nyquist', font=dict(size=10, color=k['muted'])))
    threshold(mag, 0, '0 dB', k['muted'])
    mag.update_yaxes(range=[-60, 80])
    threshold(pha, -180, '−180°', k['muted'])
    pha.update_yaxes(range=[-300, -60])
    nic.add_shape(type='rect', x0=-180 - PM_REQUIRED_DEG, x1=-180 + PM_REQUIRED_DEG, y0=-GM_REQUIRED_DB,
                  y1=GM_REQUIRED_DB, fillcolor=T.STATUS['warning'], opacity=0.15, line=dict(color=T.STATUS['warning']))
    nic.update_xaxes(range=[-300, -60])
    nic.update_yaxes(range=[-40, 40])
    th = np.linspace(0, 2 * np.pi, 200)
    nyq.add_trace(go.Scatter(x=-1 + 0.5 * np.cos(th), y=0.5 * np.sin(th), mode='lines', name='|S| = 2',
                             line=dict(color=T.STATUS['warning'], dash='dot')))
    nyq.add_trace(go.Scatter(x=[-1], y=[0], mode='markers', marker=dict(symbol='cross-thin', size=12,
                             line=dict(width=2, color=T.STATUS['warning'])), name='−1'))
    nyq.update_xaxes(range=[-3, 1])
    nyq.update_yaxes(range=[-2, 2], scaleanchor='x', scaleratio=1)
    threshold(sen, 20 * np.log10(2), '|S| = 2 (6 dB)', T.STATUS['warning'])
    sen.update_yaxes(range=[-60, 10])
    for f in (mag, pha, nic, nyq, sen):
        f.update_layout(hovermode='closest')
    worst_pm = min(a.pm_deg for a in rep.axes)
    out = [Chart('chart.bode_mag', 'Bode magnitude |L|', mag, timeseries=False, subtitle=rep.summary(),
                 stats=[('worst PM', f'{worst_pm:.0f}°'), ('ADCS-014', f'≥ {PM_REQUIRED_DEG:g}°, ≥ {GM_REQUIRED_DB:g} dB')]),
           Chart('chart.bode_phase', 'Bode phase', pha, timeseries=False, subtitle='Bars: the phase margin at crossover'),
           Chart('chart.nichols', 'Nichols', nic, timeseries=False,
                 subtitle=f'The box is ±{GM_REQUIRED_DB:g} dB, ±{PM_REQUIRED_DEG:g}° around −180°: stay out of it'),
           Chart('chart.nyquist', 'Nyquist near −1', nyq, timeseries=False,
                 subtitle='Inside the circle, |S| > 2: disturbances amplified more than twofold'),
           Chart('chart.sensitivity', 'Sensitivity |S| and |T|', sen, timeseries=False,
                 subtitle='Solid |S| (disturbance rejection), dashed |T| (noise and tracking)')]
    if rep.t is not None:
        val = figure(theme, 'deg', xtitle='s')
        for i, col in enumerate(c[:3]):
            val.add_trace(go.Scatter(x=rep.t, y=np.degrees(rep.simulated[:, i]), name=f'{"xyz"[i]} simulated',
                                     line=dict(color=col, width=1.6)))
            val.add_trace(go.Scatter(x=rep.t, y=np.degrees(rep.predicted[:, i]), name=f'{"xyz"[i]} linear',
                                     line=dict(color=col, width=1.2, dash='dash')))
        out.append(Chart('chart.validation', 'Linear model against the simulation', val, timeseries=False,
                         subtitle='A step: solid is the full simulation, dashed the linear prediction'))
    return out


def pointing(b, theme: str) -> list[Chart]:
    c, k = series(theme), tokens(theme)
    ape = np.degrees(b.ape)
    th = np.linspace(0, 2 * np.pi, 200)
    fp = figure(theme, 'across track (°)', xtitle='along track (°)', height=320)
    fp.add_trace(go.Scattergl(x=ape[:, 0], y=ape[:, 1], mode='markers', name='line of sight error',
                              marker=dict(size=4, color=c[0])))
    fp.add_trace(go.Scatter(x=APE_REQ_DEG * np.cos(th), y=APE_REQ_DEG * np.sin(th), mode='lines',
                            name=f'ADCS-002 {APE_REQ_DEG:g}°', line=dict(color=T.STATUS['warning'], dash='dot')))
    r3 = b.ape_3s_deg
    fp.add_trace(go.Scatter(x=r3 * np.cos(th), y=r3 * np.sin(th), mode='lines', name=f'3σ {r3:.3f}°',
                            line=dict(color=c[2])))
    fp.update_yaxes(scaleanchor='x', scaleratio=1)
    fp.update_layout(hovermode='closest')
    t = b.t - b.t[0]
    ts = figure(theme, 'deg', xtitle='s into strip')
    ts.add_trace(go.Scatter(x=t, y=ape[:, 0], name='along track', line=dict(color=c[0], width=1.4)))
    ts.add_trace(go.Scatter(x=t, y=ape[:, 1], name='across track', line=dict(color=c[1], width=1.4)))
    ts.add_trace(go.Scatter(x=t, y=np.degrees(np.linalg.norm(b.ake, axis=1)), name='|knowledge error|',
                            line=dict(color=k['neutral'], width=1.2, dash='dash')))
    rows = b.geo_rows
    bars = figure(theme, '', xtitle='m (3σ)', height=max(220, 40 + 26 * len(rows)))
    bars.add_trace(go.Bar(y=[r.contributor for r in rows], x=[r.value for r in rows], orientation='h',
                          marker_color=[c[2] if r.kind == 'simulated' else k['faint'] for r in rows],
                          text=[f'{r.value:.0f} m · {r.kind}' for r in rows], textposition='outside',
                          name='contributor', hovertemplate='%{y}: %{x:.1f} m<extra></extra>'))
    bars.add_vline(x=GEOLOCATION_REQ_M, line=dict(color=T.STATUS['warning'], dash='dot'),
                   annotation=dict(text=f'MIS-002 {GEOLOCATION_REQ_M:.0f} m', font=dict(size=10)))
    bars.update_yaxes(autorange='reversed')
    bars.update_xaxes(range=[0, 1.2 * GEOLOCATION_REQ_M])
    bars.update_layout(hovermode='closest', showlegend=False, margin=dict(l=170))
    windows = np.array([w for w in (2, 4, 6, 10, 20, 30, 45, 60) if w * 2 < len(b.t) * b.dt])
    rpe = figure(theme, 'deg (3σ)', xtitle='window (s)')
    rpe.add_trace(go.Scatter(x=windows, y=[b.rpe_3s_deg(w) for w in windows], mode='lines+markers', name='RPE',
                             line=dict(color=c[2])))
    threshold(rpe, RPE_REQ_DEG, f'ADCS-015 {RPE_REQ_DEG:g}°', T.STATUS['warning'])
    rpe.add_vline(x=RPE_WINDOW_S, line=dict(color=T.STATUS['warning'], dash='dot'))
    threshold(rpe, np.degrees(three_sigma(np.linalg.norm(b.ape - b.ape.mean(axis=0), axis=1))),
              'whole-strip spread', k['muted'], dash='dash')
    rpe.update_layout(hovermode='closest')
    return [Chart('chart.focal_plane', 'Line of sight on the focal plane', fp, timeseries=False, height=320,
                  subtitle=f'{b.imager.product}, {b.tdi} TDI stages, {len(b.t)} s strip',
                  stats=[('APE 3σ', f'{b.ape_3s_deg:.4f}°'), ('geolocation', f'{b.geolocation_3s_m:.0f} m')]),
            Chart('chart.ape', 'Absolute pointing error over the strip', ts, timeseries=False, subtitle=b.summary()),
            Chart('chart.geolocation', 'Geolocation budget', bars, timeseries=False,
                  height=max(220, 40 + 26 * len(rows)),
                  subtitle=f'RSS {b.geolocation_3s_m:.0f} m (3σ); aqua simulated, grey allocated'),
            Chart('chart.rpe', 'Relative pointing error against window', rpe, timeseries=False,
                  subtitle='How much the line of sight wanders within a window: what smears an image')]


def design(sizing, gains, theme: str) -> list[Chart]:
    c, k = series(theme), tokens(theme)
    out = []
    if sizing is not None:
        s = sizing
        margin = np.array([r.margin * 100 for r in s.rows])
        fig = figure(theme, '', xtitle='margin = capability / demand − 1 (%), log scale',
                     height=max(240, 50 + 34 * len(s.rows)))
        fig.add_trace(go.Bar(y=[r.item for r in s.rows], x=np.maximum(margin, 1.0), orientation='h',
                             marker_color=[T.STATUS['good'] if r.meets(s.phase) else T.STATUS['critical'] for r in s.rows],
                             text=[f'{"✓" if r.meets(s.phase) else "■"} {m:.0f}%' for r, m in zip(s.rows, margin)],
                             textposition='outside', hovertemplate='%{y}: %{x:.0f}%<extra></extra>', name='margin'))
        for i, (phase, req) in enumerate(PHASE_MARGIN.items()):
            fig.add_vline(x=req * 100, line=dict(color=c[3 + i], dash='dash', width=1),
                          annotation=dict(text=f'Phase {phase} {req:.0%}', font=dict(size=10, color=c[3 + i])))
        fig.update_xaxes(type='log', range=[1, np.log10(max(margin.max() * 3, 300))])
        fig.update_yaxes(autorange='reversed')
        fig.update_layout(hovermode='closest', showlegend=False, margin=dict(l=220))
        out.append(Chart('chart.sizing', f'Actuator margins, Phase {s.phase}', fig, timeseries=False,
                         height=max(240, 50 + 34 * len(s.rows)),
                         subtitle=f'GSFC-STD-1000 rule 1.31.  {s.wheel}; {s.rod}'))
    if gains is not None:
        g = gains
        fig = figure(theme, 'APE 3σ (°)', xtitle='ωn (rad/s)', height=320)
        for col, z in zip(c, sorted({x.zeta for x in g.candidates})):
            cs = sorted((x for x in g.candidates if x.zeta == z and x.flown), key=lambda x: x.wn)
            if cs:
                fig.add_trace(go.Scatter(x=[x.wn for x in cs], y=[x.ape_3s_deg for x in cs], mode='lines+markers',
                                         name=f'ζ = {z:.2f}', line=dict(color=col, width=1.4),
                                         marker=dict(size=9, color=[col if x.feasible() else 'rgba(0,0,0,0)' for x in cs],
                                                     line=dict(color=col, width=1.5))))
            bad = [x for x in g.candidates if x.zeta == z and not x.margins_ok]
            if bad:
                fig.add_trace(go.Scatter(x=[x.wn for x in bad], y=[APE_REQ_DEG] * len(bad), mode='markers',
                                         marker=dict(symbol='x', size=9, color=col), name=f'ζ {z:.2f} fails margins',
                                         showlegend=False))
        if g.baseline.flown:
            fig.add_trace(go.Scatter(x=[g.baseline.wn], y=[g.baseline.ape_3s_deg], mode='markers', name='current',
                                     marker=dict(symbol='square-open', size=13, color=k['text'])))
        if g.best is not None:
            fig.add_trace(go.Scatter(x=[g.best.wn], y=[g.best.ape_3s_deg], mode='markers',
                                     name=f'best (ωn {g.best.wn:.3f})',
                                     marker=dict(symbol='star', size=18, color=T.STATUS['good'])))
        threshold(fig, APE_REQ_DEG, 'ADCS-002 0.1°', T.STATUS['critical'])
        fig.update_xaxes(type='log')
        fig.update_layout(hovermode='closest')
        out.append(Chart('chart.gain_trade', f'PID gain trade, {g.off_nadir_deg:g}° strip', fig, timeseries=False,
                         height=320, subtitle='Hollow: outside the image limits; ×: fails the stability margins'))
    return out


LIFE_CURVES = (('alt_cycle_km', 'through the solar cycle from the epoch', 0),
               ('alt_max_km', 'launched at solar maximum', 1),
               ('alt_low_drag_km', 'smallest face forward', 6))


def allowances(w) -> list[tuple[str, float, bool]]:
    alt0 = w.alt_cycle_km[0]
    end = w.alt_end_km if np.isfinite(w.alt_end_km) else w.floor_km - 1.0
    return [
        ('battery cycle life', w.battery_life_used, w.battery_life_used <= 1.0),
        ('battery charge at end of life', (1.0 - w.eol_min_soc) / (1.0 - w.soc_floor), w.eol_min_soc >= w.soc_floor),
        ('wheel bearings', float(w.revs_mission.max() / w.rated_revs), bool(np.all(w.revs_mission <= w.rated_revs))),
        ('altitude to the control floor', (alt0 - end) / (alt0 - w.floor_km), end >= w.floor_km),
    ]


def lifetime(w, theme: str) -> list[Chart]:
    c, k = series(theme), tokens(theme)
    rows = allowances(w)
    used = np.array([u for _, u, _ in rows]) * 100
    bars = figure(theme, '', xtitle='% of the allowance; 100% is the limit', height=240)
    bars.add_trace(go.Bar(y=[n for n, _, _ in rows], x=np.maximum(used, 0.5), orientation='h',
                          marker_color=[T.STATUS['good'] if ok else T.STATUS['critical'] for _, _, ok in rows],
                          text=[f'{"✓ pass" if ok else "■ fail"} {u:.0f}%' for u, (_, _, ok) in zip(used, rows)],
                          textposition='outside', hovertemplate='%{y}: %{x:.0f}%<extra></extra>', name='used'))
    bars.add_vline(x=100, line=dict(color=k['muted'], dash='dash'))
    bars.update_xaxes(range=[0, max(130, used.max() * 1.25)])
    bars.update_yaxes(autorange='reversed')
    bars.update_layout(hovermode='closest', showlegend=False, margin=dict(l=210))
    alt = figure(theme, 'altitude (km)', xtitle='years from the epoch')
    for attr, label, slot in LIFE_CURVES:
        a = getattr(w, attr)
        alt.add_trace(go.Scatter(x=w.t_years, y=a, name=label, line=dict(color=c[slot], width=1.8)))
    threshold(alt, w.floor_km, f'control floor {w.floor_km:.0f} km', k['muted'], dash='dash')
    alt.add_vline(x=w.years, line=dict(color=k['muted'], dash='dot'),
                  annotation=dict(text=f'end of mission ({w.years:g} y)', font=dict(size=10)))
    alt.update_yaxes(range=[140, w.alt_cycle_km[0] + 20])
    return [Chart('chart.allowances', f'Share of each allowance used in {w.years:g} years', bars, timeseries=False,
                  height=240, subtitle=f'Rods {w.rod_duty.max():.0%} duty; FDIR tolerates drag growth up to '
                                       f'{w.max_growth_Nm_per_h:.1e} N·m/h'),
            Chart('chart.decay', f'Orbit decay from {w.alt_cycle_km[0]:.0f} km', alt, timeseries=False,
                  subtitle=f'Epoch {w.epoch_year:.1f}; the control floor is where the rods run out of authority')]
