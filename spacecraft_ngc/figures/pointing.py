"""
The pointing-budget figure for the report: one imaging strip from analysis/pointing_budget.py.

    Line of sight on the focal plane     | APE along and across the track over the strip
    Geolocation budget, by contributor   | RPE against window length
"""

import numpy as np

from ..analysis.pointing_budget import (APE_REQ_DEG, GEOLOCATION_REQ_M, RPE_REQ_DEG, RPE_WINDOW_S, Budget,
                                        three_sigma)

ALONG, CROSS = '#89b4fa', '#f38ba8'
SIMULATED, ALLOCATED = '#a6e3a1', '#6c7086'
LIMIT = '#f9e2af'
TEXT = '#cdd6f4'


def draw(fig, b: Budget, style, legend):
    """Draw the budget on fig.  `style(ax, title, ylabel)` and `legend(ax)` are the page's helpers."""
    fig.clear()
    (fp, ts), (bars, rpe) = fig.subplots(2, 2)
    fig.subplots_adjust(hspace=0.45, wspace=0.35, left=0.1, right=0.98, top=0.88, bottom=0.09)
    fig.suptitle(f'{b.imager.product}, {b.tdi} TDI stages, {len(b.t)} s strip\n{b.summary()}',
                 color=TEXT, fontsize=7)

    # Focal plane: where the true line of sight fell, relative to the commanded one
    ape = np.degrees(b.ape)
    style(fp, 'True LOS − commanded (circle: ADCS-002)', 'across track (°)')
    fp.plot(ape[:, 0], ape[:, 1], '.', color=SIMULATED, markersize=2)
    th = np.linspace(0, 2 * np.pi, 200)
    fp.plot(APE_REQ_DEG * np.cos(th), APE_REQ_DEG * np.sin(th), color=LIMIT, linewidth=0.8, linestyle=':')
    r3 = b.ape_3s_deg
    fp.plot(r3 * np.cos(th), r3 * np.sin(th), color=SIMULATED, linewidth=0.8)
    fp.set_aspect('equal', adjustable='datalim')
    fp.set_xlabel('along track (°)', color=TEXT, fontsize=6)

    # Time series
    style(ts, 'APE components', 'deg')
    t = b.t - b.t[0]
    ts.plot(t, ape[:, 0], color=ALONG, linewidth=1.0, label='along track')
    ts.plot(t, ape[:, 1], color=CROSS, linewidth=1.0, label='across track')
    ts.plot(t, np.degrees(np.linalg.norm(b.ake, axis=1)), color=TEXT, linewidth=0.8, linestyle='--',
            label='|knowledge error|')
    ts.set_xlabel('s into strip', color=TEXT, fontsize=6)
    legend(ts)

    # Geolocation budget: simulated terms in colour, allocations in grey
    style(bars, f'Geolocation (3σ): RSS {b.geolocation_3s_m:.0f} m', '')
    y = np.arange(len(b.geo_rows))
    bars.barh(y, [r.value for r in b.geo_rows],
              color=[SIMULATED if r.kind == 'simulated' else ALLOCATED for r in b.geo_rows])
    for yi, row in zip(y, b.geo_rows):        # names on the bars: tick labels clip in a narrow window
        bars.text(row.value + 2.0, yi, f'{row.contributor}  {row.value:.0f} m', va='center', color=TEXT, fontsize=5)
    bars.set_yticks([])
    bars.set_xlim(0, 1.15 * GEOLOCATION_REQ_M)
    bars.invert_yaxis()
    bars.axvline(GEOLOCATION_REQ_M, color=LIMIT, linewidth=0.8, linestyle=':')
    bars.set_xlabel('m (green simulated, grey allocated; line: MIS-002)', color=TEXT, fontsize=6)

    # RPE against window: short windows see only jitter; long ones approach the APE spread
    style(rpe, 'RPE against window', 'deg (3σ)')
    windows = np.array([w for w in (2, 4, 6, 10, 20, 30, 45, 60) if w * 2 < len(b.t) * b.dt])
    rpe.plot(windows, [b.rpe_3s_deg(w) for w in windows], 'o-', color=SIMULATED, markersize=3)
    rpe.axhline(RPE_REQ_DEG, color=LIMIT, linewidth=0.8, linestyle=':')
    rpe.axvline(RPE_WINDOW_S, color=LIMIT, linewidth=0.8, linestyle=':')
    rpe.axhline(np.degrees(three_sigma(np.linalg.norm(b.ape - b.ape.mean(axis=0), axis=1))), color=TEXT,
                linewidth=0.8, linestyle='--')
    rpe.set_xlabel('window (s); dashed: whole-strip spread', color=TEXT, fontsize=6)
