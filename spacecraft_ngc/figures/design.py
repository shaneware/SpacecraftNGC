"""
The design figure for the report: actuator sizing (analysis/sizing.py) or the gain trade
(analysis/gain_design.py), whichever the last analysis produced.

    Sizing: margin of each demand, against the Phase A/B/C lines
    Gains:  APE against bandwidth, one line per damping ratio; margins and limits marked
"""

import numpy as np

from ..analysis.pointing_budget import APE_REQ_DEG
from ..analysis.sizing import PHASE_MARGIN

TEXT = '#cdd6f4'
OK, SHORT = '#a6e3a1', '#f38ba8'
PHASE_COLOURS = {'A': '#f9e2af', 'B': '#fab387', 'C': '#89b4fa'}
ZETA_COLOURS = ('#89b4fa', '#a6e3a1', '#f9e2af', '#cba6f7', '#fab387')

def draw(fig, sizing, gains, style, legend):
    """Draw whatever is present on fig.  `style(ax, title, ylabel)` and `legend(ax)` are the page's helpers."""
    fig.clear()
    parts = [p for p in (sizing, gains) if p is not None]
    axes = fig.subplots(len(parts), 1, squeeze=False)[:, 0]
    fig.subplots_adjust(hspace=0.55, left=0.30 if sizing is not None else 0.1, right=0.97, top=0.93, bottom=0.08)
    k = 0
    if sizing is not None:
        _sizing(axes[k], sizing, style, legend)
        k += 1
    if gains is not None:
        _gains(axes[k], gains, style, legend)

def _sizing(ax, s, style, legend):
    style(ax, f'Actuator margin, Phase {s.phase}', '')
    names = [r.item.replace(': ', ':\n') for r in s.rows]
    margin = np.array([r.margin * 100 for r in s.rows])
    y = np.arange(len(names))[::-1]
    ax.barh(y, np.maximum(margin, 1.0), color=[OK if r.meets(s.phase) else SHORT for r in s.rows], height=0.6)
    for yi, m in zip(y, margin):
        ax.text(max(m, 1.0) * 1.08, yi, f'{m:.0f}%', va='center', color=TEXT, fontsize=6)
    for phase, req in PHASE_MARGIN.items():
        ax.axvline(req * 100, color=PHASE_COLOURS[phase], linewidth=0.8, linestyle='--',
                   label=f'Phase {phase}: {req:.0%}')
    ax.set_xscale('log')
    ax.set_xlim(10, max(margin.max() * 3, 300))
    ax.set_yticks(y, names, fontsize=6)
    ax.set_xlabel(f'margin = capability / demand − 1 (%), log scale; GSFC-STD-1000 rule 1.31\n{s.wheel}; {s.rod}',
                  color=TEXT, fontsize=6)
    legend(ax, loc='lower right')

def _gains(ax, tr, style, legend):
    best, base = tr.best, tr.baseline
    style(ax, f'PID gain trade, {tr.off_nadir_deg:g}° strip', 'APE 3σ (°)')
    zetas = sorted({c.zeta for c in tr.candidates})
    for colour, z in zip(ZETA_COLOURS, zetas):
        cs = sorted((c for c in tr.candidates if c.zeta == z and c.flown), key=lambda c: c.wn)
        if cs:
            ax.plot([c.wn for c in cs], [c.ape_3s_deg for c in cs], '-', color=colour, linewidth=1.0,
                    label=f'ζ = {z:.2f}')
        for c in cs:
            ax.plot(c.wn, c.ape_3s_deg, 'o', markersize=4, color=colour,
                    markerfacecolor=colour if c.feasible() else 'none')
        bad = [c for c in tr.candidates if c.zeta == z and not c.margins_ok]
        if bad:
            ax.plot([c.wn for c in bad], [APE_REQ_DEG] * len(bad), 'x', color=colour, markersize=5)
    if base.flown:
        ax.plot(base.wn, base.ape_3s_deg, 's', markersize=7, markerfacecolor='none', color=TEXT, label='current')
    if best is not None:
        ax.plot(best.wn, best.ape_3s_deg, '*', markersize=11, color=OK, label=f'best (ωn {best.wn:.3f})')
    ax.axhline(APE_REQ_DEG, color=SHORT, linewidth=0.8, linestyle=':', label='ADCS-002 0.1°')
    ax.set_xscale('log')
    ax.set_xlabel('ωn (rad/s);  hollow: outside the image limits;  ×: fails the stability margins', color=TEXT,
                  fontsize=6)
    legend(ax, loc='upper right', ncol=3)
