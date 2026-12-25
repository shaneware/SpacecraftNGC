"""
The Navigation page: the flight software's orbit against the truth, and GNSS time.

    position error   radial, along-track and cross-track (RTN), with the filter's ±3σ
    velocity error   the same, for velocity
    receiver         satellites in view and the navigation source (fixes, propagating)
    time             the GNSS-disciplined clock's error, and its loop state

Truth is on this page on purpose: the ground never sees it.  The filter's own 3σ is what
the ground and the planner do see, so the page shows whether the error stays inside it.
"""

import numpy as np

from ..comms.clock import TimeService
from ..fsw.messages import KnowledgeSource as Src

TEXT, ACCENT, GREEN, RED, YELLOW, ORANGE = '#cdd6f4', '#89b4fa', '#a6e3a1', '#f38ba8', '#f9e2af', '#fab387'
RTN_COLORS = (RED, GREEN, ACCENT)
SOURCE_STYLE = {Src.NAV_PRIOR: ('uploaded prior', ORANGE), Src.NAV_GNSS: ('GNSS fixes', GREEN),
                Src.NAV_PROPAGATED: ('propagating', YELLOW)}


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


class NavigationPage:
    def __init__(self, page, figure, style, legend):
        self._style, self._legend = style, legend
        self.fig, self.canvas = figure(page)

    def show(self, result):
        fig = self.fig
        fig.clear()
        cfg = result.config
        if cfg is None or getattr(cfg, 'navigation', None) is None or not len(result.r_nav_hist):
            fig.text(0.5, 0.5, 'No navigation in this run', ha='center', va='center', color=TEXT, fontsize=9)
            self.canvas.draw()
            return
        if cfg.navigation.kind == 'truth':
            fig.text(0.5, 0.5, 'Navigation is set to truth (Orbit tab → Navigation):\n'
                     'the flight software is handed the true orbit, so there is no error to show.',
                     ha='center', va='center', color=TEXT, fontsize=9)
            self.canvas.draw()
            return
        t = result.t / 60.0
        dr, dv, sr3, sv3 = rtn_errors(result)
        axes = fig.subplots(4, 1, sharex=True)
        fig.subplots_adjust(hspace=0.45, left=0.13, right=0.97, top=0.96, bottom=0.07)

        ax = axes[0]
        self._style(ax, 'Position error, onboard − truth (RTN)  and the filter\'s ±3σ', 'm')
        ax.fill_between(t, -sr3, sr3, color=ACCENT, alpha=0.12, linewidth=0, label='±3σ (reported)')
        for k, (name, c) in enumerate(zip(('radial', 'along-track', 'cross-track'), RTN_COLORS)):
            ax.plot(t, dr[:, k], color=c, linewidth=1.0, label=name)
        # The prior is hundreds of metres off: scale to the converged error, not the first minute
        late = result.t > min(300.0, result.t[-1] / 2)
        top = max(1.5 * float(np.abs(dr[late]).max()), 1.2 * float(sr3[late].min())) if late.any() else None
        if top:
            ax.set_ylim(-top, top)
        self._legend(ax, ncol=4, loc='upper right')

        ax = axes[1]
        self._style(ax, 'Velocity error (RTN) and ±3σ', 'mm/s')
        ax.fill_between(t, -1e3 * sv3, 1e3 * sv3, color=ACCENT, alpha=0.12, linewidth=0)
        for k, c in enumerate(RTN_COLORS):
            ax.plot(t, 1e3 * dv[:, k], color=c, linewidth=1.0)
        if late.any():
            top = max(1.5e3 * float(np.abs(dv[late]).max()), 1.2e3 * float(sv3[late].min()))
            ax.set_ylim(-top, top)

        ax = axes[2]
        self._style(ax, 'GNSS satellites in the fix, and the navigation source', 'sats')
        rx = next((s for s in cfg.sensors if s.kind == 'gnss' and s.enabled), None)
        sats = result.sensor_hist.get(f'{rx.name}.sats') if rx is not None else None
        if sats is not None:
            ax.step(t, np.nan_to_num(sats[:, 0]), where='post', color=TEXT, linewidth=0.9, label='satellites')
            ax.axhline(4, color=RED, linewidth=0.6, linestyle=':', label='4: fewest for a fix')
        src = result.nav_source_hist
        for s, (label, c) in SOURCE_STYLE.items():
            on = src == s
            if on.any():
                ax.fill_between(t, 0, 13, where=on, color=c, alpha=0.15, linewidth=0, step='post', label=label)
        ax.set_ylim(0, 13)
        self._legend(ax, ncol=3, loc='lower right')

        ax = axes[3]
        self._style(ax, 'On-board time − true time (GNSS-disciplined clock)', 'µs')
        err, state = result.clock_error_hist, result.clock_state_hist
        ax.semilogy(t, np.maximum(np.abs(err) * 1e6, 1e-4), color=ACCENT, linewidth=1.0, label='|error|')
        hold = state == TimeService.HOLDOVER
        if hold.any():
            ax.fill_between(t, 1e-4, 1e4, where=hold, color=YELLOW, alpha=0.15, linewidth=0, step='post',
                            label='holdover (no pulse)')
        ax.axhline(1.0, color=GREEN, linewidth=0.6, linestyle=':', label='1 µs: CDH-004 locked')
        ax.axhline(1e3, color=RED, linewidth=0.6, linestyle=':', label='1 ms: CDH-004 holdover')
        ax.set_ylim(1e-4, 1e4)
        self._legend(ax, ncol=2, loc='upper left')
        axes[-1].set_xlabel('Time (min)', color=TEXT, fontsize=7)
        self.canvas.draw()
