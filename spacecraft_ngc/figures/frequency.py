"""
The frequency-response figure for the report: the wheel pointing loop from analysis/linear.py drawn
six ways, each with the ADCS-014 limits (6 dB, 30°) where they apply.

    Bode magnitude | Bode phase
    Nichols        | Nyquist (near −1)
    |S| and |T|    | validation: linear prediction over the full simulation
"""

import numpy as np

from ..analysis.linear import GM_REQUIRED_DB, PM_REQUIRED_DEG, LinearReport

AXIS_COLORS = ('#f38ba8', '#a6e3a1', '#89b4fa')     # x, y, z as on every other page
LIMIT = '#f9e2af'


def _phase_deg(L: np.ndarray, w: np.ndarray, wc: float) -> np.ndarray:
    """Unwrapped phase, shifted by whole turns so the crossover phase lies in (−360°, 0°]."""
    ph = np.degrees(np.unwrap(np.angle(L)))
    at_c = np.interp(wc, w, ph) if np.isfinite(wc) else ph[0]
    return ph - 360.0 * np.ceil(at_c / 360.0)


def draw(fig, rep: LinearReport, style, legend):
    """Draw the report on fig.  `style(ax, title, ylabel)` and `legend(ax)` are the page's helpers."""
    fig.clear()
    axes = fig.subplots(3, 2)
    fig.subplots_adjust(hspace=0.55, wspace=0.3, left=0.1, right=0.98, top=0.88, bottom=0.07)
    fig.suptitle(rep.summary().replace(': ', '\n', 1).replace(', linear', '\nlinear'), color='#cdd6f4', fontsize=7)
    (mag, pha), (nic, nyq), (sen, val) = axes
    w = rep.w

    style(mag, 'Bode |L| (dot: crossover)', 'dB')
    style(pha, 'Bode phase (bar: margin)', 'deg')
    style(nic, f'Nichols (box: ±{GM_REQUIRED_DB:g} dB, ±{PM_REQUIRED_DEG:g}°)', 'dB')
    style(nyq, 'Nyquist (circle: |S| = 2)', 'Im')
    style(sen, '|S| solid, |T| dashed', 'dB')
    style(val, 'Step: sim solid, linear dashed', 'deg')

    for a, c in zip(rep.axes, AXIS_COLORS):
        db = 20 * np.log10(np.abs(a.L))
        ph = _phase_deg(a.L, w, a.w_crossover)
        label = f'{a.axis}: PM {a.pm_deg:.0f}°, GM +{a.gm_upper_db:.1f}/{a.gm_lower_db:.1f} dB'
        mag.semilogx(w, db, color=c, linewidth=1.2, label=label)
        pha.semilogx(w, ph, color=c, linewidth=1.2)
        if np.isfinite(a.w_crossover):
            pha.plot([a.w_crossover] * 2, [-180, -180 + a.pm_deg], color=c, linewidth=2.5, alpha=0.7)
            mag.plot(a.w_crossover, 0, 'o', color=c, markersize=3)
        nic.plot(ph, db, color=c, linewidth=1.2)
        nyq.plot(a.L.real, a.L.imag, color=c, linewidth=1.2)
        sen.semilogx(w, 20 * np.log10(np.abs(a.S)), color=c, linewidth=1.2, label=f'{a.axis}: Ms {a.ms_db:.2f} dB')
        sen.semilogx(w, 20 * np.log10(np.abs(a.T)), color=c, linewidth=1.0, linestyle='--')

    mag.axhline(0, color=LIMIT, linewidth=0.8, linestyle=':')
    mag.set_ylim(-60, 80)
    pha.axhline(-180, color=LIMIT, linewidth=0.8, linestyle=':')
    pha.set_ylim(-300, -60)
    for ax in (mag, pha, sen):
        ax.set_xlabel('rad/s', color='#cdd6f4', fontsize=6)
        ax.axvline(np.pi / rep.dt, color='#888899', linewidth=0.6, linestyle='--')   # Nyquist frequency

    nic.add_patch(_box(-180 - PM_REQUIRED_DEG, -GM_REQUIRED_DB, 2 * PM_REQUIRED_DEG, 2 * GM_REQUIRED_DB))
    nic.plot(-180, 0, '+', color=LIMIT, markersize=8)
    nic.set_xlim(-300, -60)
    nic.set_ylim(-40, 40)
    nic.set_xlabel('phase (deg)', color='#cdd6f4', fontsize=6)

    t = np.linspace(0, 2 * np.pi, 200)
    nyq.plot(-1 + 0.5 * np.cos(t), 0.5 * np.sin(t), color=LIMIT, linewidth=0.8, linestyle=':')
    nyq.plot(-1, 0, '+', color=LIMIT, markersize=8)
    nyq.set_xlim(-3, 1)
    nyq.set_ylim(-2, 2)
    nyq.set_aspect('equal', adjustable='box')
    nyq.set_xlabel('Re', color='#cdd6f4', fontsize=6)

    sen.axhline(20 * np.log10(2), color=LIMIT, linewidth=0.8, linestyle=':')
    sen.set_ylim(-60, 10)

    if rep.t is not None:
        for k, c in enumerate(AXIS_COLORS):
            val.plot(rep.t, np.degrees(rep.simulated[:, k]), color=c, linewidth=1.2)
            val.plot(rep.t, np.degrees(rep.predicted[:, k]), color=c, linewidth=1.0, linestyle='--')
        val.set_xlabel('s', color='#cdd6f4', fontsize=6)
    legend(mag, loc='upper right')
    legend(sen, loc='lower right')


def _box(x, y, width, height):
    from matplotlib.patches import Rectangle
    return Rectangle((x, y), width, height, facecolor=LIMIT, alpha=0.15, edgecolor=LIMIT, linewidth=0.8)
