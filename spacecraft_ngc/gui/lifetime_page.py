"""
The Lifetime page (analysis/lifetime.py): what three years use up, and how the orbit decays.

    allowance used   each wear limit's share used by the end of the mission; 100% is the limit
    altitude         decay through the solar cycle from the epoch, from solar maximum (the worst
                     launch date), and with the smallest face forward; the control floor and the
                     end of the mission marked

Status colours are reserved for pass and fail, and each bar carries an icon and a word.
"""

import numpy as np

TEXT, MUTED = '#cdd6f4', '#888899'
OK, FAIL = '#a6e3a1', '#f38ba8'
CURVES = (('alt_cycle_km', 'through the solar cycle from the epoch', '#89b4fa'),
          ('alt_max_km', 'launched at solar maximum', '#fab387'),
          ('alt_low_drag_km', 'smallest face forward', '#cba6f7'))


def allowances(w) -> list[tuple[str, float, bool]]:
    """(item, share of its allowance used by the end of the mission, passed)."""
    alt0 = w.alt_cycle_km[0]
    end = w.alt_end_km if np.isfinite(w.alt_end_km) else w.floor_km - 1.0
    return [
        ('battery cycle life', w.battery_life_used, w.battery_life_used <= 1.0),
        ('battery charge at end of life', (1.0 - w.eol_min_soc) / (1.0 - w.soc_floor), w.eol_min_soc >= w.soc_floor),
        ('wheel bearings', float(w.revs_mission.max() / w.rated_revs), bool(np.all(w.revs_mission <= w.rated_revs))),
        ('altitude to the control floor', (alt0 - end) / (alt0 - w.floor_km), end >= w.floor_km),
    ]


def draw(fig, w, style, legend):
    fig.clear()
    top, bottom = fig.subplots(2, 1)
    fig.subplots_adjust(hspace=0.65, left=0.30, right=0.95, top=0.93, bottom=0.10)
    _allowances(top, w, style)
    _altitude(bottom, w, style, legend)


def _allowances(ax, w, style):
    style(ax, f'Share of each allowance used in {w.years:g} years', '')
    rows = allowances(w)
    y = np.arange(len(rows))[::-1]
    used = np.array([u for _, u, _ in rows]) * 100
    ax.barh(y, np.maximum(used, 0.5), color=[OK if ok else FAIL for _, _, ok in rows], height=0.55)
    for yi, u, (_, _, ok) in zip(y, used, rows):
        ax.text(max(u, 0.5) + 2, yi, f'{"✓ pass" if ok else "■ fail"}  {u:.0f}%', va='center', color=TEXT, fontsize=6)
    ax.axvline(100, color=MUTED, linewidth=0.8, linestyle='--')
    ax.set_xlim(0, max(130, used.max() * 1.25))
    ax.set_yticks(y, [name for name, _, _ in rows], fontsize=6)
    ax.set_xlabel(f'% of the allowance; 100% = the limit.  Wheels {", ".join(f"{c:.1f}" for c in w.crossings_per_orbit)} '
                  f'zero crossings per orbit; rods {w.rod_duty.max():.0%} duty;\nFDIR tolerates drag growth up to '
                  f'{w.max_growth_Nm_per_h:.1e} N·m/h for {w.years:g} years', color=TEXT, fontsize=6)


def _altitude(ax, w, style, legend):
    style(ax, f'Orbit decay from {w.alt_cycle_km[0]:.0f} km (epoch {w.epoch_year:.1f})', 'altitude (km)')
    for attr, label, colour in CURVES:
        alt = getattr(w, attr)
        ax.plot(w.t_years, alt, color=colour, linewidth=1.4, label=label)
        last = np.flatnonzero(np.isfinite(alt))
        if len(last):
            ax.plot(w.t_years[last[-1]], alt[last[-1]], 'o', color=colour, markersize=3)
    ax.axhline(w.floor_km, color=MUTED, linewidth=0.8, linestyle='--', label=f'control floor {w.floor_km:.0f} km')
    ax.axvline(w.years, color=MUTED, linewidth=0.8, linestyle=':', label=f'end of mission ({w.years:g} y)')
    ax.set_ylim(140, w.alt_cycle_km[0] + 20)
    ax.set_xlabel('years from the epoch; a dot marks re-entry', color=TEXT, fontsize=6)
    legend(ax, loc='lower center', bbox_to_anchor=(0.71, 0.0))
