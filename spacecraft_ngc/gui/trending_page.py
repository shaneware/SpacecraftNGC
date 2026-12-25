"""
The Trends page: the operations console, from received telemetry only (ops/trending.py).

    limit table    every trended parameter: latest, worst, limits, status now and ever, and
                   when it first left its yellow limits (the onset of a short excursion)
    trend          the selected parameter's samples, its limits and a fit (line, ramp, step)
    per orbit      the same parameter's minimum, mean and maximum each orbit
    event log      flight-software events as the ground received them

Status colours are reserved for status, and each carries an icon and a word, so the
table reads without colour.
"""

import textwrap
import tkinter as tk
from tkinter import ttk

import numpy as np

from ..fsw.events import describe
from ..ops import trending as tr
from ..ops.phases import orbit_period

TEXT, GRID, SERIES, FIT = '#cdd6f4', '#888899', '#89b4fa', '#cba6f7'
STATUS = {tr.OK: ('#a6e3a1', '✓'), tr.YELLOW: ('#f9e2af', '▲'), tr.RED: ('#f38ba8', '■')}
FITS = ('none', 'line', 'ramp', 'step')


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


def _hms(t: float) -> str:
    t = int(round(t))
    return f'{t // 3600}:{t % 3600 // 60:02d}:{t % 60:02d}'


class TrendsPage:
    def __init__(self, page, figure, style, legend):
        self._style, self._legend = style, legend
        pane = ttk.PanedWindow(page, orient='vertical')
        pane.pack(fill='both', expand=True)

        top = ttk.Frame(pane)
        pane.add(top, weight=1)
        cols = ('now', 'worst', 'yellow', 'red', 'status', 'ever', 'first')
        self._table = ttk.Treeview(top, columns=cols, height=6, selectmode='browse')
        self._table.heading('#0', text='Parameter')
        self._table.column('#0', width=130, stretch=False)
        for c, w in zip(cols, (60, 60, 80, 80, 80, 70, 60)):
            self._table.heading(c, text=c.capitalize())
            self._table.column(c, width=w, anchor='e' if c in ('now', 'worst') else 'w')
        for status, (colour, _) in STATUS.items():
            self._table.tag_configure(status, foreground=colour)
        sb = ttk.Scrollbar(top, orient='vertical', command=self._table.yview)
        self._table.configure(yscrollcommand=sb.set)
        self._table.pack(side='left', fill='both', expand=True)
        sb.pack(side='right', fill='y')
        self._table.bind('<<TreeviewSelect>>', lambda e: self._redraw())

        mid = ttk.Frame(pane)
        pane.add(mid, weight=4)
        bar = ttk.Frame(mid)
        bar.pack(side='top', fill='x')
        ttk.Label(bar, text='Fit:').pack(side='left', padx=4)
        self._fit = tk.StringVar(value='none')
        combo = ttk.Combobox(bar, textvariable=self._fit, values=FITS, state='readonly', width=6)
        combo.pack(side='left', padx=2, pady=2)
        combo.bind('<<ComboboxSelected>>', lambda e: self._redraw())
        self._fit_note = ttk.Label(bar, text='', font=('Helvetica', 8))
        self._fit_note.pack(side='left', padx=6)
        self.fig, self.canvas = figure(mid)

        bottom = ttk.Frame(pane)
        pane.add(bottom, weight=1)
        ttk.Label(bottom, text='Events received on the ground', font=('Helvetica', 8)).pack(side='top', anchor='w')
        self._log = tk.Text(bottom, height=5, bg='#1e1e2e', fg=TEXT, font=('Consolas', 8), state='disabled')
        self._log.tag_configure('fault', foreground=STATUS[tr.RED][0])
        self._log.pack(fill='both', expand=True)

        self._trends, self._result, self._period = [], None, None

    # ---------------------------------------------------------------- data
    def show(self, result):
        self._result = result
        self._trends = tr.trends(result) if result is not None else []
        self._period = orbit_period(result.config) if result is not None and result.config is not None else None
        selected = self._selected_name()
        self._table.delete(*self._table.get_children())
        for i, x in enumerate(self._trends):
            colour, icon = STATUS[x.status]
            ever = x.worst_status
            n = x.counts()
            ever_text = (f'{STATUS[ever][1]} {n[tr.RED]} red' if ever == tr.RED else
                         f'{STATUS[ever][1]} {n[tr.YELLOW]} yel.' if ever == tr.YELLOW else '✓')
            self._table.insert('', 'end', iid=str(i), text=f'{x.name} ({x.unit})' if x.unit else x.name,
                               values=(_fmt(x.latest), _fmt(x.worst), _limits(x.limit.yellow), _limits(x.limit.red),
                                       f'{icon} {x.status}' if x.limit.checked else 'trend', ever_text if
                                       x.limit.checked else '',
                                       _hms(x.first_out) if np.isfinite(x.first_out) else ''),
                               tags=(x.status if x.limit.checked else '',))
        names = [x.name for x in self._trends]
        if names:
            pick = names.index(selected) if selected in names else 0
            self._table.selection_set(str(pick))
            self._table.see(str(pick))
        self._fill_log(result)
        self._redraw()

    def _selected_name(self):
        sel = self._table.selection()
        if sel and int(sel[0]) < len(self._trends):
            return self._trends[int(sel[0])].name
        return None

    def select(self, name: str):
        """Show one parameter by name (the drills point at the evidence)."""
        for i, x in enumerate(self._trends):
            if x.name == name:
                self._table.selection_set(str(i))
                self._table.see(str(i))

    def _fill_log(self, result):
        self._log.config(state='normal')
        self._log.delete('1.0', 'end')
        a = result.archive if result is not None else None
        if a is not None and a.events:
            events = sorted(a.events.values(), key=lambda e: e.obt)
            times = a.to_time(np.array([e.obt for e in events]))
            for t, e in zip(times, events):
                text, fault = describe(e.kind, e.arg, e.detail)
                self._log.insert('end', f'{_hms(t)}  #{e.counter:<5d} {text}\n', 'fault' if fault else '')
        else:
            self._log.insert('end', 'No events received yet.\n')
        self._log.config(state='disabled')

    # ---------------------------------------------------------------- plots
    def _redraw(self):
        fig = self.fig
        fig.clear()
        name = self._selected_name()
        x = next((tr_ for tr_ in self._trends if tr_.name == name), None)
        self._fit_note.config(text='')
        if x is None or not len(x.t):
            fig.text(0.5, 0.5, 'No housekeeping on the ground yet.\n(Fly mission phases with ground stations: '
                               'Sim Config → Mission)', ha='center', va='center', color=TEXT, fontsize=9)
            self.canvas.draw()
            return
        axes = fig.subplots(2, 1, sharex=True, gridspec_kw={'height_ratios': [2, 1]})
        fig.subplots_adjust(hspace=0.3, left=0.13, right=0.97, top=0.93, bottom=0.1)
        tm = x.t / 60.0

        ax = axes[0]
        # Wrapped: the reason for the limits is longer than the plot is wide
        self._style(ax, textwrap.fill(f'{x.name}: {x.why}', 90), x.unit)
        ax.plot(tm, x.v, '.', color=SERIES, markersize=2, label='received')
        for side, status, ls in (('yellow', tr.YELLOW, '--'), ('red', tr.RED, '-')):
            levels = [lv for lv in getattr(x.limit, side) if np.isfinite(lv)]
            for k, level in enumerate(levels):
                ax.axhline(level, color=STATUS[status][0], linestyle=ls, linewidth=0.8,
                           label=f'{side} limit' if k == 0 else None)
        kind = self._fit.get()
        if kind != 'none' and len(x.t) >= 8:
            try:
                f = tr.fit(x.t, x.v, kind)
            except ValueError:
                f = None
            if f is not None:
                tt = np.linspace(x.t[0], x.t[-1], 400)
                ax.plot(tt / 60.0, f(tt), color=FIT, linewidth=1.2, label=f'{kind} fit')
                self._fit_note.config(text=self._describe_fit(f, x))
        self._legend(ax, loc='best', ncol=3)

        ax = axes[1]
        if self._period:
            starts, lo, mean, hi = tr.orbit_stats(x.t, x.v, self._period)
            mid = (starts + 0.5 * self._period) / 60.0
            self._style(ax, f'Per orbit ({self._period / 60:.1f} min): minimum, mean, maximum', x.unit)
            ax.vlines(mid, lo, hi, color=GRID, linewidth=2.0)
            ax.plot(mid, mean, 'o', color=SERIES, markersize=4, label='mean')
            ax.plot(mid, lo, '_', color=TEXT, markersize=8, label='min / max')
            ax.plot(mid, hi, '_', color=TEXT, markersize=8)
            self._legend(ax, loc='best', ncol=2)
        ax.set_xlabel('Time (min, UTC from the time correlation)', color=TEXT, fontsize=7)
        self.canvas.draw()

    @staticmethod
    def _describe_fit(f, x) -> str:
        unit = f' {x.unit}' if x.unit else ''
        if f.kind == 'step':
            return f'step of {f.b:+.3g}{unit} at {_hms(f.t0)}; RMS {f.rms:.2g}'
        rate = f'{f.b * 3600:+.3g}{unit}/h'
        start = f' from {_hms(f.t0)}' if f.kind == 'ramp' else ''
        text = f'{rate}{start}; RMS {f.rms:.2g}'
        level = f.heading_for(x.limit)
        if np.isfinite(level):
            left = f.time_to(level, float(x.t[-1]))
            text += ('; red limit reached' if left == 0 else
                     f'; red limit in {left / 3600:.1f} h' if np.isfinite(left) else '')
        return text
