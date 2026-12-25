"""
The Telemetry page: what reached the ground (comms/), or the data budget when that analysis ran.

Flown run:
    one housekeeping parameter as the archive holds it: real time (dots) and playback (crosses)
    link margin in each contact, against the 3 dB requirement (CDH-002)
    recorder in use, against its capacity
Data budget (analysis/data_budget.py):
    recorder over two days | wait from recording to the ground
    margin against elevation | contacts
"""

import textwrap
import tkinter as tk
from tkinter import ttk

import numpy as np

from ..analysis.data_budget import LATENCY_REQ_S, MARGIN_REQ_DB

TEXT, GRID = '#cdd6f4', '#888899'
RT, PLAYBACK = '#89b4fa', '#fab387'          # real time and playback; also told apart by marker
COMPONENTS = ('#89b4fa', '#fab387', '#a6e3a1', '#cba6f7', '#f9e2af', '#94e2d5')
LIMIT, CONTACT = '#f9e2af', '#a6e3a1'
DEFAULT = 'EPS.soc'


class TelemetryPage:
    def __init__(self, page, figure, style, legend):
        self._style, self._legend = style, legend
        bar = ttk.Frame(page)
        bar.pack(side='top', fill='x')
        ttk.Label(bar, text='Parameter:').pack(side='left', padx=4)
        self._param = tk.StringVar(value=DEFAULT)
        self._combo = ttk.Combobox(bar, textvariable=self._param, state='readonly', width=32)
        self._combo.pack(side='left', padx=4, pady=2)
        self._combo.bind('<<ComboboxSelected>>', lambda e: self._redraw())
        self._note = ttk.Label(page, text='', font=('Helvetica', 8))     # own row: it is long
        self._note.pack(side='top', fill='x', padx=4)
        self.fig, self.canvas = figure(page)
        self._result = self._budget = None

    def show(self, result, budget=None):
        self._result, self._budget = result, budget
        a = result.archive
        names = [f'{d.name}.{f.name}' for d in a.defs.values() if d.name != 'EVENTS' for f in d.fields] if a else []
        self._combo.config(values=names, state='readonly' if names and budget is None else 'disabled')
        if names and self._param.get() not in names:
            self._param.set(DEFAULT if DEFAULT in names else names[0])
        self._redraw()

    def _redraw(self):
        if self._budget is not None:
            self._draw_budget(self._budget)
        else:
            self._draw_flown(self._result)
        self.canvas.draw()

    # ---- a flown run
    def _draw_flown(self, r):
        fig = self.fig
        fig.clear()
        a = r.archive
        tot = a.totals() if a is not None else None
        if a is None or not (tot['rt'] or tot['playback']):
            self._note.config(text='')
            fig.text(0.5, 0.5, 'No packets reached the ground: no station was in view.\n'
                               '(Sim Config → Mission → fly mission phases, with stations)',
                     ha='center', va='center', color=TEXT, fontsize=9)
            return
        s = r.cdh_stats
        self._note.config(text=f"{tot['rt']:,} real-time + {tot['playback']:,} playback packets; "
                               f"{tot['rt_missing'] + tot['playback_missing']} missing, {tot['rejected']} failed CRC")
        fig.suptitle(f"Clock drift fitted {a.correlation.drift_ppm:.2f} ppm, residual "
                     f"{a.correlation.residual_s * 1000:.1f} ms\n{s['backlog_packets']:,} packets "
                     f"({s['backlog_bytes'] / 1024:.0f} KiB) still on board, {s['overwritten']} overwritten",
                     color=TEXT, fontsize=7)
        axes = fig.subplots(3, 1, sharex=True, gridspec_kw={'height_ratios': [1.6, 1, 1]})
        fig.subplots_adjust(hspace=0.35, left=0.12, right=0.97, top=0.9, bottom=0.08)
        contact = np.array([bool(c) for c in r.contact_hist])
        tm = r.t / 60.0

        # 1. the chosen parameter
        ax = axes[0]
        packet, field = self._param.get().split('.', 1)
        f = a.packet(packet).field(field)
        t, v, rt = a.series(packet, field)
        self._style(ax, f'{packet}.{field}' + (f': {f.desc}' if f.desc else ''), f.unit)
        v = v.reshape(len(t), -1)
        for k in range(v.shape[1]):
            colour = COMPONENTS[k % len(COMPONENTS)] if v.shape[1] > 1 else RT
            ax.plot(t[rt] / 60.0, v[rt, k], '.', color=colour, markersize=2,
                    label=(f'[{k}]' if v.shape[1] > 1 else 'real time'))
            ax.plot(t[~rt] / 60.0, v[~rt, k], 'x', color=colour if v.shape[1] > 1 else PLAYBACK, markersize=3,
                    label=None if v.shape[1] > 1 else 'playback')
        if v.shape[1] > 1:
            ax.plot([], [], '.', color=GRID, label='real time')
            ax.plot([], [], 'x', color=GRID, label='playback')
        self._legend(ax, loc='upper right', ncol=4)

        # 2. link margin in contact
        ax = axes[1]
        self._style(ax, 'Link margin (shaded: station in view)', 'dB')
        ax.plot(tm, r.link_margin_db_hist, color=RT, linewidth=1.0)
        ax.axhline(MARGIN_REQ_DB, color=LIMIT, linewidth=0.8, linestyle='--', label='3 dB (CDH-002)')
        ax.axhline(0.0, color=GRID, linewidth=0.8, linestyle=':', label='0 dB: 1 packet in 200 lost')
        self._legend(ax, loc='lower right', ncol=2)

        # 3. recorder
        ax = axes[2]
        self._style(ax, f"Recorder in use (capacity {s['capacity_bytes'] / 1024:.0f} KiB)", 'KiB')
        ax.plot(tm, r.recorder_hist / 1024.0, color=RT, linewidth=1.2)
        ax.set_ylim(bottom=0)
        ax.set_xlabel('Time (min)', color=TEXT, fontsize=7)
        for ax in axes:
            if contact.any():
                ax.fill_between(tm, 0, 1, where=contact, color=CONTACT, alpha=0.12, lw=0,
                                transform=ax.get_xaxis_transform())

    # ---- the data budget
    def _draw_budget(self, b):
        fig = self.fig
        fig.clear()
        self._note.config(text='Data budget: nadir pointing, no packet loss (flown runs show both)')
        fig.suptitle(textwrap.fill(b.summary(), 70), color=TEXT, fontsize=7)
        (rec, wait), (mar, con) = fig.subplots(2, 2)
        fig.subplots_adjust(hspace=0.45, wspace=0.35, left=0.12, right=0.97, top=0.86, bottom=0.09)
        th = b.t / 3600.0

        self._style(rec, f'Recorder: {b.capacity_bytes / 1024:.0f} KiB', 'KiB')
        rec.plot(th, b.fill / 1024.0, color=RT, linewidth=1.2)
        rec.axhline(b.capacity_bytes / 2048.0, color=LIMIT, linewidth=0.8, linestyle='--',
                    label='half the recorder (CDH-001)')
        rec.axhline(b.gap_bytes / 1024.0, color=GRID, linewidth=0.8, linestyle=':', label='longest gap\'s data')
        rec.set_xlabel('hours', color=TEXT, fontsize=6)
        self._legend(rec, loc='upper right')

        first = b.t <= b.t[-1] / 2.0
        self._style(wait, 'Wait to the ground', f'hours (MIS-006: {LATENCY_REQ_S / 3600:.0f})')
        wait.plot(th[first], b.latency_s[first] / 3600.0, color=RT, linewidth=1.0)
        wait.set_ylim(bottom=0)
        wait.set_xlabel('recorded at (hours)', color=TEXT, fontsize=6)

        self._style(mar, 'Margin at nadir pointing', 'dB')
        mar.plot(b.elevation, b.margin_db, '.', color=RT, markersize=2)
        mar.axhline(MARGIN_REQ_DB, color=LIMIT, linewidth=0.8, linestyle='--', label='3 dB (CDH-002)')
        mar.axvline(b.playback_min_elevation_deg, color=GRID, linewidth=0.8, linestyle=':', label='playback from')
        mar.set_xlabel('elevation (°)', color=TEXT, fontsize=6)
        self._legend(mar, loc='lower right')

        self._style(con, 'Contacts: highest elevation', '°')
        stations = sorted({c.station for c in b.contacts})
        for k, name in enumerate(stations):
            cs = [c for c in b.contacts if c.station == name]
            con.bar([c.aos / 3600.0 for c in cs], [c.max_elevation_deg for c in cs], width=0.25,
                    color=COMPONENTS[k % len(COMPONENTS)], label=name)
        con.axhline(b.playback_min_elevation_deg, color=GRID, linewidth=0.8, linestyle=':')
        con.set_xlabel('hours', color=TEXT, fontsize=6)
        self._legend(con, loc='upper right')
