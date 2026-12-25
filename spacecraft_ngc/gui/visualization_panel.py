"""
Main visualization panel — 3D attitude sphere + time-series plots.
Reference frame selector is embedded at the top.

Plot pages:
  • Attitude & Power       — pointing error, rate, magnetic torque, solar power
  • Sensors & Estimation   — what flight software believed vs truth, and when
                             each sensor was available
  • Actuators              — commanded vs delivered for every actuator channel
                             (SimResult.actuators()), wheel momentum
  • Disturbances           — each disturbance torque and the momentum it stores
  • Calibration            — the ground tools (ground/) fitted to this run's
                             telemetry, graded against the simulation's truth.
                             Computed when the page is first opened.
  • Modes & Operations     — system and ADCS modes, mission phases, pointing error
                             in each mode, battery and ground contacts, isolated
                             units; below it, the flight-software events and the
                             operations log, merged in time order.
"""

import tkinter as tk
from tkinter import ttk
import numpy as np
import matplotlib
matplotlib.use('TkAgg')
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

from ..simulation import SimResult
from ..analysis import AnalysisResult
from ..fsw.events import describe as describe_event
from ..fsw.messages import AdcsMode, FswEvent, SystemMode, Unit
from ..fsw.modes import ModeConfig
from ..consistency import chi2_band, consistency
from ..physics.disturbances import DISTURBANCES
from ..utils.quaternions import quat_rotate, quat_to_dcm
from . import design_page, frequency_page, lifetime_page, pointing_page
from .telemetry_page import TelemetryPage
from .trending_page import TrendsPage
from .navigation_page import NavigationPage
from .drill_page import DrillPage
from ..utils.frames import eci_to_lvlh_dcm, sun_vector_eci, heliocentric_dcm

BG    = '#1e1e2e'
BG2   = '#2a2a3e'
ACCENT= '#89b4fa'
TEXT  = '#cdd6f4'
GREEN = '#a6e3a1'
RED   = '#f38ba8'
YELLOW= '#f9e2af'
ORANGE= '#fab387'
PURPLE= '#cba6f7'


FRAME_OPTIONS = ['ECI (J2000)', 'LVLH', 'Body', 'Heliocentric']


def _source_color(label: str):
    """Shade the knowledge error by where the attitude came from; None = not shaded (truth)."""
    if 'truth' in label:
        return None
    if 'star' in label:
        return GREEN
    if 'dead reckoning' in label or 'gyro' in label:
        return RED
    if 'magnetometer' in label:
        return ORANGE
    return YELLOW                       # sun sensor, TRIAD, QUEST


def _polar_scale(K: np.ndarray) -> np.ndarray:
    """Scale-factor errors of a gyro matrix: the diagonal of the symmetric factor of K = R·P, minus 1."""
    _, s, Vt = np.linalg.svd(K)
    return np.diag(Vt.T @ np.diag(s) @ Vt) - 1.0



# The plot pages, grouped: Flight (the physics of a run), Operations (modes, telemetry and the
# ground's view), Analysis (the design tools)
PAGE_GROUPS = (('Flight', ('Attitude & Power', 'Sensors & Estimation', 'Navigation', 'Actuators', 'Disturbances',
                            'Calibration')),
               ('Operations', ('Modes & Operations', 'Telemetry', 'Trends', 'Drill')),
               ('Analysis', ('Frequency Response', 'Pointing Budget', 'Design', 'Lifetime')))

class VisualizationPanel(ttk.Frame):
    """
    Center panel containing:
      • Reference frame selector (top)
      • 3D attitude sphere (left)
      • Time-series plots (right / bottom)
    """

    def __init__(self, parent, **kwargs):
        super().__init__(parent, **kwargs)
        self._result: SimResult = None
        self._bands = {}
        self._nees = None          # analysis/monte_carlo.EnsembleNees of the last campaign
        self._frame_var = tk.StringVar(value='ECI (J2000)')
        self._playback_idx = 0
        self._playing = False
        self._after_id = None
        self.on_upload_calibration = None    # set by the app: receives a SensorCalibration
        self._cal_fits = None                # (mag, gyro, hardware seed) of the shown fit

        self._build_ui()

    # ------------------------------------------------------------------
    # UI layout
    # ------------------------------------------------------------------

    def _build_ui(self):
        # ---- Frame selector row ----
        fsel_frame = ttk.Frame(self)
        fsel_frame.pack(fill='x', padx=4, pady=(4, 2))

        ttk.Label(fsel_frame, text="Reference Frame:", font=('Helvetica', 10, 'bold')
                  ).pack(side='left', padx=(0, 8))
        for opt in FRAME_OPTIONS:
            ttk.Radiobutton(fsel_frame, text=opt, variable=self._frame_var,
                            value=opt,
                            command=self._on_frame_change).pack(side='left', padx=4)

        ttk.Separator(self, orient='horizontal').pack(fill='x', pady=2)

        # ---- Main content: paned window ----
        pane = ttk.PanedWindow(self, orient='horizontal')
        pane.pack(fill='both', expand=True, padx=4, pady=4)
        self._pane = pane

        # Left: 3D attitude sphere
        left_frame = ttk.LabelFrame(pane, text="Attitude Sphere / Spacecraft View")
        pane.add(left_frame, weight=2)
        self._build_3d_view(left_frame)

        # Right: the plots, one page per figure, in three groups so every tab label fits
        right_frame = ttk.LabelFrame(pane, text="Time-Series Data")
        pane.add(right_frame, weight=3)
        self._plot_nb = ttk.Notebook(right_frame)
        self._plot_nb.pack(fill='both', expand=True)
        pages, self._group_of = {}, {}
        for group, names in PAGE_GROUPS:
            inner = ttk.Notebook(self._plot_nb)
            self._plot_nb.add(inner, text=group)
            for name in names:
                pages[name] = ttk.Frame(inner)
                inner.add(pages[name], text=name)
                self._group_of[str(pages[name])] = inner
            inner.bind('<<NotebookTabChanged>>', lambda e: self._maybe_update_calibration())
        self._build_plots(pages['Attitude & Power'])
        self._sensor_fig, self._sensor_canvas = self._figure(pages['Sensors & Estimation'])
        self._navigation = NavigationPage(pages['Navigation'], self._figure, self._style, self._legend)
        self._act_fig, self._act_canvas = self._figure(pages['Actuators'])
        self._dist_fig, self._dist_canvas = self._figure(pages['Disturbances'])
        bar = ttk.Frame(pages['Calibration'])
        bar.pack(side='top', fill='x')
        self._upload_btn = ttk.Button(bar, text='⇧ Upload calibration to flight software', state='disabled',
                                      command=self._upload_calibration)
        self._upload_btn.pack(side='left', padx=4, pady=2)
        self._upload_note = ttk.Label(bar, text='', font=('Helvetica', 8))
        self._upload_note.pack(side='left', padx=4)
        self._cal_fig, self._cal_canvas = self._figure(pages['Calibration'])
        self._cal_page, self._cal_stale = pages['Calibration'], False
        self._build_ops_page(pages['Modes & Operations'])
        self._telemetry = TelemetryPage(pages['Telemetry'], self._figure, self._style, self._legend)
        self._trends = TrendsPage(pages['Trends'], self._figure, self._style, self._legend)
        self._drill = DrillPage(pages['Drill'], on_graded=self._end_drill)
        self.on_drill_graded = lambda grade: None      # the app sets this to report the score
        self._pages = pages
        self._drill_result = None       # the AnalysisResult of an open drill
        self._freq_fig, self._freq_canvas = self._figure(pages['Frequency Response'])
        self._freq_page = pages['Frequency Response']
        self._budget_fig, self._budget_canvas = self._figure(pages['Pointing Budget'])
        self._budget_page = pages['Pointing Budget']
        self._design_fig, self._design_canvas = self._figure(pages['Design'])
        self._design_page = pages['Design']
        self._life_fig, self._life_canvas = self._figure(pages['Lifetime'])
        self._life_page = pages['Lifetime']
        self._plot_nb.bind('<<NotebookTabChanged>>', lambda e: self._maybe_update_calibration())

        # ---- Playback controls ----
        ctrl_frame = ttk.Frame(self)
        ctrl_frame.pack(fill='x', padx=4, pady=(2, 4))

        self._play_btn = ttk.Button(ctrl_frame, text="▶ Play", width=8,
                                     command=self._toggle_play)
        self._play_btn.pack(side='left', padx=2)
        ttk.Button(ctrl_frame, text="⏮ Reset", width=8,
                   command=self._reset_playback).pack(side='left', padx=2)

        self._time_label = ttk.Label(ctrl_frame, text="t = 0.0 s", width=14)
        self._time_label.pack(side='left', padx=8)

        self._slider_var = tk.IntVar(value=0)
        self._slider = ttk.Scale(ctrl_frame, from_=0, to=100,
                                  variable=self._slider_var, orient='horizontal',
                                  command=self._on_slider)
        self._slider.pack(side='left', fill='x', expand=True, padx=4)

    def place_sash(self):
        """The 3D view on a third of the panel, the plots on the rest (called once sized)."""
        width = self._pane.winfo_width()
        if width > 100:
            self._pane.sashpos(0, int(0.32 * width))

    def _show_page(self, page):
        """Bring one plot page to the front: its group, then its tab."""
        inner = self._group_of[str(page)]
        self._plot_nb.select(inner)
        inner.select(page)

    def _page_showing(self, page) -> bool:
        inner = self._group_of[str(page)]
        return self._plot_nb.select() == str(inner) and inner.select() == str(page)

    # ------------------------------------------------------------------
    # 3D attitude sphere
    # ------------------------------------------------------------------

    def _build_3d_view(self, parent):
        self._3d_fig = Figure(figsize=(4.0, 3.8), dpi=80, facecolor=BG)
        self._3d_ax  = self._3d_fig.add_subplot(111, projection='3d', facecolor=BG)
        self._draw_attitude_sphere(None, 0)

        self._3d_canvas = FigureCanvasTkAgg(self._3d_fig, master=parent)
        self._3d_canvas.get_tk_widget().pack(fill='both', expand=True)

    def _draw_attitude_sphere(self, result: SimResult, idx: int):
        ax = self._3d_ax
        ax.clear()
        ax.set_facecolor(BG)

        # ---- Draw reference sphere ----
        u = np.linspace(0, 2*np.pi, 30)
        v = np.linspace(0, np.pi, 20)
        xs = np.outer(np.cos(u), np.sin(v))
        ys = np.outer(np.sin(u), np.sin(v))
        zs = np.outer(np.ones_like(u), np.cos(v))
        ax.plot_surface(xs, ys, zs, alpha=0.07, color=ACCENT, linewidth=0)

        frame = self._frame_var.get()

        if result is None or len(result.t) == 0:
            self._draw_default_axes(ax, frame)
        else:
            self._draw_state_at(ax, result, idx, frame)

        # Style
        ax.set_xlim(-1.4, 1.4); ax.set_ylim(-1.4, 1.4); ax.set_zlim(-1.4, 1.4)
        ax.set_box_aspect([1, 1, 1])
        for pane in [ax.xaxis.pane, ax.yaxis.pane, ax.zaxis.pane]:
            pane.fill = False
            pane.set_edgecolor('#444466')
        ax.tick_params(colors='#666688', labelsize=6)
        ax.set_title(f"Frame: {frame}", color=TEXT, fontsize=9, pad=2)

        self._3d_canvas.draw() if hasattr(self, '_3d_canvas') else None

    def _draw_default_axes(self, ax, frame: str):
        """Draw frame axes when no simulation data is available."""
        colors = [RED, GREEN, ACCENT]
        labels = {
            'ECI (J2000)': ['+X (vernal eq.)', '+Y', '+Z (N. Pole)'],
            'LVLH':        ['+X (velocity)', '+Y (orbit-)', '+Z (nadir)'],
            'Body':        ['+X body', '+Y body', '+Z body'],
            'Heliocentric':['+X (→Sun)', '+Y', '+Z (ecl. N)'],
        }.get(frame, ['+X', '+Y', '+Z'])

        for i, (axis, color, label) in enumerate(zip(np.eye(3), colors, labels)):
            ax.quiver(0, 0, 0, axis[0], axis[1], axis[2],
                      color=color, linewidth=2, arrow_length_ratio=0.15, label=label)
        ax.legend(loc='upper left', fontsize=7, framealpha=0.3,
                  labelcolor=TEXT, facecolor=BG2)

    def _draw_state_at(self, ax, result: SimResult, idx: int, frame: str):
        """Draw spacecraft body axes and key vectors at time step idx."""
        idx = min(idx, len(result.t) - 1)
        t     = result.t[idx]
        r_eci = result.r_eci[idx]
        v_eci = result.v_eci[idx]
        q     = result.q_hist[idx]
        omega = result.omega_hist[idx]

        # Body frame axes in ECI
        R_body_to_eci = quat_to_dcm(q)
        x_b = R_body_to_eci[:, 0]
        y_b = R_body_to_eci[:, 1]
        z_b = R_body_to_eci[:, 2]

        # Build transform to display frame
        if frame == 'ECI (J2000)':
            T = np.eye(3)
        elif frame == 'LVLH':
            T = eci_to_lvlh_dcm(r_eci, v_eci)
        elif frame == 'Body':
            T = R_body_to_eci.T   # ECI → body
        elif frame == 'Heliocentric':
            T = heliocentric_dcm(t, result.epoch_jd)
        else:
            T = np.eye(3)

        # Transform body axes into display frame
        def tf(v):  return T @ v

        # Draw orbit trace (last few steps)
        n_trace = min(idx + 1, 50)
        r_trace = result.r_eci[max(0, idx-n_trace):idx+1]
        scale = 1.0 / np.linalg.norm(r_eci)
        r_norm = r_trace * scale
        r_norm_disp = (T @ r_norm.T).T
        if len(r_norm_disp) > 1:
            ax.plot(r_norm_disp[:, 0], r_norm_disp[:, 1], r_norm_disp[:, 2],
                    color=PURPLE, alpha=0.4, linewidth=1, label='Orbit trace')

        # Spacecraft position (unit sphere)
        r_disp = tf(r_eci * scale)
        ax.scatter(*r_disp, color=YELLOW, s=40, zorder=5)

        # Body frame axes
        L = 0.4
        origin = r_disp
        for axis, color, label in zip([x_b, y_b, z_b], [RED, GREEN, ACCENT],
                                       ['+X body', '+Y body', '+Z body']):
            v_disp = tf(axis) * L
            ax.quiver(*origin, *v_disp, color=color, linewidth=2,
                      arrow_length_ratio=0.15, label=label)

        # What flight software believes: estimated body axes, thin
        if len(result.q_est_hist) > idx:
            R_est = quat_to_dcm(result.q_est_hist[idx])
            for k, color in enumerate([RED, GREEN, ACCENT]):
                ax.quiver(*origin, *(tf(R_est[:, k]) * L * 1.15), color=color, linewidth=0.8,
                          alpha=0.6, arrow_length_ratio=0.1,
                          label='Estimated axes' if k == 0 else None)

        # Sun vector
        s_eci = sun_vector_eci(t, result.epoch_jd)
        s_disp = tf(s_eci)
        ax.quiver(0, 0, 0, *s_disp, color=YELLOW, linewidth=1.5,
                  arrow_length_ratio=0.12, linestyle='--', label='Sun')

        # Nadir vector (toward Earth)
        nadir_disp = tf(-r_eci * scale)
        ax.quiver(*r_disp, *nadir_disp * 0.3, color=ORANGE, linewidth=1,
                  arrow_length_ratio=0.15, label='Nadir')

        # Earth at origin
        ax.scatter(0, 0, 0, color=ACCENT, s=120, marker='o', zorder=6, label='Earth')

        ax.legend(loc='upper left', fontsize=6, framealpha=0.3,
                  labelcolor=TEXT, facecolor=BG2, ncol=2)

    # ------------------------------------------------------------------
    # Time-series plots
    # ------------------------------------------------------------------

    def _build_plots(self, parent):
        self._plot_fig = Figure(figsize=(5.5, 4.0), dpi=80, facecolor=BG)
        self._plot_fig.subplots_adjust(hspace=0.45, left=0.12, right=0.97,
                                        top=0.95, bottom=0.08)

        ax_names = ['Attitude Error (°)', 'Angular Rate (rad/s)',
                    'Control Torque (µN·m)', 'Solar Power (fraction)']
        self._axes = {}
        positions  = [(2, 2, 1), (2, 2, 2), (2, 2, 3), (2, 2, 4)]
        for name, pos in zip(ax_names, positions):
            ax = self._plot_fig.add_subplot(*pos)
            ax.set_facecolor(BG2)
            ax.set_title(name, color=TEXT, fontsize=8, pad=3)
            ax.tick_params(colors='#888899', labelsize=7)
            for spine in ax.spines.values():
                spine.set_edgecolor('#444466')
            ax.grid(True, color='#333355', linewidth=0.5, alpha=0.7)
            self._axes[name] = ax

        self._plot_canvas = FigureCanvasTkAgg(self._plot_fig, master=parent)
        self._plot_canvas.get_tk_widget().pack(fill='both', expand=True)

    @staticmethod
    def _figure(parent):
        fig = Figure(figsize=(5.5, 4.0), dpi=80, facecolor=BG)
        canvas = FigureCanvasTkAgg(fig, master=parent)
        canvas.get_tk_widget().pack(fill='both', expand=True)
        return fig, canvas

    @staticmethod
    def _style(ax, title, ylabel):
        ax.set_facecolor(BG2)
        ax.set_title(title, color=TEXT, fontsize=8, pad=3)
        ax.tick_params(colors='#888899', labelsize=7)
        for spine in ax.spines.values():
            spine.set_edgecolor('#444466')
        ax.grid(True, color='#333355', linewidth=0.5, alpha=0.7)
        ax.set_ylabel(ylabel, color=TEXT, fontsize=7)

    @staticmethod
    def _legend(ax, **kw):
        if ax.get_legend_handles_labels()[0]:
            ax.legend(fontsize=6, labelcolor=TEXT, facecolor=BG2, framealpha=0.4, **kw)

    def _update_sensor_plots(self, result: SimResult):
        """Knowledge error by source, gyro error vs its true bias, sensor availability."""
        fig = self._sensor_fig
        fig.clear()
        t = result.t / 60.0
        check = consistency(result)
        axes = fig.subplots(4 if check else 3, 1, sharex=True)
        fig.subplots_adjust(hspace=0.5 if check else 0.4, left=0.19, right=0.97, top=0.95, bottom=0.08)

        ax = axes[0]
        self._style(ax, 'Attitude knowledge error (estimate vs truth)', 'deg')
        ax.plot(t, result.knowledge_error_deg, color=PURPLE, linewidth=1.2, label='error')
        sources = np.array(result.q_source_hist)
        for src in dict.fromkeys(result.q_source_hist):      # in order of first use
            color = _source_color(src)
            if color:
                ax.fill_between(t, 0, 1, where=sources == src, transform=ax.get_xaxis_transform(),
                                color=color, alpha=0.12, label=src if src.startswith('MEKF') else f'from {src}')
        ax.set_yscale('symlog', linthresh=0.01)
        peak = float(np.max(result.knowledge_error_deg)) if len(result.t) else 1.0
        ax.set_ylim(0, 10 ** (np.ceil(np.log10(max(peak, 0.01))) + 1.5))   # headroom for the legend
        self._legend(ax, ncol=3, loc='upper right')

        ax = axes[1]
        self._style(ax, 'Rate used by flight software − true rate', 'deg/s')
        err = np.degrees(result.omega_est_hist - result.omega_hist)
        for k, (c, name) in enumerate(zip([RED, GREEN, ACCENT], 'xyz')):
            ax.plot(t, err[:, k], color=c, linewidth=0.6, alpha=0.7, label=f'ω{name} error')
        bias = next((v for key, v in result.sensor_hist.items() if key.endswith('.gyro_bias')), None)
        if bias is not None and any(s != 'truth' for s in result.omega_source_hist):
            for k, c in enumerate([RED, GREEN, ACCENT]):
                ax.plot(t, np.degrees(bias[:, k]), color=c, linewidth=1.6, linestyle='--',
                        label='true gyro bias' if k == 0 else None)
        if np.any(result.bias_est_hist):
            for k, c in enumerate([RED, GREEN, ACCENT]):
                ax.plot(t, np.degrees(result.bias_est_hist[:, k]), color=c, linewidth=1.0, linestyle=':',
                        label='estimated bias (removed)' if k == 0 else None)
        self._legend(ax, ncol=4, loc='upper right')

        if check:
            ax = axes[2]
            lo, hi = chi2_band(3)
            self._style(ax, f'Is the filter honest?  Attitude NEES: mean {check.mean_attitude:.2f} for 3 dof '
                            f'({check.verdict().split(":")[0]})', 'NEES')
            tc = check.t / 60.0
            ax.fill_between(tc, lo, hi, color=GREEN, alpha=0.15, label='95% band if consistent')
            ax.semilogy(tc, np.maximum(check.nees_attitude, 1e-3), color=PURPLE, linewidth=0.6, label='NEES')
            ax.axhline(3.0, color=TEXT, linewidth=0.8, linestyle='--', label='expected mean (3)')
            e = self._nees
            if e is not None:
                # The mean of N runs' NEES: N·mean ~ χ²(3N), so its band is much narrower than one run's
                te = e.t / 60.0
                ax.fill_between(te, e.lo, e.hi, color=YELLOW, alpha=0.25,
                                label=f'95% band for the mean of {e.n_runs} runs')
                ax.plot(te, e.anees, color=YELLOW, linewidth=1.0,
                        label=f'Monte Carlo mean NEES ({e.in_band * 100:.0f}% in band)')
            self._legend(ax, ncol=3, loc='upper right')

        ax = axes[-1]
        self._style(ax, 'Sensor availability (gaps = no valid reading)', '')
        names = [k[:-len('.valid')] for k in result.sensor_hist if k.endswith('.valid')]
        for i, name in enumerate(names):
            valid = result.sensor_hist[f'{name}.valid']
            ax.fill_between(t, i + 0.1, i + 0.9, where=valid, color=ACCENT, alpha=0.7, step='post')
        ax.set_yticks([i + 0.5 for i in range(len(names))], names, fontsize=6)
        ax.set_ylim(0, max(1, len(names)))
        ax.fill_between(t, 0, 1, where=result.eclipse_hist, transform=ax.get_xaxis_transform(),
                        color='#334466', alpha=0.4, label='eclipse')
        self._legend(ax, loc='upper right')
        ax.set_xlabel('Time (min)', color=TEXT, fontsize=7)
        self._sensor_canvas.draw()

    def _update_actuator_plots(self, result: SimResult):
        """One panel per actuator channel (requested dashed, delivered solid), then wheel momentum."""
        fig = self._act_fig
        fig.clear()
        t = result.t / 60.0
        traces = result.actuators()
        n_panels = len(traces) + (1 if result.h_wheels_hist.shape[1] else 0)
        axes = np.atleast_1d(fig.subplots(n_panels, 1, sharex=True))
        fig.subplots_adjust(hspace=0.4, left=0.19, right=0.97, top=0.95, bottom=0.09)
        for ax, tr in zip(axes, traces):
            self._style(ax, f'{tr.name}: commanded vs delivered', tr.unit)
            for k, (c, name) in enumerate(zip([RED, GREEN, ACCENT], 'xyz')):
                ax.plot(t, tr.requested[:, k], color=c, linewidth=0.8, linestyle='--', alpha=0.8,
                        label=f'{name} commanded')
                ax.plot(t, tr.delivered[:, k], color=c, linewidth=1.2, label=f'{name} delivered')
            self._legend(ax, ncol=3, loc='upper right')
        if result.h_wheels_hist.shape[1]:
            ax = axes[-1]
            self._style(ax, 'Wheel momentum (saturates at ±h_max)', 'N·m·s')
            colors = [RED, GREEN, ACCENT, YELLOW, ORANGE, PURPLE]
            for k in range(result.h_wheels_hist.shape[1]):
                ax.plot(t, result.h_wheels_hist[:, k], color=colors[k % len(colors)], linewidth=1.2,
                        label=f'wheel {k + 1}')
            self._legend(ax, ncol=3, loc='upper right')
        axes[-1].set_xlabel('Time (min)', color=TEXT, fontsize=7)
        self._act_canvas.draw()

    def _update_disturbance_plots(self, result: SimResult):
        """Each disturbance torque's size, and the momentum it has stored (inertial frame)."""
        fig = self._dist_fig
        fig.clear()
        if not result.disturbance_hist:
            fig.text(0.5, 0.5, 'No disturbance torques in this run\n(Orbit tab → Disturbance Torques)',
                     ha='center', va='center', color=TEXT, fontsize=9)
            self._dist_canvas.draw()
            return
        t = result.t / 60.0
        axes = fig.subplots(2, 1, sharex=True)
        fig.subplots_adjust(hspace=0.4, left=0.19, right=0.97, top=0.95, bottom=0.09)
        colors = [RED, GREEN, ACCENT, YELLOW, ORANGE, PURPLE]
        labels = {d.key: d.label for d in DISTURBANCES}
        self._style(axes[0], 'Disturbance torque magnitude', 'N·m')
        self._style(axes[1], 'Momentum stored, |∫τ dt| in inertial axes', 'N·m·s')
        for (key, tau), c in zip(result.disturbance_hist.items(), colors):
            label = labels.get(key, key)
            axes[0].semilogy(t, np.maximum(np.linalg.norm(tau, axis=1), 1e-12), color=c, linewidth=1.0,
                             label=label)
            tau_inertial = np.array([quat_rotate(q, x) for q, x in zip(result.q_hist, tau)])
            dt = np.diff(result.t, prepend=result.t[0])[:, None]
            H = np.cumsum(0.5 * (tau_inertial + np.vstack([tau_inertial[:1], tau_inertial[:-1]])) * dt, axis=0)
            axes[1].plot(t, np.linalg.norm(H, axis=1), color=c, linewidth=1.2, label=label)
        lo, hi = (np.log10(f(np.concatenate([np.linalg.norm(v, axis=1) for v in result.disturbance_hist.values()])))
                  for f in (lambda x: max(x.min(), 1e-12), np.max))
        axes[0].set_ylim(10 ** (np.floor(lo) - 1), 10 ** np.ceil(hi))   # whole decades, a spare one for the legend
        axes[0].yaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
        self._legend(axes[0], ncol=2, loc='lower right')
        self._legend(axes[1], loc='upper left')
        axes[-1].set_xlabel('Time (min)', color=TEXT, fontsize=7)
        self._dist_canvas.draw()

    # ------------------------------------------------------------------
    # Modes & Operations page
    # ------------------------------------------------------------------

    def _build_ops_page(self, page):
        pane = ttk.PanedWindow(page, orient='vertical')
        pane.pack(fill='both', expand=True)
        top, bottom = ttk.Frame(pane), ttk.Frame(pane)
        pane.add(top, weight=3)
        pane.add(bottom, weight=1)
        self._ops_fig, self._ops_canvas = self._figure(top)
        self._ops_log = tk.Text(bottom, height=8, bg=BG2, fg=TEXT, font=('Courier', 8), wrap='none')
        scroll = ttk.Scrollbar(bottom, orient='vertical', command=self._ops_log.yview)
        self._ops_log.configure(yscrollcommand=scroll.set)
        scroll.pack(side='right', fill='y')
        self._ops_log.pack(fill='both', expand=True)
        self._ops_log.tag_configure('fsw', foreground=ACCENT)
        self._ops_log.tag_configure('fault', foreground=RED)
        self._ops_log.tag_configure('ground', foreground=GREEN)

    def _update_ops_page(self, result: SimResult):
        fig = self._ops_fig
        fig.clear()
        self._ops_log.config(state='normal')
        self._ops_log.delete('1.0', 'end')
        if not result.modes_enabled:
            fig.text(0.5, 0.5, 'Direct run: one control law, no mode manager.\n'
                               '(Sim Config → Mission → fly mission phases)', ha='center', va='center',
                     color=TEXT, fontsize=9)
            self._ops_canvas.draw()
            self._ops_log.config(state='disabled')
            return
        m = result.modes or ModeConfig()
        t = result.t / 60.0
        axes = fig.subplots(4, 1, sharex=True, gridspec_kw={'height_ratios': [1.3, 1, 1, 0.8]})
        fig.subplots_adjust(hspace=0.35, left=0.17, right=0.97, top=0.95, bottom=0.08)

        # 1. modes: ADCS mode as a step trace, system mode as background bands
        ax = axes[0]
        self._style(ax, 'Modes (band: system mode)', '')
        band = {SystemMode.SAFE: RED, SystemMode.COMMISSIONING: YELLOW, SystemMode.NOMINAL: GREEN}
        sm = result.system_mode_hist
        edges = np.flatnonzero(np.diff(sm)) + 1
        for i0, i1 in zip(np.r_[0, edges], np.r_[edges, len(sm)]):
            ax.axvspan(t[i0], t[min(i1, len(t) - 1)], color=band[SystemMode(sm[i0])], alpha=0.12, lw=0)
        ax.step(t, result.adcs_mode_hist, where='post', color=ACCENT, linewidth=1.2)
        used = sorted(set(int(x) for x in result.adcs_mode_hist))
        ax.set_yticks(used)
        ax.set_yticklabels([AdcsMode(x).name for x in used], fontsize=6)
        on = result.payload_on_hist
        if on.any():
            ax.plot(t[on], result.adcs_mode_hist[on], '|', color=ORANGE, markersize=8, label='payload on')
            self._legend(ax, loc='lower right')
        for s in SystemMode:
            ax.plot([], [], color=band[s], alpha=0.4, linewidth=6, label=s.name)
        self._legend(ax, loc='upper right', ncol=4)

        # 2. pointing error in the mode flown (NaN where the mode points nowhere)
        ax = axes[1]
        self._style(ax, 'Pointing error in mode: reference, or array to Sun in sun-safe', 'deg')
        err = np.where(result.angle_error_hist > 0, result.angle_error_hist, np.nan)
        ax.semilogy(t, err, color=RED, linewidth=1.0, label='true')
        ax.axhline(0.1, color=YELLOW, linewidth=0.8, linestyle='--', label='0.1° (ADCS-002)')
        ax.axhline(30.0, color=ORANGE, linewidth=0.8, linestyle='--', label='30° (ADCS-008)')
        self._legend(ax, loc='upper right', ncol=3)

        # 3. battery, with the mode thresholds and ground contacts
        ax = axes[2]
        self._style(ax, 'Battery state of charge (shaded: ground contact)', 'SOC')
        band = self._bands.get('soc')
        if band is not None and len(band.t) == len(t):
            ax.fill_between(band.t / 60.0, band.lo, band.hi, color=YELLOW, alpha=0.25, lw=0, label='runs 5-95%')
        ax.plot(t, result.soc_hist, color=YELLOW, linewidth=1.3)
        for level, label, c in ((m.soc_safe, 'safe', RED), (m.soc_charge, 'sun-point', ORANGE),
                                (m.soc_resume, 'resume', GREEN)):
            ax.axhline(level, color=c, linewidth=0.7, linestyle=':', label=f'{label} {level:.0%}')
        contact = np.array([bool(c) for c in result.contact_hist])
        if contact.any():
            ax.fill_between(t, 0, 1, where=contact, color=GREEN, alpha=0.15, lw=0)
        ax.set_ylim(0, 1.02)
        self._legend(ax, loc='lower right', ncol=3)

        # 4. isolated units
        ax = axes[3]
        self._style(ax, 'Units isolated by FDIR', '')
        failed = result.unit_failed_hist
        rows = [u for u in range(failed.shape[1]) if failed[:, u].any()]
        for k, u in enumerate(rows):
            ax.fill_between(t, k - 0.35, k + 0.35, where=failed[:, u], color=RED, alpha=0.7, lw=0)
        ax.set_yticks(range(len(rows)))
        ax.set_yticklabels([Unit(u).name for u in rows], fontsize=6)
        ax.set_ylim(-0.6, max(len(rows), 1) - 0.4)
        if not rows:
            ax.text(0.5, 0.5, 'none', transform=ax.transAxes, ha='center', va='center', color=TEXT, fontsize=8)
        axes[-1].set_xlabel('Time (min)', color=TEXT, fontsize=7)

        # mission phases on every panel, from the phase in force at each sample (✗: overran its cap)
        ph = result.phase_hist
        overran = {n for n, _, _, done in result.phases if not done}
        for i in np.r_[0, np.flatnonzero(np.diff(ph)) + 1] if len(ph) else []:
            if ph[i] <= 0:
                continue
            for a in axes:
                a.axvline(t[i], color=PURPLE, linewidth=0.7, alpha=0.8)
            axes[0].text(t[i], 1.02, f' P{ph[i]}' + (' ✗' if ph[i] in overran else ''), color=PURPLE,
                         fontsize=7, transform=axes[0].get_xaxis_transform())
        self._ops_canvas.draw()

        # the log: flight-software events (blue, faults red) and the ground (green), in time order
        lines = []
        for t_, k, a, d in result.events:
            if k != FswEvent.NONE:
                text, fault = describe_event(k, a, d)
                lines.append((float(t_), text, 'fault' if fault else 'fsw'))
        lines += [(float(t_), f'GROUND  {text}', 'ground') for t_, text in result.ops_log]
        for t_, text, tag in sorted(lines, key=lambda x: x[0]):
            self._ops_log.insert('end', f'{t_:9.0f} s  {text}\n', tag)
        self._ops_log.config(state='disabled')

    def _maybe_update_calibration(self):
        """Fit the ground calibration only when its page is showing: it evaluates IGRF at every sample."""
        if self._cal_stale and self._result is not None and \
                self._page_showing(self._cal_page):
            self._cal_stale = False
            self._update_calibration_plots(self._result)

    def _update_calibration_plots(self, result: SimResult):
        """Ground calibration fitted on the first 60% of the run, graded against truth on the rest."""
        from ..ground import downlink
        from ..ground.gyro import calibrate_gyro
        from ..ground.magnetometer import calibrate_magnetometer
        fig = self._cal_fig
        fig.clear()
        self._cal_fits = None
        self._upload_btn.config(state='disabled')
        self._upload_note.config(text='')
        d = downlink(result)
        n = len(result.t)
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
            fig.text(0.5, 0.5, 'Nothing to calibrate in this run:\n' + '\n'.join(notes) +
                     "\n\nTry the scenario 'Calibration pass: maneuver for ground calibration'.",
                     ha='center', va='center', color=TEXT, fontsize=9)
            self._cal_canvas.draw()
            return

        t = result.t / 60.0
        axes = fig.subplots(3, 1, gridspec_kw={'height_ratios': [2, 2, 1.4]})
        fig.subplots_adjust(hspace=0.5, left=0.17, right=0.97, top=0.95, bottom=0.04)
        held_out = t[~fit][0] if (~fit).any() else t[-1]
        lines = ['Fit on the first 60% of the telemetry,', 'graded on the rest against simulation truth.']
        sigma3 = lambda x: float(np.nanpercentile(x[~fit], 99.73))

        ax = axes[0]
        self._style(ax, 'Magnetometer error vs true field', 'nT')
        if mag is not None:
            raw = np.linalg.norm(d.mag_B - result.B_body_hist, axis=1) * 1e9
            cal = np.linalg.norm(mag.apply(d.mag_B) - result.B_body_hist, axis=1) * 1e9
            ax.semilogy(t, raw, color=RED, linewidth=0.8, label='as measured')
            ax.semilogy(t, cal, color=GREEN, linewidth=0.8, label='calibrated')
            name = next(k for k, v in result.sensor_kinds.items() if v == 'magnetometer')
            true_b = result.sensor_errors[name]['mag_hard_iron'] * 1e9
            lines.append(f'Magnetometer 3σ: {sigma3(raw):.0f} → {sigma3(cal):.0f} nT (ADCS-011 ≤ 300)')
            lines.append(f'    hard iron fit {np.round(mag.b * 1e9).astype(int)} nT')
            lines.append(f'    hard iron true {np.round(true_b).astype(int)} nT')
            if not mag.aligned:
                lines.append('    no star-tracker attitude: axis rotation not fitted')
        ax.axvline(held_out, color=TEXT, linewidth=0.8, linestyle='--', label='fit | graded')
        self._legend(ax, ncol=3, loc='upper right')

        ax = axes[1]
        self._style(ax, 'Gyro rate error vs true rate', 'deg/s')
        if gyro is not None:
            raw = np.degrees(np.linalg.norm(d.gyro - result.omega_hist, axis=1))
            cal = np.degrees(np.linalg.norm(gyro.apply(d.gyro) - result.omega_hist, axis=1))
            ax.semilogy(t, raw, color=RED, linewidth=0.6, label='as measured')
            ax.semilogy(t, cal, color=GREEN, linewidth=0.6, label='calibrated (pass-average bias removed)')
            name = next(k for k, v in result.sensor_kinds.items() if v == 'imu')
            K_true = result.sensor_errors[name]['gyro_K']
            sf_fit, sf_true = gyro.decompose()[1], _polar_scale(K_true)
            lines.append(f'Gyro worst K element: {np.abs(K_true - np.eye(3)).max() * 100:.2f}% → '
                         f'{np.abs(gyro.K - K_true).max() * 100:.3f}% (ADCS-012 ≤ 0.1%)')
            lines.append(f'    {gyro.n_pairs} star-tracker rate pairs, {np.degrees(gyro.rate_rms):.2f} °/s RMS')
            lines.append(f'    scale factors fit {np.round(sf_fit * 100, 2)} %')
            lines.append(f'    scale factors true {np.round(sf_true * 100, 2)} %')
        ax.axvline(held_out, color=TEXT, linewidth=0.8, linestyle='--')
        ax.set_xlabel('Time (min)', color=TEXT, fontsize=7)
        self._legend(ax, ncol=3, loc='upper right')

        axes[2].axis('off')
        for ax in axes[:2]:
            lo, hi = ax.get_ylim()
            ax.set_ylim(lo, hi * 30)                          # a spare decade and a half for the legend
        axes[2].text(-0.12, 1.0, '\n'.join(lines + notes), va='top', ha='left', color=TEXT, fontsize=6.5,
                     linespacing=1.4, transform=axes[2].transAxes)
        self._cal_canvas.draw()
        self._cal_fits = (mag, gyro, result.hardware_seed)
        if result.hardware_seed is None:
            self._upload_note.config(text='This run flew a new unit (Sensors tab: hardware unit blank): '
                                          'its errors will not repeat, so there is nothing to upload.')
        else:
            self._upload_btn.config(state='normal')
            self._upload_note.config(text=f'Fitted on hardware unit {result.hardware_seed}.')

    def _upload_calibration(self):
        """Hand the shown fit to the control panel: every later run's flight software applies it."""
        from ..fsw.calibration import SensorCalibration
        mag, gyro, unit = self._cal_fits
        parts = ' and '.join(p for p, fit in (('magnetometer', mag), ('gyro', gyro)) if fit is not None)
        cal = SensorCalibration.from_fits(mag, gyro, f'{parts} fit on hardware unit {unit}')
        if self.on_upload_calibration is not None:
            self.on_upload_calibration(cal)
        self._upload_note.config(text=f'Uploaded: {cal.source}.  Later runs apply it (Sensors tab).')

    def _update_plots(self, result: SimResult, bands: dict):
        """Update all time-series plots from simulation result."""
        t = result.t / 60.0   # convert to minutes for display

        ax_err = self._axes['Attitude Error (°)']
        ax_om  = self._axes['Angular Rate (rad/s)']
        ax_tau = self._axes['Control Torque (µN·m)']
        ax_pwr = self._axes['Solar Power (fraction)']

        for ax in [ax_err, ax_om, ax_tau, ax_pwr]:
            ax.clear()
            ax.set_facecolor(BG2)
            ax.tick_params(colors='#888899', labelsize=7)
            for spine in ax.spines.values():
                spine.set_edgecolor('#444466')
            ax.grid(True, color='#333355', linewidth=0.5, alpha=0.7)
            ax.set_xlabel('Time (min)', color=TEXT, fontsize=7)

        # Spread across runs (e.g. Monte Carlo), drawn behind the nominal trace
        band_axes = {'angle_error': (ax_err, ACCENT),
                     'omega':       (ax_om,  GREEN),
                     'power':       (ax_pwr, YELLOW)}
        for key, band in bands.items():
            if key not in band_axes:          # drawn on another page (e.g. 'soc' on Mission)
                continue
            ax, color = band_axes[key]
            ax.fill_between(band.t / 60.0, band.lo, band.hi, alpha=0.3,
                            color=color, label='5-95%')
            ax.plot(band.t / 60.0, band.med, color=color, linewidth=1.5,
                    label='Median')

        # Nominal run (on top)
        ax_err.plot(t, result.angle_error_hist, color=RED, linewidth=1.5,
                    label='Error (°)')
        ax_err.axhline(5.0, color=YELLOW, linewidth=0.8, linestyle='--',
                       label='5° threshold')
        ax_err.set_title('Attitude Error (°)', color=TEXT, fontsize=8, pad=3)
        ax_err.legend(fontsize=6, labelcolor=TEXT, facecolor=BG2, framealpha=0.4)
        ax_err.set_ylabel('deg', color=TEXT, fontsize=7)

        omega_mag = np.linalg.norm(result.omega_hist, axis=1)
        ax_om.plot(t, result.omega_hist[:, 0], color=RED,   linewidth=1, label='ωx')
        ax_om.plot(t, result.omega_hist[:, 1], color=GREEN, linewidth=1, label='ωy')
        ax_om.plot(t, result.omega_hist[:, 2], color=ACCENT,linewidth=1, label='ωz')
        ax_om.plot(t, omega_mag, color=YELLOW, linewidth=1.5, label='|ω|')
        ax_om.set_title('Angular Rate (rad/s)', color=TEXT, fontsize=8, pad=3)
        ax_om.legend(fontsize=6, labelcolor=TEXT, facecolor=BG2, framealpha=0.4, ncol=2)
        ax_om.set_ylabel('rad/s', color=TEXT, fontsize=7)

        tau = (result.tau_hist + result.wheel_tau_hist) * 1e6   # magnetic + wheel, µN·m
        ax_tau.plot(t, tau[:, 0], color=RED,   linewidth=1, label='τx')
        ax_tau.plot(t, tau[:, 1], color=GREEN, linewidth=1, label='τy')
        ax_tau.plot(t, tau[:, 2], color=ACCENT,linewidth=1, label='τz')
        ax_tau.set_title('Control Torque (µN·m)', color=TEXT, fontsize=8, pad=3)
        ax_tau.legend(fontsize=6, labelcolor=TEXT, facecolor=BG2, framealpha=0.4, ncol=2)
        ax_tau.set_ylabel('µN·m', color=TEXT, fontsize=7)

        ax_pwr.plot(t, result.power_hist, color=YELLOW, linewidth=1.5,
                    label='Power (fraction)')
        # Shade eclipse periods
        eclipse = result.eclipse_hist.astype(float)
        ax_pwr.fill_between(t, 0, 1, where=result.eclipse_hist,
                             color='#334466', alpha=0.5, label='Eclipse')
        ax_pwr.set_ylim(0, 1.05)
        ax_pwr.set_title('Solar Power (fraction)', color=TEXT, fontsize=8, pad=3)
        ax_pwr.legend(fontsize=6, labelcolor=TEXT, facecolor=BG2, framealpha=0.4)
        ax_pwr.set_ylabel('P/P_max', color=TEXT, fontsize=7)

        self._plot_canvas.draw()

    # ------------------------------------------------------------------
    # Public interface
    # ------------------------------------------------------------------

    # Pages the ground has during a drill: what came down the link, and the drill itself
    _GROUND_PAGES = ('Telemetry', 'Trends', 'Drill')

    def _show_truth(self, shown: bool):
        """Hide or restore every page built from truth, and the playback of the true attitude."""
        state = 'normal' if shown else 'hidden'
        for name, page in self._pages.items():
            if name not in self._GROUND_PAGES:
                self._group_of[str(page)].tab(page, state=state)
        for inner in set(self._group_of.values()):
            if not any(name in self._GROUND_PAGES and self._group_of[str(p)] is inner
                       for name, p in self._pages.items()):
                self._plot_nb.tab(inner, state=state)
        self._play_btn.config(state='normal' if shown else 'disabled')
        self._slider.config(state='normal' if shown else 'disabled')

    def _end_drill(self, grade):
        """The diagnosis is in: bring back the truth and draw it."""
        result, self._drill_result = self._drill_result, None
        self._show_truth(True)
        self._show_all(result)
        self._show_page(self._pages['Drill'])
        self.on_drill_graded(grade)

    def show_result(self, analysis_result: AnalysisResult):
        """Load an analysis result.  A drill shows only the ground's pages until it is graded."""
        if analysis_result.drill is None:
            if self._drill_result is not None:
                self._drill_result = None
                self._show_truth(True)
            self._drill.clear()
            self._show_all(analysis_result)
            return
        self._drill_result = analysis_result
        self._reset_playback()
        self._show_truth(False)
        self._result = None
        self._draw_attitude_sphere(None, 0)
        self._telemetry.show(analysis_result.nominal, None)
        self._trends.show(analysis_result.nominal)
        self._drill.start(analysis_result.drill, analysis_result.nominal)
        self._show_page(self._pages['Drill'])

    def _show_all(self, analysis_result: AnalysisResult):
        """Animate the nominal run, shade its bands, and fill every page."""
        result = analysis_result.nominal
        self._result = result
        self._bands = analysis_result.bands
        self._nees = analysis_result.nees
        n = len(result.t)
        self._slider.config(to=max(1, n-1))
        self._playback_idx = 0
        self._slider_var.set(0)
        self._update_plots(result, self._bands)
        self._update_sensor_plots(result)
        self._navigation.show(result)
        self._update_actuator_plots(result)
        self._update_disturbance_plots(result)
        self._update_ops_page(result)
        self._telemetry.show(result, analysis_result.data_budget)
        self._trends.show(result)
        self._update_frequency_page(analysis_result.linear)
        self._update_budget_page(analysis_result.budget)
        self._update_design_page(analysis_result.sizing, analysis_result.gains)
        self._update_lifetime_page(analysis_result.lifetime)
        self._cal_stale = True
        self._maybe_update_calibration()
        self._update_3d(0)

    def _update_frequency_page(self, rep):
        if rep is None:
            self._freq_fig.clear()
            self._freq_fig.text(0.5, 0.5, 'Run Linear Analysis to see the pointing loop\'s margins,\n'
                                          'Bode, Nichols and Nyquist plots, and a validation run.',
                                ha='center', va='center', color=TEXT, fontsize=9)
        else:
            frequency_page.draw(self._freq_fig, rep, self._style, self._legend)
            self._show_page(self._freq_page)
        self._freq_canvas.draw()

    def _update_budget_page(self, budget):
        if budget is None:
            self._budget_fig.clear()
            self._budget_fig.text(0.5, 0.5, 'Run Pointing Budget (flight layout) to fly one imaging strip\n'
                                            'and see its line-of-sight errors and geolocation budget.',
                                  ha='center', va='center', color=TEXT, fontsize=9)
        else:
            pointing_page.draw(self._budget_fig, budget, self._style, self._legend)
            self._show_page(self._budget_page)
        self._budget_canvas.draw()

    def _update_design_page(self, sizing, gains):
        if sizing is None and gains is None:
            self._design_fig.clear()
            self._design_fig.text(0.5, 0.5, 'Run Sizing for actuator margins, or Gain Design (flight layout)\n'
                                            'for the PID trade between bandwidth and pointing accuracy.',
                                  ha='center', va='center', color=TEXT, fontsize=9)
        else:
            design_page.draw(self._design_fig, sizing, gains, self._style, self._legend)
            self._show_page(self._design_page)
        self._design_canvas.draw()

    def _update_lifetime_page(self, wear):
        if wear is None:
            self._life_fig.clear()
            self._life_fig.text(0.5, 0.5, 'Run Lifetime to add up three years of wear and orbit decay\n'
                                          'from a few orbits of routine operations (MIS-005).',
                                ha='center', va='center', color=TEXT, fontsize=9)
        else:
            lifetime_page.draw(self._life_fig, wear, self._style, self._legend)
            self._show_page(self._life_page)
        self._life_canvas.draw()

    def _update_3d(self, idx: int):
        if self._result is not None:
            self._draw_attitude_sphere(self._result, idx)
        t = self._result.t[idx] if self._result is not None else 0.0
        self._time_label.config(text=f"t = {t:.1f} s")

    def _on_frame_change(self):
        self._update_3d(self._playback_idx)

    def _on_slider(self, val):
        idx = int(float(val))
        self._playback_idx = idx
        self._update_3d(idx)

    def _toggle_play(self):
        self._playing = not self._playing
        self._play_btn.config(text="⏸ Pause" if self._playing else "▶ Play")
        if self._playing:
            self._play_step()

    def _play_step(self):
        if not self._playing or self._result is None:
            return
        n = len(self._result.t)
        self._playback_idx = (self._playback_idx + 1) % n
        self._slider_var.set(self._playback_idx)
        self._update_3d(self._playback_idx)
        self._after_id = self.after(50, self._play_step)  # ~20 fps

    def _reset_playback(self):
        self._playing = False
        self._play_btn.config(text="▶ Play")
        self._playback_idx = 0
        self._slider_var.set(0)
        if self._result is not None:
            self._update_3d(0)
