"""
Main visualization panel — 3D attitude sphere + time-series plots.
Reference frame selector is embedded at the top.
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
from ..utils.quaternions import quat_to_dcm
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
        self._frame_var = tk.StringVar(value='ECI (J2000)')
        self._playback_idx = 0
        self._playing = False
        self._after_id = None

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

        # Left: 3D attitude sphere
        left_frame = ttk.LabelFrame(pane, text="Attitude Sphere / Spacecraft View")
        pane.add(left_frame, weight=2)
        self._build_3d_view(left_frame)

        # Right: time-series plots
        right_frame = ttk.LabelFrame(pane, text="Time-Series Data")
        pane.add(right_frame, weight=3)
        self._build_plots(right_frame)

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
            T = heliocentric_dcm(t)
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

        # Sun vector
        s_eci = sun_vector_eci(t)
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

        tau_mag = np.linalg.norm(result.tau_hist, axis=1) * 1e6  # µN·m
        ax_tau.plot(t, result.tau_hist[:, 0] * 1e6, color=RED,   linewidth=1, label='τx')
        ax_tau.plot(t, result.tau_hist[:, 1] * 1e6, color=GREEN, linewidth=1, label='τy')
        ax_tau.plot(t, result.tau_hist[:, 2] * 1e6, color=ACCENT,linewidth=1, label='τz')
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

    def show_result(self, analysis_result: AnalysisResult):
        """Load an analysis result: animate its nominal run, shade its bands."""
        result = analysis_result.nominal
        self._result = result
        self._bands = analysis_result.bands
        n = len(result.t)
        self._slider.config(to=max(1, n-1))
        self._playback_idx = 0
        self._slider_var.set(0)
        self._update_plots(result, self._bands)
        self._update_3d(0)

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
