"""
Main application window for the SpacecraftNgc educational simulator.

Layout:
  ┌─────────────┬──────────────────────────┬───────────────────────┐
  │  Left Panel │     Center Visualization  │   Right Education     │
  │  (Config)   │   3D sphere + plots       │   Learn + Quiz        │
  │  250px      │   ~600px                  │   350px               │
  ├─────────────┴──────────────────────────┴───────────────────────┤
  │              Status bar + Run / MC controls                      │
  └──────────────────────────────────────────────────────────────────┘
"""

import tkinter as tk
from tkinter import ttk, messagebox
import threading
import queue

from ..physics.attitude     import SpacecraftProperties
from ..physics.magnetorquer import MagnetorquerAssembly, default_rods
from ..physics.reaction_wheel import WheelAssembly
from ..sensors              import default_sensors
from ..analysis             import ANALYSES
from ..layouts              import LAYOUTS

from .spacecraft_panel     import SpacecraftPanel
from .sim_control_panel    import SimControlPanel
from .visualization_panel  import VisualizationPanel
from .education_panel      import EducationPanel


# ---------------------------------------------------------------------------
# Colour palette (Catppuccin-inspired dark theme)
# ---------------------------------------------------------------------------
BG       = '#1e1e2e'
BG2      = '#2a2a3e'
BG3      = '#181825'
ACCENT   = '#89b4fa'
TEXT     = '#cdd6f4'
GREEN    = '#a6e3a1'
RED      = '#f38ba8'
YELLOW   = '#f9e2af'
SUBTEXT  = '#6c7086'
SURFACE  = '#313244'


def _apply_dark_theme(root: tk.Tk):
    """Apply a dark ttk theme to the application."""
    style = ttk.Style(root)
    style.theme_use('clam')

    style.configure('.', background=BG, foreground=TEXT, fieldbackground=BG2,
                    bordercolor=SURFACE, lightcolor=SURFACE, darkcolor=BG3,
                    insertcolor=TEXT, selectbackground=ACCENT, selectforeground=BG3)

    style.configure('TNotebook',          background=BG3, bordercolor=SURFACE)
    style.configure('TNotebook.Tab',      background=BG2, foreground=SUBTEXT,
                    padding=[8, 3])
    style.map('TNotebook.Tab',
              background=[('selected', SURFACE)],
              foreground=[('selected', TEXT)])

    style.configure('TFrame',            background=BG)
    style.configure('TLabel',            background=BG, foreground=TEXT)
    style.configure('TLabelframe',       background=BG, foreground=ACCENT,
                    bordercolor=SURFACE)
    style.configure('TLabelframe.Label', background=BG, foreground=ACCENT,
                    font=('Helvetica', 9, 'bold'))

    style.configure('TButton',           background=SURFACE, foreground=TEXT,
                    padding=[6, 3], relief='flat')
    style.map('TButton',
              background=[('active', ACCENT), ('pressed', BG3)],
              foreground=[('active', BG3)])

    style.configure('TEntry',            background=BG2, foreground=TEXT,
                    insertcolor=TEXT, bordercolor=SURFACE, relief='flat')
    style.configure('TCombobox',         background=BG2, foreground=TEXT,
                    fieldbackground=BG2, arrowcolor=TEXT)
    style.map('TCombobox',               # readonly boxes otherwise draw light-on-light
              fieldbackground=[('readonly', BG2)], foreground=[('readonly', TEXT)],
              selectbackground=[('readonly', BG2)], selectforeground=[('readonly', TEXT)])
    root.option_add('*TCombobox*Listbox.background', BG2)
    root.option_add('*TCombobox*Listbox.foreground', TEXT)
    style.configure('TRadiobutton',      background=BG, foreground=TEXT)
    style.configure('TCheckbutton',      background=BG, foreground=TEXT)
    style.configure('TSeparator',        background=SURFACE)
    style.configure('TScrollbar',        background=SURFACE, troughcolor=BG3,
                    arrowcolor=TEXT)
    style.configure('TProgressbar',      background=GREEN, troughcolor=BG2)
    style.configure('TScale',            background=BG, troughcolor=SURFACE,
                    sliderlength=14)
    style.configure('Vertical.TScrollbar', background=SURFACE)
    style.configure('Horizontal.TScale',   background=BG)
    style.configure('TSpinbox',           background=BG2, foreground=TEXT,
                    fieldbackground=BG2, arrowcolor=TEXT, bordercolor=SURFACE)
    style.configure('TMenubutton',        background=BG2, foreground=TEXT)
    style.configure('TMenu',             background=BG2, foreground=TEXT)


# ---------------------------------------------------------------------------
# Main Application
# ---------------------------------------------------------------------------

class SpacecraftNgcApp:
    """Top-level application class."""

    def __init__(self):
        self.root = tk.Tk()
        self.root.title("SpacecraftNGC — 6U CubeSat Attitude Control Simulator")
        self.root.geometry("1280x900")
        self.root.configure(bg=BG)
        self.root.minsize(1000, 700)

        _apply_dark_theme(self.root)

        # Shared simulation state
        self._assembly  = MagnetorquerAssembly(default_rods())
        self._sc_props  = SpacecraftProperties()
        self._wheels    = WheelAssembly()
        self._sensors   = list(default_sensors())
        self._sim_thread = None
        self._stop_flag  = threading.Event()
        self._progress_queue = queue.Queue()
        self._result_queue   = queue.Queue()

        self._build_menu()
        self._build_main_layout()
        self._build_status_bar()

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    # ------------------------------------------------------------------
    # Menu
    # ------------------------------------------------------------------

    def _build_menu(self):
        menubar = tk.Menu(self.root, bg=BG2, fg=TEXT, activebackground=ACCENT,
                          activeforeground=BG3, relief='flat')

        file_menu = tk.Menu(menubar, tearoff=0, bg=BG2, fg=TEXT,
                            activebackground=ACCENT, activeforeground=BG3)
        file_menu.add_command(label="Reset to Defaults", command=self._reset_defaults)
        file_menu.add_separator()
        file_menu.add_command(label="Exit", command=self._on_close)
        menubar.add_cascade(label="File", menu=file_menu)

        help_menu = tk.Menu(menubar, tearoff=0, bg=BG2, fg=TEXT,
                            activebackground=ACCENT, activeforeground=BG3)
        help_menu.add_command(label="About", command=self._show_about)
        menubar.add_cascade(label="Help", menu=help_menu)

        self.root.config(menu=menubar)

    # ------------------------------------------------------------------
    # Main layout
    # ------------------------------------------------------------------

    def _build_main_layout(self):
        # Three-column layout using PanedWindow
        main_pane = ttk.PanedWindow(self.root, orient='horizontal')
        main_pane.pack(fill='both', expand=True, padx=4, pady=4)

        # Each column asks for a fixed width and ignores its children's requests
        # (pack_propagate off).  Otherwise a notebook with many tabs asks for the width of
        # all its labels, the paned window grows that column, and the plots get squeezed.
        def column(width):
            f = ttk.Frame(main_pane, width=width)
            f.pack_propagate(False)
            return f

        # ---- Left: config notebook ----
        left_frame = column(420)
        main_pane.add(left_frame, weight=1)

        config_nb = ttk.Notebook(left_frame)
        config_nb.pack(fill='both', expand=True)

        sc_tab   = ttk.Frame(config_nb, padding=2)
        sim_tab  = ttk.Frame(config_nb, padding=2)
        config_nb.add(sc_tab,  text='🛸 Spacecraft')
        config_nb.add(sim_tab, text='⚙ Sim Config')

        self._sc_panel = SpacecraftPanel(
            sc_tab, assembly=self._assembly, sc_props=self._sc_props, wheels=self._wheels,
            sensors=self._sensors, on_sensors_change=lambda: self._sim_ctrl.refresh_sensors())
        self._sc_panel.pack(fill='both', expand=True)

        self._sim_ctrl = SimControlPanel(sim_tab, sensors=self._sensors, wheels=self._wheels,
                                         sc_props=self._sc_props,
                                         on_hardware_change=self._sc_panel.refresh,
                                         on_layout=self._apply_layout)
        self._sim_ctrl.pack(fill='both', expand=True)

        # Run controls at the bottom of the left panel, always whole: pack gives space in
        # packing order, so they are packed ahead of the notebook (before=) and the notebook
        # takes what is left.  A long scenario description then shrinks the tabs, not these.
        self._build_run_controls(left_frame, before=config_nb)

        # ---- Center: visualization ----
        center_frame = column(600)
        main_pane.add(center_frame, weight=4)

        self._vis_panel = VisualizationPanel(center_frame)
        self._vis_panel.pack(fill='both', expand=True)
        self._vis_panel.on_upload_calibration = lambda cal: self._sim_ctrl.set_calibration(cal)
        self._vis_panel.on_drill_graded = lambda g: self._set_status(
            f'Drill graded: {g.total} / 100.  The truth pages are back: check the debrief against them.',
            self._sim_info_label.cget('text'))

        # ---- Right: education ----
        right_frame = column(260)
        main_pane.add(right_frame, weight=2)

        self._edu_panel = EducationPanel(right_frame)
        self._edu_panel.pack(fill='both', expand=True)

        # A paned window starts each column at its requested width; the weights only share
        # out later resizes.  The requests depend on tab labels and form widths, so place the
        # dividers by fraction once the window has its size.
        def place_sashes():
            width = main_pane.winfo_width()
            if width > 100:
                main_pane.sashpos(0, int(0.33 * width))
                main_pane.sashpos(1, int(0.80 * width))
                self._vis_panel.place_sash()
        self.root.after(100, place_sashes)

    def _apply_layout(self, name: str):
        """Install a hardware layout (layouts.py) on the shared spacecraft; returns its payload."""
        sc = self._sc_props
        layout = LAYOUTS[name]((sc.length_x, sc.length_y, sc.length_z))
        self._sensors[:] = layout.sensors
        if layout.rods is not None:
            self._assembly.rods[:] = list(layout.rods)
        if layout.wheels is not None:
            self._wheels.wheels[:] = list(layout.wheels)
        self._sc_panel.set_solar_panel_normals(layout.solar_panel_normals)
        self._sc_panel.refresh()
        return layout.payload

    def _build_run_controls(self, parent, before):
        frame = ttk.LabelFrame(parent, text="Simulation Controls", padding=6)
        frame.pack(side='bottom', fill='x', padx=2, pady=4, before=before)

        # Run and Stop on the first row; the other analyses in a grid of equal columns, so a
        # new analysis in the registry adds a cell instead of pushing buttons off the panel.
        top, grid = ttk.Frame(frame), ttk.Frame(frame)
        top.pack(fill='x', pady=(0, 4))
        grid.pack(fill='x')
        per_row = 3
        for c in range(per_row):
            grid.columnconfigure(c, weight=1, uniform='analysis')

        self._analysis_btns = []
        for i, cls in enumerate(ANALYSES):
            text = f"{cls.icon}  {cls.name}"
            if i == 0:
                btn = ttk.Button(top, text=text, command=lambda c=cls: self._start(c), width=18)
                btn.pack(side='left', padx=2)
                self._stop_btn = ttk.Button(top, text="■  Stop", command=self._stop_simulation,
                                            state='disabled', width=8)
                self._stop_btn.pack(side='left', padx=2)
            else:
                btn = ttk.Button(grid, text=text, command=lambda c=cls: self._start(c))
                btn.grid(row=(i - 1) // per_row, column=(i - 1) % per_row, sticky='ew', padx=2, pady=1)
            self._analysis_btns.append(btn)

        # Progress bar
        self._progress_var = tk.DoubleVar(value=0)
        self._progress_bar = ttk.Progressbar(frame, variable=self._progress_var,
                                              maximum=100, mode='determinate')
        self._progress_bar.pack(fill='x', pady=(6, 0))

    # ------------------------------------------------------------------
    # Status bar
    # ------------------------------------------------------------------

    def _build_status_bar(self):
        self._status_frame = ttk.Frame(self.root, relief='sunken')
        self._status_frame.pack(fill='x', side='bottom', padx=0, pady=0)

        self._status_label = ttk.Label(
            self._status_frame,
            text="Ready.  Configure spacecraft and orbit, then click 'Run Simulation'.",
            font=('Helvetica', 9), anchor='w', padding=[6, 2]
        )
        self._status_label.pack(side='left', fill='x', expand=True)

        self._sim_info_label = ttk.Label(
            self._status_frame, text="", font=('Courier', 8), padding=[6, 2]
        )
        self._sim_info_label.pack(side='right')

    def _set_status(self, msg: str, info: str = ""):
        self._status_label.config(text=msg)
        self._sim_info_label.config(text=info)

    # ------------------------------------------------------------------
    # Running analyses
    # ------------------------------------------------------------------

    def _set_running(self, running: bool):
        for btn in self._analysis_btns:
            btn.config(state='disabled' if running else 'normal')
        self._stop_btn.config(state='normal' if running else 'disabled')

    def _start(self, analysis_cls):
        if self._sim_thread and self._sim_thread.is_alive():
            return

        if not self._assembly.rods and not self._wheels.wheels:
            messagebox.showwarning("No Actuators",
                                   "Please add at least one torque rod or reaction wheel "
                                   "before simulating.")
            return

        try:
            cfg = self._sim_ctrl.build_sim_config(self._assembly, self._sc_props,
                                                  self._sc_panel.get_solar_panel_normals())
        except (ValueError, tk.TclError) as e:
            messagebox.showerror("Invalid Input", str(e))
            return
        self._sc_panel.refresh()
        analysis = self._sim_ctrl.build_analysis(analysis_cls)

        self._set_running(True)
        self._progress_var.set(0)
        self._set_status(analysis.running_status())
        self._edu_panel.load_topic_by_key(analysis.topic(cfg))

        self._stop_flag = stop = threading.Event()

        def _progress(frac, status=None):
            if not stop.is_set():
                self._progress_queue.put((frac * 100, status))

        def _worker():
            try:
                if cfg.fsw_target == 'cpp':
                    from ..fsw.cpp import executable
                    _progress(0.0, "Checking the C++ flight-software build (the first build downloads "
                                   "Eigen and GoogleTest and takes a few minutes)...")
                    executable()
                self._result_queue.put((analysis, analysis.run(cfg, _progress)))
            except Exception as e:          # report it; a thread's exception would otherwise vanish
                self._result_queue.put((None, e))

        self._sim_thread = threading.Thread(target=_worker, daemon=True)
        self._sim_thread.start()
        self._poll_queue()

    def _stop_simulation(self):
        self._stop_flag.set()
        self._set_status("Simulation stopped by user.")
        self._set_running(False)

    def _poll_queue(self):
        """Check queues for progress updates and results (runs in main thread)."""
        try:
            while True:
                pct, status = self._progress_queue.get_nowait()
                self._progress_var.set(pct)
                if status:
                    self._set_status(status)
        except queue.Empty:
            pass

        try:
            analysis, result = self._result_queue.get_nowait()
        except queue.Empty:
            self.root.after(100, self._poll_queue)
            return
        if analysis is None:
            self._set_running(False)
            self._set_status("Simulation failed.")
            messagebox.showerror("Simulation failed", f"{type(result).__name__}: {result}")
        else:
            self._on_done(analysis, result)

    def _on_done(self, analysis, result):
        self._progress_var.set(100)
        self._set_running(False)

        self._vis_panel.show_result(result)
        if result.drill is not None:        # the truth metrics would give the answer away
            self._set_status(analysis.done_status, result.summary.strip(' |'))
            return

        m = result.nominal.metrics()
        settled = m['settling_time_s']
        settled_str = f"{settled:.0f}s" if settled is not None else "NOT settled"
        info = (f"Settled: {settled_str}  "
                f"|ω|_rms: {m['rms_omega_final_rad_s']:.4f} rad/s  "
                f"Knowledge err: {m['final_knowledge_error_deg']:.2f}°  "
                f"Power: {m['mean_power_fraction']*100:.0f}%")
        self._set_status(analysis.done_status, info + result.summary)

    # ------------------------------------------------------------------
    # Misc
    # ------------------------------------------------------------------

    def _reset_defaults(self):
        self._assembly.rods[:] = default_rods()
        self._wheels.clear()
        self._sensors[:] = default_sensors()
        self._sc_panel.refresh()
        self._sim_ctrl.refresh_sensors()
        self._set_status("Reset to defaults.")

    def _show_about(self):
        messagebox.showinfo(
            "About SpacecraftNGC",
            "SpacecraftNGC — 6U CubeSat Attitude Control Simulator\n\n"
            "An educational tool for onboarding NGC software engineers.\n\n"
            "Physics:\n"
            "  • Two-body Keplerian orbital mechanics\n"
            "  • Rigid-body attitude dynamics (Euler + quaternion kinematics)\n"
            "  • Tilted-dipole magnetic field model, exponential atmosphere drag\n"
            "  • Torque rods and reaction wheels (torque and momentum limits)\n\n"
            "Sensors (datasheet-based):\n"
            "  • IMU gyro + accelerometer, magnetometer, sun sensor, star tracker\n\n"
            "Flight software:\n"
            "  • B-dot detumbling, gyro rate damping\n"
            "  • Rate-from-gyro estimation with star tracker / TRIAD / QUEST\n"
            "  • PD pointing with magnetorquers or reaction wheels\n"
            "  • Wheel momentum dumping with magnetorquers\n\n"
            "Named scenarios, selectable fidelity, Monte Carlo analysis.\n\n"
            "Reference frames: ECI (J2000), LVLH, Body, Heliocentric."
        )

    def _on_close(self):
        self._stop_flag.set()
        self.root.quit()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def launch():
    app = SpacecraftNgcApp()
    app.run()
