"""
Simulation control panel — orbit params, control mode, MC settings, and run controls.
"""

import tkinter as tk
from tkinter import ttk
import numpy as np

from ..physics.orbit import OrbitalElements
from ..simulation import SimConfig
from ..control.laws import CONTROL_LAWS
from ..control.attitude_determination import ESTIMATORS
from ..analysis import ANALYSES
from ..params import tunable_fields
from ..utils.quaternions import euler_to_quat
from .param_form import ParamForm

BG    = '#1e1e2e'
BG2   = '#2a2a3e'
ACCENT= '#89b4fa'
TEXT  = '#cdd6f4'
GREEN = '#a6e3a1'
RED   = '#f38ba8'


class SimControlPanel(ttk.Frame):
    """
    Tabbed control panel with sub-tabs:
      • Orbit — orbital elements, epoch, simulation duration
      • Control — control law selection and gains, sensors, estimator
      • one tab per analysis that has parameters (e.g. Monte Carlo)
      • Initial State — initial attitude, rates, desired attitude
    """

    def __init__(self, parent, **kwargs):
        super().__init__(parent, **kwargs)
        self._build_ui()

    def _build_ui(self):
        nb = ttk.Notebook(self)
        nb.pack(fill='both', expand=True)

        self._orbit_tab  = ttk.Frame(nb, padding=6)
        self._ctrl_tab   = ttk.Frame(nb, padding=6)
        self._ic_tab     = ttk.Frame(nb, padding=6)

        nb.add(self._orbit_tab, text='Orbit')
        nb.add(self._ctrl_tab,  text='Control')
        self._build_orbit_tab()
        self._build_ctrl_tab()

        self._analysis_forms = {}
        for cls in ANALYSES:
            if tunable_fields(cls):
                tab = ttk.Frame(nb, padding=6)
                nb.add(tab, text=cls.name)
                ttk.Label(tab, text=f"{cls.name} Parameters",
                          font=('Helvetica', 10, 'bold')).grid(row=0, column=0, columnspan=2,
                                                                 sticky='w', pady=(0, 6))
                self._analysis_forms[cls] = ParamForm(tab, cls, row=1)
                tab.columnconfigure(1, weight=1)

        nb.add(self._ic_tab, text='Init State')
        self._build_ic_tab()

    # ------------------------------------------------------------------
    # Orbit tab
    # ------------------------------------------------------------------

    def _build_orbit_tab(self):
        f = self._orbit_tab

        ttk.Label(f, text="Keplerian Orbital Elements",
                  font=('Helvetica', 10, 'bold')).grid(row=0, column=0, columnspan=2,
                                                         sticky='w', pady=(0, 6))

        params = [
            ("Semi-major axis (km)",  'sma_km',    6778.0),
            ("Eccentricity",          'ecc',       0.001),
            ("Inclination (°)",       'inc_deg',   51.6),
            ("RAAN (°)",             'raan_deg',   0.0),
            ("Arg. of Perigee (°)",  'argp_deg',   0.0),
            ("True Anomaly (°)",     'nu_deg',      0.0),
        ]

        self._orbit_vars = {}
        for i, (label, key, default) in enumerate(params, start=1):
            ttk.Label(f, text=label).grid(row=i, column=0, sticky='w', pady=1)
            var = tk.DoubleVar(value=default)
            self._orbit_vars[key] = var
            ttk.Entry(f, textvariable=var, width=10).grid(row=i, column=1, sticky='ew', padx=4)

        ttk.Separator(f, orient='horizontal').grid(row=8, column=0, columnspan=2,
                                                    sticky='ew', pady=6)

        ttk.Label(f, text="Simulation Duration (s)").grid(row=9, column=0, sticky='w')
        self.duration_var = tk.DoubleVar(value=5400.0)
        ttk.Entry(f, textvariable=self.duration_var, width=10).grid(row=9, column=1,
                                                                      sticky='ew', padx=4)

        ttk.Label(f, text="Output time step (s)").grid(row=10, column=0, sticky='w')
        self.dt_var = tk.DoubleVar(value=2.0)
        ttk.Entry(f, textvariable=self.dt_var, width=10).grid(row=10, column=1,
                                                                sticky='ew', padx=4)

        # Computed period display
        self._period_label = ttk.Label(f, text="", font=('Courier', 8))
        self._period_label.grid(row=11, column=0, columnspan=2, sticky='w', pady=(4, 0))
        self._update_period_display()

        # Epoch Julian Date
        ttk.Label(f, text="Epoch (Julian Date)").grid(row=12, column=0, sticky='w', pady=(6, 0))
        self.epoch_var = tk.DoubleVar(value=2451545.0)
        ttk.Entry(f, textvariable=self.epoch_var, width=14).grid(row=12, column=1,
                                                                   sticky='ew', padx=4)
        ttk.Label(f, text="(J2000.0 = 2451545.0)", font=('Helvetica', 7)).grid(
            row=13, column=0, columnspan=2, sticky='w')

        for var in self._orbit_vars.values():
            var.trace_add('write', lambda *_: self._update_period_display())
        self._orbit_vars['sma_km'].trace_add('write', lambda *_: self._update_period_display())

        f.columnconfigure(1, weight=1)

    def _update_period_display(self):
        try:
            a = self._orbit_vars['sma_km'].get() * 1000.0
            mu = 3.986004418e14
            T = 2 * np.pi * np.sqrt(a**3 / mu)
            alt = a/1000 - 6378.0
            self._period_label.config(
                text=f"Period: {T:.0f} s ({T/60:.1f} min)   Alt ≈ {alt:.0f} km"
            )
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Control tab
    # ------------------------------------------------------------------

    def _build_ctrl_tab(self):
        f = self._ctrl_tab

        ttk.Label(f, text="Control Algorithm",
                  font=('Helvetica', 10, 'bold')).grid(row=0, column=0, columnspan=2,
                                                         sticky='w', pady=(0, 6))

        self._laws = {law.key: law for law in CONTROL_LAWS}
        self.ctrl_mode_var = tk.StringVar(value='bdot')
        row = 1
        for law in CONTROL_LAWS:
            ttk.Radiobutton(f, text=law.label, variable=self.ctrl_mode_var,
                            value=law.key).grid(row=row, column=0, columnspan=2,
                                                sticky='w', pady=1)
            row += 1

        # Gains of every law that has any
        self._law_forms = {}
        for law in CONTROL_LAWS:
            if tunable_fields(law):
                ttk.Separator(f, orient='horizontal').grid(row=row, column=0, columnspan=2,
                                                            sticky='ew', pady=6)
                self._law_forms[law.key] = form = ParamForm(f, law, row=row + 1)
                row = form.next_row

        ttk.Separator(f, orient='horizontal').grid(row=row, column=0, columnspan=2,
                                                    sticky='ew', pady=6)

        # Sensor noise and attitude estimator
        ttk.Label(f, text="Mag. noise σ (nT)").grid(row=row + 1, column=0, sticky='w')
        self.mag_noise_var = tk.DoubleVar(value=50.0)
        ttk.Entry(f, textvariable=self.mag_noise_var, width=10).grid(row=row + 1, column=1,
                                                                       sticky='ew', padx=4)

        ttk.Label(f, text="Sun sensor σ (°)").grid(row=row + 2, column=0, sticky='w')
        self.sun_noise_var = tk.DoubleVar(value=0.5)
        ttk.Entry(f, textvariable=self.sun_noise_var, width=10).grid(row=row + 2, column=1,
                                                                       sticky='ew', padx=4)

        ttk.Label(f, text="Attitude det. method").grid(row=row + 3, column=0, sticky='w', pady=(6,0))
        self.att_det_var = tk.StringVar(value='quest')
        ttk.Combobox(f, textvariable=self.att_det_var,
                     values=list(ESTIMATORS), state='readonly',
                     width=8).grid(row=row + 3, column=1, sticky='ew', padx=4)

        f.columnconfigure(1, weight=1)

    # ------------------------------------------------------------------
    # Initial state tab
    # ------------------------------------------------------------------

    def _build_ic_tab(self):
        f = self._ic_tab

        ttk.Label(f, text="Initial Attitude (Euler Angles)",
                  font=('Helvetica', 10, 'bold')).grid(row=0, column=0, columnspan=2,
                                                         sticky='w', pady=(0, 6))

        ttk.Label(f, text="(ZYX convention: yaw, pitch, roll applied in that order)",
                  font=('Helvetica', 8)).grid(row=1, column=0, columnspan=2, sticky='w')

        self._euler_vars = {}
        for i, name in enumerate(['Roll (°)', 'Pitch (°)', 'Yaw (°)'], start=2):
            ttk.Label(f, text=name).grid(row=i, column=0, sticky='w', pady=1)
            var = tk.DoubleVar(value=0.0)
            self._euler_vars[name] = var
            ttk.Entry(f, textvariable=var, width=10).grid(row=i, column=1,
                                                           sticky='ew', padx=4)

        ttk.Separator(f, orient='horizontal').grid(row=5, column=0, columnspan=2,
                                                    sticky='ew', pady=6)

        ttk.Label(f, text="Initial Angular Rates (body frame)",
                  font=('Helvetica', 10, 'bold')).grid(row=6, column=0, columnspan=2,
                                                         sticky='w', pady=(0, 4))

        self._omega_vars = {}
        for i, name in enumerate(['ωx (rad/s)', 'ωy (rad/s)', 'ωz (rad/s)'], start=7):
            ttk.Label(f, text=name).grid(row=i, column=0, sticky='w', pady=1)
            defaults = [0.05, 0.03, -0.02]
            var = tk.DoubleVar(value=defaults[i-7])
            self._omega_vars[name] = var
            ttk.Entry(f, textvariable=var, width=10).grid(row=i, column=1,
                                                           sticky='ew', padx=4)

        ttk.Separator(f, orient='horizontal').grid(row=10, column=0, columnspan=2,
                                                    sticky='ew', pady=6)

        ttk.Label(f, text="Desired Attitude (for PD control)",
                  font=('Helvetica', 10, 'bold')).grid(row=11, column=0, columnspan=2,
                                                         sticky='w', pady=(0, 4))

        self._des_vars = {}
        for i, name in enumerate(['Desired Roll (°)', 'Desired Pitch (°)', 'Desired Yaw (°)'],
                                   start=12):
            ttk.Label(f, text=name).grid(row=i, column=0, sticky='w', pady=1)
            var = tk.DoubleVar(value=0.0)
            self._des_vars[name] = var
            ttk.Entry(f, textvariable=var, width=10).grid(row=i, column=1,
                                                           sticky='ew', padx=4)

        f.columnconfigure(1, weight=1)

    # ------------------------------------------------------------------
    # Public: build SimConfig from current widget state
    # ------------------------------------------------------------------

    def build_sim_config(self, assembly, sc_props) -> SimConfig:
        oe = OrbitalElements(
            sma_km  = self._orbit_vars['sma_km'].get(),
            ecc     = self._orbit_vars['ecc'].get(),
            inc_deg = self._orbit_vars['inc_deg'].get(),
            raan_deg= self._orbit_vars['raan_deg'].get(),
            argp_deg= self._orbit_vars['argp_deg'].get(),
            nu_deg  = self._orbit_vars['nu_deg'].get(),
        )

        def quat_from(vars_, names):
            return euler_to_quat(*(np.radians(vars_[n].get()) for n in names))

        omega0 = np.array([self._omega_vars[n].get()
                           for n in ('ωx (rad/s)', 'ωy (rad/s)', 'ωz (rad/s)')])

        key = self.ctrl_mode_var.get()
        control = self._law_forms[key].value() if key in self._law_forms else self._laws[key]()

        return SimConfig(
            spacecraft    = sc_props,
            magnetorquers = assembly,
            orbital_elements = oe,
            epoch_jd      = self.epoch_var.get(),
            q0            = quat_from(self._euler_vars, ('Roll (°)', 'Pitch (°)', 'Yaw (°)')),
            omega0        = omega0,
            duration_s    = self.duration_var.get(),
            dt_out        = self.dt_var.get(),
            control       = control,
            q_desired     = quat_from(self._des_vars, ('Desired Roll (°)', 'Desired Pitch (°)',
                                                       'Desired Yaw (°)')),
            mag_noise_nT  = self.mag_noise_var.get(),
            sun_noise_deg = self.sun_noise_var.get(),
            attitude_det_method = self.att_det_var.get(),
        )

    def build_analysis(self, cls):
        """The analysis with the parameters on its tab (defaults when it has none)."""
        return self._analysis_forms[cls].value() if cls in self._analysis_forms else cls()
