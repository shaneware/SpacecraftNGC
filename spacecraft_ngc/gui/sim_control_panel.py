"""
Simulation control panel: scenario, orbit and fidelity, control law, state
estimator, sensor error models, mission operations, injected faults, analysis
settings, initial conditions.
"""

import tkinter as tk
from dataclasses import replace
from tkinter import ttk
import numpy as np

from ..analysis import ANALYSES
from ..analysis.base import ANALYSIS_GROUPS
from ..buses import apply_preset
from ..catalog import DATASHEETS
from ..comms.cdh import CdhConfig
from ..fsw.navigation import NavConfig
from ..comms.link import RadioLink
from ..control.laws import CONTROL_LAWS
from ..estimation import ESTIMATORS
from ..faults import FAULT_TYPES
from ..fidelity import FIDELITIES, FIDELITY_NOTES, FSW_RATE_DEFAULT, FSW_RATES_HZ
from ..fsw.modes import ModeConfig
from ..fsw.runtime import FSW_TARGETS
from ..layouts import LAYOUTS
from ..ops.ground import GROUND_STATIONS, IMAGING_TARGETS
from ..ops.phases import PHASES, MissionOperations, mission_config
from ..physics.power import PowerSystem
from ..params import tunable_fields
from ..physics.disturbances import DISTURBANCES
from ..physics.orbit import OrbitalElements
from ..physics.reaction_wheel import default_wheels
from ..scenarios import SCENARIOS
from ..sensors import default_sensors
from ..simulation import SimConfig
from ..utils.quaternions import euler_to_quat
from .param_form import ParamForm
from .scroll_frame import ScrollFrame

SUBTEXT = '#6c7086'
YELLOW = '#f9e2af'
GREEN = '#a6e3a1'

ROLL_PITCH_YAW = ('Roll (°)', 'Pitch (°)', 'Yaw (°)')
DESIRED_RPY = ('Desired Roll (°)', 'Desired Pitch (°)', 'Desired Yaw (°)')
OMEGA_XYZ = ('ωx (rad/s)', 'ωy (rad/s)', 'ωz (rad/s)')
ORBIT_FIELDS = [("Semi-major axis (km)", 'sma_km'), ("Eccentricity", 'ecc'),
                ("Inclination (°)", 'inc_deg'), ("RAAN (°)", 'raan_deg'),
                ("Arg. of Perigee (°)", 'argp_deg'), ("True Anomaly (°)", 'nu_deg')]


def _heading(parent, text, row):
    ttk.Label(parent, text=text, font=('Helvetica', 10, 'bold')).grid(
        row=row, column=0, columnspan=2, sticky='w', pady=(0, 4))


def _separator(parent, row):
    ttk.Separator(parent, orient='horizontal').grid(row=row, column=0, columnspan=2,
                                                    sticky='ew', pady=6)


def show_datasheet(parent, product: str):
    """A window listing every catalog value for a product, its source, and whether it is verified."""
    ds = DATASHEETS.get(product)
    win = tk.Toplevel(parent)
    win.title(f"Datasheet — {product}")
    text = tk.Text(win, width=90, height=18, bg='#2a2a3e', fg='#cdd6f4', font=('Courier', 9),
                   wrap='word')
    text.insert('1.0', ds.provenance() if ds else
                f"{product}: not a catalog product.  Values were entered by hand.")
    text.config(state='disabled')
    text.pack(fill='both', expand=True, padx=6, pady=6)
    ttk.Button(win, text='Close', command=win.destroy).pack(pady=(0, 6))


class SimControlPanel(ttk.Frame):
    """
    Scenario selector above a notebook:
      • Orbit — orbital elements, epoch, duration, output step, fidelity
      • Control — control law and gains, state estimator and feedback switches
      • Sensors — each sensor's product, on/off, error model
      • Mission — fly mission phases with the mode manager and a ground team; the
        hardware layout, stations, targets, mode, operations and battery parameters
      • Faults — faults to inject, each on/off with its start time and parameters
      • one tab per analysis that has parameters (e.g. Monte Carlo)
      • Init State — initial attitude, rates, wheel momentum, desired attitude

    `sensors` (list) and `wheels` (WheelAssembly) are shared with the
    spacecraft panel, which owns placement; `on_hardware_change` tells it to redraw.
    `on_layout(name)` installs a hardware layout on the spacecraft and returns its payload.
    """

    def __init__(self, parent, sensors: list, wheels, sc_props, on_hardware_change=None, on_layout=None,
                 **kwargs):
        super().__init__(parent, **kwargs)
        self.sensors = sensors
        self.wheels = wheels
        self.sc_props = sc_props
        self.on_hardware_change = on_hardware_change or (lambda: None)
        self.on_layout = on_layout or (lambda name: None)
        self.payload = None             # from the last layout applied; None = the default payload axes
        self._build_ui()

    def _build_ui(self):
        self._build_scenario_row()
        # Two levels of tabs: the run's setup, then one group per kind of analysis.  One row
        # of fourteen tabs does not fit the column; a new analysis joins its class's group.
        groups = ttk.Notebook(self)
        groups.pack(fill='both', expand=True)
        group_nb = {}
        for name in ('Setup', *(f'{g} tools' for g in ANALYSIS_GROUPS)):
            group_nb[name] = ttk.Notebook(groups)
            groups.add(group_nb[name], text=name)
        nb = group_nb['Setup']

        def tab(text, scroll=False, parent=None):
            parent = parent or nb
            outer = ttk.Frame(parent, padding=0 if scroll else 6)
            parent.add(outer, text=text)
            if not scroll:
                return outer
            sf = ScrollFrame(outer)
            sf.pack(fill='both', expand=True)
            sf.inner.configure(padding=6)
            return sf.inner

        self._orbit_tab = tab('Orbit')
        self._build_orbit_tab()
        self._ctrl_tab = tab('Control', scroll=True)
        self._build_ctrl_tab()
        self._sensor_tab = tab('Sensors', scroll=True)
        self.refresh_sensors()
        self._mission_tab = tab('Mission', scroll=True)
        self._build_mission_tab()
        self._fault_tab = tab('Faults', scroll=True)
        self._build_fault_tab()

        self._analysis_forms = {}
        for cls in ANALYSES:
            if tunable_fields(cls):
                f = tab(cls.name, parent=group_nb[f'{cls.group} tools'])
                _heading(f, f"{cls.name} Parameters", 0)
                self._analysis_forms[cls] = ParamForm(f, cls, row=1)
                f.columnconfigure(1, weight=1)

        self._ic_tab = tab('Init State')
        self._build_ic_tab()

    # ------------------------------------------------------------------
    # Scenario
    # ------------------------------------------------------------------

    def _build_scenario_row(self):
        frame = ttk.LabelFrame(self, text="Scenario", padding=4)
        frame.pack(fill='x', pady=(0, 4))
        row = ttk.Frame(frame)
        row.pack(fill='x')
        self.scenario_var = tk.StringVar(value=next(iter(SCENARIOS)))
        cb = ttk.Combobox(row, textvariable=self.scenario_var, values=list(SCENARIOS),
                          state='readonly', width=30)
        cb.pack(side='left', fill='x', expand=True)
        ttk.Button(row, text='Apply Scenario', command=self._apply_selected).pack(side='left', padx=4)
        self._scenario_desc = ttk.Label(frame, text='', font=('Helvetica', 8), wraplength=300,
                                        justify='left', foreground=SUBTEXT)
        self._scenario_desc.pack(fill='x', pady=(2, 0))
        cb.bind('<<ComboboxSelected>>', lambda e: self._show_scenario_desc())
        self._show_scenario_desc()

    def _show_scenario_desc(self):
        self._scenario_desc.config(text=SCENARIOS[self.scenario_var.get()].description)

    def _apply_selected(self):
        self.apply_scenario(SCENARIOS[self.scenario_var.get()])

    def apply_scenario(self, scn):
        """Set every input to the scenario (the sensor suite returns to its default placement)."""
        lengths = (self.sc_props.length_x, self.sc_props.length_y, self.sc_props.length_z)
        if scn.bus:
            apply_preset(self.sc_props, scn.bus)
            lengths = (self.sc_props.length_x, self.sc_props.length_y, self.sc_props.length_z)
        self.sensors[:] = scn.apply_sensors(default_sensors(lengths))
        self.wheels.wheels[:] = default_wheels() if scn.wheels else []

        self.ctrl_mode_var.set(scn.control)
        if scn.control in self._law_forms:
            self._law_forms[scn.control].load(scn.control_law())
        self.estimator_var.set(scn.estimator)
        if scn.estimator in self._est_forms:
            self._est_forms[scn.estimator].load(scn.state_estimator())
        self.fidelity_var.set(scn.fidelity)
        self.fsw_rate_var.set(FSW_RATE_DEFAULT if scn.fsw_rate_hz is None else f'{scn.fsw_rate_hz:g} Hz')
        self.hardware_var.set('' if scn.hardware_seed is None else str(scn.hardware_seed))   # the calibration stays
        for name, v in zip(ROLL_PITCH_YAW, scn.euler0_deg):
            self._euler_vars[name].set(v)
        for name, v in zip(OMEGA_XYZ, scn.omega0_rad_s):
            self._omega_vars[name].set(v)
        for name, v in zip(DESIRED_RPY, scn.target_euler_deg):
            self._des_vars[name].set(v)
        self.h_wheels_var.set('' if scn.h_wheels0_Nms is None else
                              ', '.join(f'{h:g}' for h in scn.h_wheels0_Nms))
        orbit = replace(OrbitalElements(), **scn.orbit)
        for _, key in ORBIT_FIELDS:
            self._orbit_vars[key].set(getattr(orbit, key))
        self.epoch_var.set(scn.epoch_jd)
        for key, var in self._disturbance_vars.items():
            var.set(scn.disturbances is None or key in scn.disturbances)
        self.duration_var.set(scn.duration_s)
        self.dt_var.set(scn.dt_out)
        if scn.layout:
            self.layout_var.set(scn.layout)
            self._apply_layout()
            self.sensors[:] = scn.apply_sensors(self.sensors)
        self.mission_var.set(scn.mission is not None)
        if scn.mission is not None:
            self.first_phase_var.set(self._phase_labels[scn.mission[0] - 1])
            self.last_phase_var.set(self._phase_labels[scn.mission[1] - 1])
        for cls, form in self._fault_forms.items():
            kw = scn.faults.get(cls.key)
            form.load(cls() if kw is None else cls(enabled=True, **kw))
        self.refresh_sensors()
        self.on_hardware_change()

    # ------------------------------------------------------------------
    # Orbit tab
    # ------------------------------------------------------------------

    def _build_orbit_tab(self):
        f = self._orbit_tab
        _heading(f, "Keplerian Orbital Elements", 0)
        defaults = OrbitalElements()
        self._orbit_vars = {}
        for i, (label, key) in enumerate(ORBIT_FIELDS, start=1):
            ttk.Label(f, text=label).grid(row=i, column=0, sticky='w', pady=1)
            var = tk.DoubleVar(value=getattr(defaults, key))
            self._orbit_vars[key] = var
            ttk.Entry(f, textvariable=var, width=10).grid(row=i, column=1, sticky='ew', padx=4)
            var.trace_add('write', lambda *_: self._update_period_display())

        _separator(f, 8)
        ttk.Label(f, text="Simulation Duration (s)").grid(row=9, column=0, sticky='w')
        self.duration_var = tk.DoubleVar(value=5400.0)
        ttk.Entry(f, textvariable=self.duration_var, width=10).grid(row=9, column=1, sticky='ew', padx=4)

        ttk.Label(f, text="Output time step (s)").grid(row=10, column=0, sticky='w')
        self.dt_var = tk.DoubleVar(value=2.0)
        ttk.Entry(f, textvariable=self.dt_var, width=10).grid(row=10, column=1, sticky='ew', padx=4)

        self._period_label = ttk.Label(f, text="", font=('Courier', 8))
        self._period_label.grid(row=11, column=0, columnspan=2, sticky='w', pady=(4, 0))
        self._update_period_display()

        ttk.Label(f, text="Epoch (Julian Date)").grid(row=12, column=0, sticky='w', pady=(6, 0))
        self.epoch_var = tk.DoubleVar(value=2451545.0)
        ttk.Entry(f, textvariable=self.epoch_var, width=14).grid(row=12, column=1, sticky='ew', padx=4)
        ttk.Label(f, text="(J2000.0 = 2451545.0)", font=('Helvetica', 7)).grid(
            row=13, column=0, columnspan=2, sticky='w')

        _separator(f, 14)
        ttk.Label(f, text="Fidelity").grid(row=15, column=0, sticky='w')
        self.fidelity_var = tk.StringVar(value='Standard')
        ttk.Combobox(f, textvariable=self.fidelity_var, values=list(FIDELITIES),
                     state='readonly', width=10).grid(row=15, column=1, sticky='ew', padx=4)
        self._fidelity_note = ttk.Label(f, text='', font=('Helvetica', 8), wraplength=260,
                                        justify='left', foreground=SUBTEXT)
        self._fidelity_note.grid(row=17, column=0, columnspan=2, sticky='w')
        ttk.Label(f, text="Flight-software rate").grid(row=16, column=0, sticky='w')
        self.fsw_rate_var = tk.StringVar(value=FSW_RATE_DEFAULT)
        ttk.Combobox(f, textvariable=self.fsw_rate_var, values=[FSW_RATE_DEFAULT] + [f'{r:g} Hz' for r in FSW_RATES_HZ],
                     width=14).grid(row=16, column=1, sticky='ew', padx=4)
        self.fidelity_var.trace_add('write', lambda *_: self._fidelity_note.config(
            text=FIDELITY_NOTES.get(self.fidelity_var.get(), '')))
        self._fidelity_note.config(text=FIDELITY_NOTES['Standard'])

        _separator(f, 18)
        _heading(f, "Disturbance Torques", 19)
        self._disturbance_vars = {}
        for i, d in enumerate(DISTURBANCES, start=20):
            self._disturbance_vars[d.key] = var = tk.BooleanVar(value=True)
            ttk.Checkbutton(f, text=d.label, variable=var).grid(row=i, column=0, columnspan=2, sticky='w')
        ttk.Label(f, text="Bus CG offset and residual dipole are on the Spacecraft tab.",
                  font=('Helvetica', 7)).grid(row=20 + len(DISTURBANCES), column=0, columnspan=2, sticky='w')

        row = 21 + len(DISTURBANCES)
        _separator(f, row)
        _heading(f, "Onboard Navigation (the receiver is on the Sensors tab)", row + 1)
        self._nav_form = ParamForm(f, NavConfig, row=row + 2)
        f.columnconfigure(1, weight=1)

    def _fsw_rate(self):
        """The flight-software rate in Hz, or None for the fidelity's own step."""
        text = self.fsw_rate_var.get().strip()
        if text in ('', FSW_RATE_DEFAULT):
            return None
        try:
            rate = float(text.removesuffix('Hz').strip())
        except ValueError:
            raise ValueError(f"flight-software rate '{text}' is not a number of Hz") from None
        if not rate > 0:
            raise ValueError('flight-software rate must be positive')
        return rate

    def _update_period_display(self):
        try:
            a = self._orbit_vars['sma_km'].get() * 1000.0
            T = 2 * np.pi * np.sqrt(a**3 / 3.986004418e14)
            self._period_label.config(
                text=f"Period: {T:.0f} s ({T/60:.1f} min)   Alt ≈ {a/1000 - 6378.0:.0f} km")
        except (tk.TclError, ValueError):
            pass

    # ------------------------------------------------------------------
    # Control tab: law + estimator
    # ------------------------------------------------------------------

    def _build_ctrl_tab(self):
        f = self._ctrl_tab
        _heading(f, "Control Algorithm", 0)
        self._laws = {law.key: law for law in CONTROL_LAWS}
        self.ctrl_mode_var = tk.StringVar(value='bdot')
        row = 1
        for law in CONTROL_LAWS:
            ttk.Radiobutton(f, text=law.label, variable=self.ctrl_mode_var,
                            value=law.key).grid(row=row, column=0, columnspan=2, sticky='w', pady=1)
            row += 1

        self._law_forms = {}
        for law in CONTROL_LAWS:
            if tunable_fields(law):
                _separator(f, row)
                self._law_forms[law.key] = form = ParamForm(f, law, row=row + 1)
                row = form.next_row

        _separator(f, row)
        _heading(f, "State Estimation (sensor feedback)", row + 1)
        row += 2
        self._estimators = {e.key: e for e in ESTIMATORS}
        self.estimator_var = tk.StringVar(value=ESTIMATORS[0].key)
        for est in ESTIMATORS:
            ttk.Radiobutton(f, text=est.label, variable=self.estimator_var,
                            value=est.key).grid(row=row, column=0, columnspan=2, sticky='w', pady=1)
            row += 1
        ttk.Label(f, text="Unchecked feedback uses the true value instead.",
                  font=('Helvetica', 7)).grid(row=row, column=0, columnspan=2, sticky='w')
        row += 1
        self._est_forms = {}
        for est in ESTIMATORS:
            if tunable_fields(est):
                self._est_forms[est.key] = form = ParamForm(f, est, row=row)
                row = form.next_row

        _separator(f, row)
        _heading(f, "Flight Software", row + 1)
        self._fsw_labels = {label: key for key, (label, _) in FSW_TARGETS.items()}
        self.fsw_target_var = tk.StringVar(value=FSW_TARGETS['python'][0])
        ttk.Label(f, text="Runs").grid(row=row + 2, column=0, sticky='w')
        ttk.Combobox(f, textvariable=self.fsw_target_var, values=list(self._fsw_labels), state='readonly',
                     width=30).grid(row=row + 2, column=1, sticky='ew', padx=4)
        ttk.Label(f, text="Every target runs the same flight software behind the same messages "
                          "(spacecraft_ngc/fsw/ICD.md); results must match.",
                  font=('Helvetica', 7), wraplength=280, justify='left').grid(
            row=row + 3, column=0, columnspan=2, sticky='w')
        f.columnconfigure(1, weight=1)

    # ------------------------------------------------------------------
    # Sensors tab: one block per sensor, rebuilt when the suite changes
    # ------------------------------------------------------------------

    def refresh_sensors(self):
        f = self._sensor_tab
        for child in f.winfo_children():
            child.destroy()
        ttk.Label(f, text="Place sensors on the Spacecraft tab.  ⚠ marks values not read "
                          "from the manufacturer's datasheet.", font=('Helvetica', 8),
                  wraplength=280, justify='left').grid(row=0, column=0, sticky='w', pady=(0, 4))
        self._build_unit_box(f, row=1)
        self._sensor_forms = []
        for i, s in enumerate(self.sensors, start=2):
            box = ttk.LabelFrame(f, text=f"{s.name}  ({s.label})", padding=4)
            box.grid(row=i, column=0, sticky='ew', pady=3)
            ds = DATASHEETS.get(s.product)
            unverified = ds is not None and any(not spec.verified for spec in ds.specs.values())
            ttk.Label(box, text=f"Product: {s.product}" + ('  ⚠' if unverified else ''),
                      foreground=YELLOW if unverified else None).grid(row=0, column=0, sticky='w')
            ttk.Button(box, text='Datasheet…',
                       command=lambda p=s.product: show_datasheet(self, p)).grid(row=0, column=1, sticky='e')
            ttk.Label(box, text=f"Mount: {s.mount.location}", font=('Helvetica', 8)).grid(
                row=1, column=0, columnspan=2, sticky='w')
            enabled = tk.BooleanVar(value=s.enabled)
            ttk.Checkbutton(box, text=f"Enable {s.name}", variable=enabled).grid(
                row=2, column=0, columnspan=2, sticky='w')
            form = ParamForm(box, s, row=3)
            box.columnconfigure(1, weight=1)
            self._sensor_forms.append((enabled, form))
        f.columnconfigure(0, weight=1)

    def _build_unit_box(self, f, row):
        """The flight unit (hardware seed) and the calibration the ground has uploaded for it."""
        if not hasattr(self, 'hardware_var'):
            self.hardware_var = tk.StringVar(value='')
            self._calibration = None
        box = ttk.LabelFrame(f, text="Flight unit and calibration", padding=4)
        box.grid(row=row, column=0, sticky='ew', pady=3)
        ttk.Label(box, text="Hardware unit").grid(row=0, column=0, sticky='w')
        ttk.Entry(box, textvariable=self.hardware_var, width=8).grid(row=0, column=1, sticky='w', padx=4)
        ttk.Label(box, text="Blank: every run flies a new unit.  A number: one spacecraft, whose fixed "
                            "sensor errors (misalignment, hard and soft iron, gyro scale factor and axes) "
                            "repeat in every run, so a calibration of it stays valid.",
                  font=('Helvetica', 7), wraplength=270, justify='left').grid(row=1, column=0, columnspan=2,
                                                                              sticky='w')
        self._cal_note = ttk.Label(box, text='', font=('Helvetica', 8), wraplength=200, justify='left')
        self._cal_note.grid(row=2, column=0, sticky='w', pady=(3, 0))
        ttk.Button(box, text='Clear calibration', command=lambda: self.set_calibration(None)).grid(
            row=2, column=1, sticky='e', pady=(3, 0))
        box.columnconfigure(1, weight=1)
        self._show_calibration()

    def _show_calibration(self):
        cal = self._calibration
        self._cal_note.config(text='No calibration uploaded: the flight software uses raw readings.'
                              if cal is None else f'Uploaded: {cal.source}',
                              foreground=SUBTEXT if cal is None else GREEN)

    def set_calibration(self, cal):
        """Upload (or with None, clear) the sensor calibration the next runs carry."""
        self._calibration = cal
        self._show_calibration()

    def hardware_seed(self):
        text = self.hardware_var.get().strip()
        if not text:
            return None
        try:
            return int(text)
        except ValueError:
            raise ValueError(f"Sensors tab: the hardware unit must be a whole number or blank, not '{text}'.")

    def current_sensors(self) -> tuple:
        """The sensor suite with the edits on this tab applied (also written back to the shared list)."""
        updated = tuple(replace(form.value(), enabled=enabled.get())
                        for enabled, form in self._sensor_forms)
        self.sensors[:] = updated
        return updated

    # ------------------------------------------------------------------
    # Mission tab: phases, hardware layout, ground segment, mode manager, battery
    # ------------------------------------------------------------------

    def _build_mission_tab(self):
        f = self._mission_tab
        _heading(f, "Mission Operations", 0)
        self.mission_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(f, text="Fly mission phases with the mode manager", variable=self.mission_var).grid(
            row=1, column=0, columnspan=2, sticky='w')
        ttk.Label(f, text="Off: one control law from the Control tab.  On: the flight software picks its "
                          "modes, a ground team commands it during contacts, and the phases set the initial "
                          "state and the duration (Init State and Orbit → duration are ignored).",
                  font=('Helvetica', 7), wraplength=280, justify='left').grid(row=2, column=0, columnspan=2,
                                                                              sticky='w')
        self._phase_labels = [f'{p.number} · {p.name}' for p in PHASES]
        self.first_phase_var = tk.StringVar(value=self._phase_labels[0])
        self.last_phase_var = tk.StringVar(value=self._phase_labels[-1])
        for r, (label, var) in enumerate((('From phase', self.first_phase_var),
                                          ('Through phase', self.last_phase_var)), start=3):
            ttk.Label(f, text=label).grid(row=r, column=0, sticky='w', pady=1)
            ttk.Combobox(f, textvariable=var, values=self._phase_labels, state='readonly', width=26).grid(
                row=r, column=1, sticky='ew', padx=4)

        _separator(f, 5)
        _heading(f, "Hardware Layout", 6)
        self.layout_var = tk.StringVar(value=next(iter(LAYOUTS)))
        row = ttk.Frame(f)
        row.grid(row=7, column=0, columnspan=2, sticky='ew')
        ttk.Combobox(row, textvariable=self.layout_var, values=list(LAYOUTS), state='readonly',
                     width=24).pack(side='left', fill='x', expand=True)
        ttk.Button(row, text='Apply Layout', command=self._apply_layout).pack(side='left', padx=4)
        self._layout_note = ttk.Label(f, text="Sensors, solar array, payload, rods and wheels.  Guidance "
                                              "needs the payload and star-tracker axes.",
                                      font=('Helvetica', 7), wraplength=280, justify='left')
        self._layout_note.grid(row=8, column=0, columnspan=2, sticky='w')

        _separator(f, 9)
        _heading(f, "Ground Stations", 10)
        self._station_vars = {}
        row = 11
        for i, st in enumerate(GROUND_STATIONS.values()):
            self._station_vars[st.name] = var = tk.BooleanVar(value=i < 2)
            ttk.Checkbutton(f, text=f"{st.name}  ({st.lat_deg:.0f}°, {st.lon_deg:.0f}°)", variable=var).grid(
                row=row, column=0, columnspan=2, sticky='w')
            row += 1

        _heading(f, "Imaging Targets", row)
        self._targets = list(IMAGING_TARGETS.values())
        self._target_list = tk.Listbox(f, selectmode='extended', height=6, exportselection=False,
                                       bg='#2a2a3e', fg='#cdd6f4', font=('Helvetica', 8))
        for x in self._targets:
            self._target_list.insert('end', f"{x.name}  ({x.lat_deg:.1f}°, {x.lon_deg:.1f}°)")
        self._target_list.selection_set(0, 'end')
        self._target_list.grid(row=row + 1, column=0, columnspan=2, sticky='ew')
        ttk.Label(f, text="Ctrl-click to choose; the planner uses the selected ones.",
                  font=('Helvetica', 7)).grid(row=row + 2, column=0, columnspan=2, sticky='w')
        row += 3

        _separator(f, row)
        _heading(f, "Operations", row + 1)
        self._ops_form = ParamForm(f, MissionOperations, row=row + 2)
        row = self._ops_form.next_row
        _separator(f, row)
        _heading(f, "Mode Manager, Guidance and FDIR", row + 1)
        self._mode_form = ParamForm(f, ModeConfig, row=row + 2,
                                    skip=('initial_system_mode', 'initial_adcs_mode'))
        row = self._mode_form.next_row
        _separator(f, row)
        _heading(f, "Battery and Loads (every run)", row + 1)
        self._power_form = ParamForm(f, PowerSystem, row=row + 2)
        row = self._power_form.next_row
        _separator(f, row)
        _heading(f, "Telemetry: Data Handling and Radio (every run)", row + 1)
        self._cdh_form = ParamForm(f, CdhConfig, row=row + 2)
        self._link_form = ParamForm(f, RadioLink, row=self._cdh_form.next_row)
        f.columnconfigure(1, weight=1)

    def _apply_layout(self):
        self.payload = self.on_layout(self.layout_var.get())
        self.refresh_sensors()

    def _phase_number(self, var) -> int:
        return self._phase_labels.index(var.get()) + 1

    # ------------------------------------------------------------------
    # Faults tab: one block per fault type
    # ------------------------------------------------------------------

    def _build_fault_tab(self):
        f = self._fault_tab
        ttk.Label(f, text="Faults act on the hardware (truth); the flight software sees only their effects.  "
                          "With the mode manager on, its monitors (FDIR) should find and contain them.",
                  font=('Helvetica', 8), wraplength=280, justify='left').grid(row=0, column=0, sticky='w',
                                                                              pady=(0, 4))
        self._fault_forms = {}
        for i, cls in enumerate(FAULT_TYPES, start=1):
            box = ttk.LabelFrame(f, text=cls.label, padding=4)
            box.grid(row=i, column=0, sticky='ew', pady=3)
            self._fault_forms[cls] = ParamForm(box, cls, row=0)
            box.columnconfigure(1, weight=1)
        f.columnconfigure(0, weight=1)

    # ------------------------------------------------------------------
    # Initial state tab
    # ------------------------------------------------------------------

    def _build_ic_tab(self):
        f = self._ic_tab
        _heading(f, "Initial Attitude (Euler Angles)", 0)
        ttk.Label(f, text="(ZYX convention: yaw, pitch, roll applied in that order)",
                  font=('Helvetica', 8)).grid(row=1, column=0, columnspan=2, sticky='w')

        def entries(names, defaults, start):
            out = {}
            for i, (name, d) in enumerate(zip(names, defaults), start=start):
                ttk.Label(f, text=name).grid(row=i, column=0, sticky='w', pady=1)
                out[name] = var = tk.DoubleVar(value=d)
                ttk.Entry(f, textvariable=var, width=10).grid(row=i, column=1, sticky='ew', padx=4)
            return out

        self._euler_vars = entries(ROLL_PITCH_YAW, (0.0, 0.0, 0.0), 2)
        _separator(f, 5)
        _heading(f, "Initial Angular Rates (body frame)", 6)
        self._omega_vars = entries(OMEGA_XYZ, (0.05, 0.03, -0.02), 7)

        ttk.Label(f, text="Wheel momentum (N·m·s)").grid(row=10, column=0, sticky='w', pady=1)
        self.h_wheels_var = tk.StringVar(value='')
        ttk.Entry(f, textvariable=self.h_wheels_var, width=10).grid(row=10, column=1, sticky='ew', padx=4)
        ttk.Label(f, text="  ← one value per wheel, comma-separated; blank = at rest",
                  font=('Helvetica', 7)).grid(row=11, column=0, columnspan=2, sticky='w')

        _separator(f, 12)
        _heading(f, "Desired Attitude (pointing laws)", 13)
        self._des_vars = entries(DESIRED_RPY, (0.0, 0.0, 0.0), 14)
        f.columnconfigure(1, weight=1)

    # ------------------------------------------------------------------
    # Public: build SimConfig from current widget state
    # ------------------------------------------------------------------

    def build_sim_config(self, assembly, sc_props, solar_panel_normals) -> SimConfig:
        oe = OrbitalElements(**{key: self._orbit_vars[key].get() for _, key in ORBIT_FIELDS})

        def quat_from(vars_, names):
            return euler_to_quat(*(np.radians(vars_[n].get()) for n in names))

        key = self.ctrl_mode_var.get()
        control = self._law_forms[key].value() if key in self._law_forms else self._laws[key]()
        est_key = self.estimator_var.get()
        estimator = (self._est_forms[est_key].value() if est_key in self._est_forms
                     else self._estimators[est_key]())

        h_text = self.h_wheels_var.get().strip()
        h0 = np.array([float(x) for x in h_text.split(',')]) if h_text else None
        if h0 is not None and len(h0) != len(self.wheels.wheels):
            raise ValueError(f"Wheel momentum lists {len(h0)} values for {len(self.wheels.wheels)} wheels.")

        cfg = SimConfig(
            spacecraft    = sc_props,
            magnetorquers = assembly,
            wheels        = self.wheels,
            sensors       = self.current_sensors(),
            orbital_elements = oe,
            epoch_jd      = self.epoch_var.get(),
            q0            = quat_from(self._euler_vars, ROLL_PITCH_YAW),
            omega0        = np.array([self._omega_vars[n].get() for n in OMEGA_XYZ]),
            h_wheels0     = h0,
            duration_s    = self.duration_var.get(),
            dt_out        = self.dt_var.get(),
            fidelity      = FIDELITIES[self.fidelity_var.get()],
            fsw_rate_hz   = self._fsw_rate(),
            control       = control,
            estimator     = estimator,
            q_desired     = quat_from(self._des_vars, DESIRED_RPY),
            fsw_target    = self._fsw_labels[self.fsw_target_var.get()],
            disturbances  = tuple(k for k, var in self._disturbance_vars.items() if var.get()),
            solar_panel_normals = solar_panel_normals,
            power         = self._power_form.value(),
            cdh           = replace(self._cdh_form.value(), link=self._link_form.value()),
            navigation    = self._nav_form.value(),
            payload       = self.payload,
            faults        = tuple(x for x in (form.value() for form in self._fault_forms.values()) if x.enabled),
            hardware_seed = self.hardware_seed(),
            calibration   = self._calibration,
        )
        if not self.mission_var.get():
            return cfg
        first, last = self._phase_number(self.first_phase_var), self._phase_number(self.last_phase_var)
        if first > last:
            raise ValueError("Mission tab: the first phase comes after the last.")
        stations = tuple(st for st in GROUND_STATIONS.values() if self._station_vars[st.name].get())
        targets = tuple(self._targets[i] for i in self._target_list.curselection())
        ops = self._ops_form.value()
        ops_kw = {f.name: getattr(ops, f.name) for f in tunable_fields(MissionOperations)}
        return mission_config(replace(cfg, modes=self._mode_form.value()), first, last,
                              stations=stations, targets=targets, **ops_kw)

    def build_analysis(self, cls):
        """The analysis with the parameters on its tab (defaults when it has none)."""
        return self._analysis_forms[cls].value() if cls in self._analysis_forms else cls()
