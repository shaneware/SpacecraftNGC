"""
The configuration panels behind the left rail: Bus, Actuators, Sensors, Control, Orbit,
Mission, Faults and Analyses.  Each edits the Workspace (so every change is undoable), and
most inputs are generated from `param` declarations.  Only one panel is open at a time, and
the work area stays visible beside it.
"""

from __future__ import annotations

from dataclasses import replace

import numpy as np
from nicegui import ui

from ..app.workspace import ANALYSIS_TYPES, ESTIMATOR_TYPES, FACES, FAULTS, LAWS
from ..buses import BUS_PRESETS
from ..catalog import DATASHEETS, products_of
from ..fidelity import FIDELITIES, FIDELITY_NOTES, FSW_RATES_HZ
from ..layouts import LAYOUTS
from ..ops.ground import GROUND_STATIONS, IMAGING_TARGETS
from ..ops.phases import PHASE_BY_NUMBER, PHASES
from ..physics.disturbances import DISTURBANCES
from ..sensors import SENSOR_TYPES, face_mount
from .forms import learn, number, param_form, tour, vector

RAIL = (('bus', 'Bus', 'view_in_ar'), ('actuators', 'Actuators', 'settings_input_component'),
        ('sensors', 'Sensors', 'sensors'), ('control', 'Control', 'tune'), ('orbit', 'Orbit', 'public'),
        ('mission', 'Mission', 'flag'), ('faults', 'Faults', 'report'), ('analyses', 'Analyses', 'analytics'))
TITLES = {k: t for k, t, _ in RAIL}
GENERIC = 'Generic (no datasheet)'
SENSOR_BY_LABEL = {c.label: c for c in SENSOR_TYPES}
REBUILD = {'scenario', 'undo', 'redo', 'reset', 'rods', 'wheels', 'sensors', 'layout', 'control', 'estimator',
           'mission', 'faults', 'spacecraft', 'calibration', 'hardware_seed', 'fidelity', 'disturbances'}
R_EARTH_KM = 6378.137


def section(text: str):
    ui.label(text).classes('section-title')


class Panels:
    def __init__(self, session, scene):
        self.s = session
        self.scene = scene
        scene.on_place = self._placed
        self.new_sensor_type = 'Sun sensor' if 'Sun sensor' in SENSOR_BY_LABEL else SENSOR_TYPES[0].label
        self.container = ui.column().classes('w-full gap-1 q-pa-md')
        tour(self.container, 'panel')
        session.on('config', self._changed)
        session.on('view', self._view)
        self._shown = None

    @property
    def ws(self):
        return self.s.ws

    @property
    def m(self):
        return self.s.ws.m

    def _changed(self, what=None):
        if self.s.panel and (what in REBUILD or what is None):
            self.render()

    def _view(self):
        if self.s.panel != self._shown:
            self.render()

    def render(self):
        key = self.s.panel
        self._shown = key
        self.container.clear()
        if not key:
            return
        with self.container:
            with ui.row().classes('w-full items-center no-wrap'):
                with ui.row().classes('items-center no-wrap gap-1') as head:
                    ui.label(TITLES[key]).classes('panel-head')
                    ui.icon('info_outline').classes('learn-now').props('tabindex=0')
                learn(head, f'panel.{key}')
                ui.space()
                ui.button(icon='close', on_click=lambda: self.s.set_view(panel='')).props(
                    'flat round dense size=sm aria-label="Close panel"')
            getattr(self, f'_{key}')()

    # --- Bus ----------------------------------------------------------------------------------

    def _bus(self):
        m, sc = self.m, self.m.spacecraft
        sel = ui.select(list(BUS_PRESETS), label='Bus preset', value=sc.name if sc.name in BUS_PRESETS else None,
                        on_change=lambda e: e.value and e.value != sc.name and self.ws.apply_bus(e.value))
        learn(sel.classes('w-full').props('dense outlined'), 'bus.preset')
        lay = ui.select(list(LAYOUTS), label='Hardware layout', value=m.mission.layout,
                        on_change=lambda e: e.value != m.mission.layout and self.ws.apply_layout(e.value))
        learn(lay.classes('w-full').props('dense outlined'), 'mission.layout')
        ui.label(LAYOUTS[m.mission.layout](self.ws.lengths).description).classes('field-hint')
        section('Size and mass')
        vector('Dimensions (cm)', (sc.length_x, sc.length_y, sc.length_z),
               lambda v: self._bus_dims(v), key='bus.dimensions', scale=100.0, fmt='%.1f')
        number('Mass (kg)', sc.mass_kg, lambda v: self.ws.set('spacecraft.mass_kg', float(v), 'spacecraft'),
               key='bus.dimensions', fmt='%.2f')
        I = np.diag(sc.I) * 1000.0
        with ui.row().classes('gap-1 q-mt-xs') as chips:
            learn(chips, 'bus.inertia')
            for ax, v in zip('xyz', I):
                ui.html(f'<span class="stat-chip">I<sub>{ax}{ax}</sub> <b>{v:.1f}</b> g·m²</span>', sanitize=False)
        section('Disturbance sources')
        vector('Centre-of-mass offset (mm)', sc.cg_offset_m,
               lambda v: self.ws.set('spacecraft.cg_offset_m', tuple(v), 'spacecraft'), key='bus.cg_offset',
               scale=1000.0, fmt='%.1f')
        vector('Residual dipole (mA·m²)', sc.residual_dipole_Am2,
               lambda v: self.ws.set('spacecraft.residual_dipole_Am2', tuple(v), 'spacecraft'),
               key='bus.residual_dipole', scale=1000.0, fmt='%.0f')
        with ui.column().classes('w-full gap-0') as dist:
            learn(dist, 'bus.disturbances')
            for d in DISTURBANCES:
                ui.switch(d.label, value=d.key in m.disturbances,
                          on_change=lambda e, k=d.key: self._toggle_disturbance(k, e.value)).props('dense')
        section('Solar arrays')
        with ui.row().classes('gap-1') as faces:
            learn(tour(faces, 'solar-faces'), 'bus.solar_faces')
            for f in FACES:
                on = f in m.solar_faces
                ui.button(f, on_click=lambda f=f: self.ws.toggle_solar_face(f)).props(
                    f'no-caps {"unelevated color=primary" if on else "outline"}').classes('q-px-sm').style('min-width:48px')
        ui.label('Or choose "Array" in the 3D view toolbar and click a face.').classes('field-hint')

    def _bus_dims(self, v):
        with self.ws.edit('spacecraft'):
            sc = self.m.spacecraft
            sc.length_x, sc.length_y, sc.length_z = (float(x) for x in v)
            sc.inertia_tensor = None              # back to the uniform box of the new size
            sc.name = 'Custom bus'

    def _toggle_disturbance(self, key, on):
        keys = set(self.m.disturbances)
        keys.add(key) if on else keys.discard(key)
        self.ws.set('disturbances', [d.key for d in DISTURBANCES if d.key in keys], 'disturbances')

    # --- Actuators ------------------------------------------------------------------------------

    def _actuators(self):
        m = self.m
        self._place_toggle('rod')
        section(f'Magnetorquer rods ({len(m.rods)})')
        with ui.column().classes('w-full gap-1') as rods:
            learn(rods, 'act.rods')
            for i, rod in enumerate(m.rods):
                with ui.row().classes('w-full items-center no-wrap ngc-card q-px-sm q-py-xs'):
                    ui.icon('horizontal_rule').style('color:#c87533')
                    ui.label(f'Rod {i + 1}').classes('text-sm').style('font-weight:600')
                    ui.label(f'{rod.location} · {rod.m_max:g} A·m²').classes('text-xs muted')
                    ui.space()
                    ui.button(icon='delete_outline', on_click=lambda i=i: self.ws.remove_rod(i)).props(
                        'flat round dense size=sm aria-label="Remove rod"')
        with ui.row().classes('w-full items-end no-wrap gap-1') as add:
            learn(tour(add, 'add-rod'), 'act.add_rod')
            place = ui.select([*FACES, 'X', 'Y', 'Z'], value='+X', label='Face or internal axis').props(
                'dense outlined').classes('flex-1')
            mmax = ui.number('A·m²', value=0.2, format='%.2g').props('dense outlined').classes('w-20')
            ui.button(icon='add', on_click=lambda: self.ws.add_rod(place.value, float(mmax.value or 0.2))).props(
                'unelevated dense color=primary aria-label="Add rod"')
        section(f'Reaction wheels ({len(m.wheels)})')
        with ui.column().classes('w-full gap-1') as wheels:
            learn(wheels, 'act.wheels')
            for i, w in enumerate(m.wheels):
                with ui.row().classes('w-full items-center no-wrap ngc-card q-px-sm q-py-xs'):
                    ui.icon('album').style('color:#b0b8c4')
                    ui.label(f'Wheel {i + 1}').classes('text-sm').style('font-weight:600')
                    ui.label(f'{w.location} · {w.h_max * 1000:.0f} mN·m·s · {w.product.split()[-1]}').classes(
                        'text-xs muted')
                    ui.space()
                    ui.button(icon='delete_outline', on_click=lambda i=i: self.ws.remove_wheel(i)).props(
                        'flat round dense size=sm aria-label="Remove wheel"')
        if not m.wheels:
            ui.label('No wheels: rods only (fine for detumbling; not for fine pointing).').classes('field-hint')
        with ui.row().classes('w-full items-end no-wrap gap-1') as add:
            learn(tour(add, 'add-wheel'), 'act.add_wheel')
            axis = ui.select(['X', 'Y', 'Z'], value='X', label='Axis').props('dense outlined').classes('w-20')
            products = products_of('wheel')
            prod = ui.select(products, value=products[0], label='Product').props('dense outlined').classes('flex-1')
            ui.button(icon='add', on_click=lambda: self.ws.add_wheel(axis.value, prod.value)).props(
                'unelevated dense color=primary aria-label="Add wheel"')

    def _place_toggle(self, kind_default):
        opts = {'': 'Off', 'rod': 'Rod', 'array': 'Array', 'sensor': 'Sensor'}
        with ui.row().classes('w-full items-center gap-2'):
            ui.icon('ads_click').classes('muted')
            ui.label('Click to place in 3D:').classes('text-xs muted')
            t = ui.toggle(opts, value=self.scene.place or '', on_change=lambda e: self._set_place(e.value)).props(
                'dense no-caps size=sm')
            learn(tour(t, 'place-toggle'), 'scene.view')

    def _set_place(self, v):
        self.scene.place = v or None
        if v:
            ui.notify(f'Click a face of the bus in the 3D view to place a{"n" if v == "array" else ""} {v}.',
                      position='bottom')

    def _placed(self, kind, face):
        if kind == 'rod':
            self.ws.add_rod(face)
            ui.notify(f'Rod added on the {face} face.', type='positive', position='bottom')
        elif kind == 'array':
            self.ws.toggle_solar_face(face)
            on = face in self.m.solar_faces
            ui.notify(f'Solar array {"added to" if on else "removed from"} the {face} face.', position='bottom')
        elif kind == 'sensor':
            self._add_sensor(self.new_sensor_type, None, face)

    # --- Sensors ----------------------------------------------------------------------------------

    def _sensors(self):
        m = self.m
        self._place_toggle('sensor')
        section(f'On board ({len(m.sensors)})')
        with ui.column().classes('w-full gap-1') as lst:
            learn(lst, 'sensors.list')
            for i, s in enumerate(m.sensors):
                with ui.expansion().classes('w-full ngc-card').props('dense') as ex:
                    with ex.add_slot('header'):
                        with ui.row().classes('w-full items-center no-wrap gap-2'):
                            ui.checkbox(value=s.enabled, on_change=lambda e, i=i: self._enable_sensor(i, e.value)).props(
                                'dense').on('click.stop', lambda: None)
                            with ui.column().classes('gap-0'):
                                ui.label(f'{s.name or s.label}').classes('text-sm').style('font-weight:600')
                                ui.label(f'{s.product} · {s.mount.location}').classes('text-xs muted')
                    learn(ex, f'sensor.{type(s).__name__}')
                    param_form(s, lambda new, i=i: self.ws.replace_sensor(i, new))
                    with ui.row().classes('w-full'):
                        if s.product in DATASHEETS:
                            b = ui.button('Datasheet', icon='description',
                                          on_click=lambda p=s.product: self._datasheet(p)).props('flat dense no-caps')
                            learn(b, 'sensors.datasheet')
                        ui.space()
                        ui.button('Remove', icon='delete_outline', on_click=lambda i=i: self.ws.remove_sensor(i)).props(
                            'flat dense no-caps color=negative')
        section('Add a sensor')
        with ui.column().classes('w-full gap-1') as add:
            learn(add, 'sensors.add')
            kind = ui.select(list(SENSOR_BY_LABEL), value=self.new_sensor_type, label='Type',
                             on_change=lambda e: self._sensor_type(e.value)).props('dense outlined').classes('w-full')
            cls = SENSOR_BY_LABEL[self.new_sensor_type]
            products = products_of(cls.kind) + [GENERIC]
            prod = ui.select(products, value=products[0], label='Product').props('dense outlined').classes('w-full')
            with ui.row().classes('w-full items-end no-wrap gap-1'):
                face = ui.select(list(FACES), value='-Y', label='Face').props('dense outlined').classes('flex-1')
                ui.button('Add', icon='add', on_click=lambda: self._add_sensor(kind.value, prod.value, face.value)).props(
                    'unelevated dense no-caps color=primary')
        section('Flight unit')
        number('Hardware unit (blank: a new unit every run)', m.hardware_seed,
               lambda v: self.ws.set('hardware_seed', int(v), 'hardware_seed'), key='sensors.unit', fmt='%d')
        if m.hardware_seed is not None:
            ui.button('New unit every run', on_click=lambda: self.ws.set('hardware_seed', None, 'hardware_seed')).props(
                'flat dense no-caps size=sm')
        with ui.row().classes('w-full items-center no-wrap') as cal:
            learn(cal, 'sensors.calibration')
            if m.calibration is None:
                ui.label('No calibration uploaded.  Fit one on the Calibration page.').classes('text-xs muted')
            else:
                ui.label(f'✓ Calibration: {m.calibration.source}').classes('text-xs').style('color:var(--status-good)')
                ui.space()
                ui.button('Clear', on_click=lambda: self.ws.set('calibration', None, 'calibration')).props(
                    'flat dense no-caps size=sm')

    def _sensor_type(self, label):
        self.new_sensor_type = label
        self.render()

    def _enable_sensor(self, i, on):
        self.ws.replace_sensor(i, replace(self.m.sensors[i], enabled=bool(on)))

    def _add_sensor(self, label, product, face):
        cls = SENSOR_BY_LABEL[label]
        product = product or (products_of(cls.kind) or [GENERIC])[0]
        mount = face_mount(face, self.ws.lengths)
        n = sum(isinstance(s, cls) for s in self.m.sensors) + 1
        name = f'{cls.label} {n}'
        sensor = cls(name=name, product=GENERIC, mount=mount) if product == GENERIC else \
            cls.from_datasheet(product, mount, name=name)
        self.ws.add_sensor(sensor)
        ui.notify(f'{name} added on the {face} face.', type='positive', position='bottom')

    def _datasheet(self, product):
        d = DATASHEETS[product]
        with ui.dialog() as dlg, ui.card().classes('ngc-card').style('max-width: 720px'):
            ui.label(product).classes('panel-head')
            ui.label(d.summary).classes('card-sub')
            rows = [dict(spec=k, value=f'{s.value:g} {s.unit}', status='✓ checked' if s.verified else '▲ unverified',
                         note=s.note, source=s.source) for k, s in d.specs.items()]
            ui.table(rows=rows, columns=[dict(name=c, label=c.title(), field=c, align='left')
                                         for c in ('spec', 'value', 'status', 'note')], row_key='spec').props(
                'dense flat').classes('w-full')
            sources = sorted({s.source for s in d.specs.values()})
            ui.label('Sources').classes('section-title')
            for src in sources:
                ui.link(src, src, new_tab=True).classes('text-xs') if src.startswith('http') else ui.label(src).classes(
                    'text-xs muted')
            ui.button('Close', on_click=dlg.close).props('flat no-caps')
        dlg.open()

    # --- Control ------------------------------------------------------------------------------------

    def _control(self):
        m = self.m
        laws = {k: c.label for k, c in LAWS.items()}
        sel = ui.select(laws, label='Control law', value=m.control,
                        on_change=lambda e: e.value != m.control and self.ws.set('control', e.value, 'control'))
        learn(tour(sel.classes('w-full').props('dense outlined'), 'control.law'), 'control.law')
        param_form(m.laws[m.control], lambda new: self.ws.set(f'laws.{m.control}', new, 'laws'))
        if m.mission.enabled:
            ui.label('Mission phases are on: the mode manager chooses the law for each mode, and this choice is '
                     'not used.').classes('field-hint').style('color: var(--status-warning)')
        section('Estimator')
        est = {k: c.label for k, c in ESTIMATOR_TYPES.items()}
        sel = ui.select(est, label='Attitude estimator', value=m.estimator,
                        on_change=lambda e: e.value != m.estimator and self.ws.set('estimator', e.value, 'estimator'))
        learn(sel.classes('w-full').props('dense outlined'), 'control.estimator')
        param_form(m.estimators[m.estimator], lambda new: self.ws.set(f'estimators.{m.estimator}', new, 'estimators'))
        section('Flight software')
        rates = {None: f'Fidelity default ({1 / FIDELITIES[m.fidelity].control_dt_s:g} Hz)',
                 **{r: f'{r:g} Hz' for r in FSW_RATES_HZ}}
        sel = ui.select(rates, label='Rate', value=m.fsw_rate_hz,
                        on_change=lambda e: self.ws.set('fsw_rate_hz', e.value, 'fsw'))
        learn(sel.classes('w-full').props('dense outlined'), 'control.fsw_rate')
        targets = self.s.fsw_targets()
        sel = ui.select(targets, label='Runs on', value=m.fsw_target if m.fsw_target in targets else 'python',
                        on_change=lambda e: self.ws.set('fsw_target', e.value, 'fsw'))
        learn(tour(sel.classes('w-full').props('dense outlined'), 'control.fsw_target'), 'control.fsw_target')
        if self.s.hosted:
            ui.label('The C++ target needs the local build (WSL on Windows); run the app locally to use it.').classes(
                'field-hint')
        section('Initial state and target')
        with ui.column().classes('w-full gap-1') as init:
            learn(init, 'control.initial')
            vector('Initial attitude, roll / pitch / yaw (°)', m.euler0_deg,
                   lambda v: self.ws.set('euler0_deg', tuple(v), 'initial'), fmt='%.1f')
            vector('Initial body rate (°/s)', m.omega0, lambda v: self.ws.set('omega0', tuple(v), 'initial'),
                   scale=float(np.degrees(1.0)), fmt='%.2f')
            vector('Target attitude (°)', m.target_euler_deg,
                   lambda v: self.ws.set('target_euler_deg', tuple(v), 'initial'), fmt='%.1f')

    # --- Orbit ----------------------------------------------------------------------------------------

    def _orbit(self):
        m, o = self.m, self.m.orbit
        section('Orbit')
        with ui.column().classes('w-full gap-1') as el:
            learn(el, 'orbit.elements')
            number(f'Semi-major axis (km) · altitude {o.sma_km - R_EARTH_KM:.0f} km', o.sma_km,
                   lambda v: self.ws.set('orbit.sma_km', float(v), 'orbit'), fmt='%.1f')
            for label, name, fmt in (('Eccentricity', 'ecc', '%.4f'), ('Inclination (°)', 'inc_deg', '%.2f'),
                                     ('RAAN (°)', 'raan_deg', '%.2f'), ('Argument of perigee (°)', 'argp_deg', '%.2f'),
                                     ('True anomaly (°)', 'nu_deg', '%.2f')):
                number(label, getattr(o, name), lambda v, n=name: self.ws.set(f'orbit.{n}', float(v), 'orbit'), fmt=fmt)
        number(f'Epoch (Julian date) · {_jd_text(m.epoch_jd)}', m.epoch_jd,
               lambda v: self.ws.set('epoch_jd', float(v), 'orbit'), key='orbit.epoch', fmt='%.3f')
        section('Run')
        dur = tour(number('Duration (min)', m.duration_s / 60, lambda v: self.ws.set('duration_s', float(v) * 60, 'run'),
                          key='orbit.duration', fmt='%.1f'), 'orbit-duration')
        if m.mission.enabled:
            # mission_config() replaces the duration: the run ends when the last phase is done, or at the phases' cap.
            caps = sum(PHASE_BY_NUMBER[n].cap_orbits for n in range(m.mission.first, m.mission.last + 1))
            dur.disable()
            ui.label(f'Mission phases are on: the run ends when phase {m.mission.last} is done, or after '
                     f'{caps:g} orbits.').classes('field-hint')
        tour(number('Output step (s)', m.dt_out, lambda v: self.ws.set('dt_out', float(v), 'run'),
                    key='orbit.duration', fmt='%.2g'), 'orbit-step')
        fid = ui.toggle(list(FIDELITIES), value=m.fidelity, on_change=lambda e: self.ws.set('fidelity', e.value, 'fidelity'))
        learn(tour(fid.props('dense no-caps spread').classes('w-full'), 'orbit-fidelity'), 'orbit.fidelity')
        ui.label(FIDELITY_NOTES.get(m.fidelity, '')).classes('field-hint')
        section('Onboard navigation')
        param_form(m.navigation, lambda new: self.ws.set('navigation', new, 'navigation'))

    # --- Mission --------------------------------------------------------------------------------------

    def _mission(self):
        mi = self.m.mission
        sw = ui.switch('Fly mission phases with the mode manager and a ground team', value=mi.enabled,
                       on_change=lambda e: self.ws.set('mission.enabled', bool(e.value), 'mission'))
        learn(sw, 'mission.enabled')
        if not mi.enabled:
            ui.label('Off: the spacecraft flies the one control law chosen in the Control panel, with no ground '
                     'contacts.  On: separation to first image, phase by phase.').classes('field-hint')
        names = {p.number: f'{p.number}. {p.name}' for p in PHASES}
        with ui.row().classes('w-full no-wrap gap-1') as ph:
            learn(ph, 'mission.phases')
            ui.select(names, label='First phase', value=mi.first,
                      on_change=lambda e: self.ws.set('mission.first', int(e.value), 'mission')).props(
                'dense outlined').classes('flex-1')
            ui.select(names, label='Last phase', value=mi.last,
                      on_change=lambda e: self.ws.set('mission.last', int(e.value), 'mission')).props(
                'dense outlined').classes('flex-1')
        for p in PHASES:
            if mi.first <= p.number <= mi.last:
                ui.label(f'{p.number}. {p.name}: {p.goal}').classes('field-hint')
        st = ui.select(list(GROUND_STATIONS), multiple=True, value=list(mi.stations), label='Ground stations',
                       on_change=lambda e: self.ws.set('mission.stations', list(e.value), 'mission_list'))
        learn(st.classes('w-full').props('dense outlined use-chips'), 'mission.stations')
        tg = ui.select(list(IMAGING_TARGETS), multiple=True, value=list(mi.targets), label='Imaging targets',
                       on_change=lambda e: self._targets(e))
        tg.props(f'dense outlined options-dense display-value="{len(mi.targets)} of {len(IMAGING_TARGETS)} fields"')
        learn(tg.classes('w-full'), 'mission.targets')
        with ui.expansion('Operations', icon='groups').classes('w-full').props('dense'):
            param_form(mi.operations, lambda new: self.ws.set('mission.operations', new, 'ops'))
        with ui.expansion('Mode manager thresholds', icon='account_tree').classes('w-full').props('dense'):
            param_form(mi.modes, lambda new: self.ws.set('mission.modes', new, 'ops'))
        with ui.expansion('Power', icon='bolt').classes('w-full').props('dense'):
            param_form(self.m.power, lambda new: self.ws.set('power', new, 'ops'))
        with ui.expansion('Data handling and radio', icon='cell_tower').classes('w-full').props('dense'):
            param_form(self.m.cdh, lambda new: self.ws.set('cdh', new, 'ops'), skip=('link',))
            section('Radio link')
            param_form(self.m.link, lambda new: self.ws.set('link', new, 'ops'))

    # --- Faults ---------------------------------------------------------------------------------------

    def _faults(self):
        on = [f for f in self.m.faults.values() if f.enabled]
        ui.label(f'{len(on)} of {len(FAULTS)} armed.  A fault acts on the truth; the flight software must find it '
                 'from its sensors.').classes('field-hint')
        for key, cls in FAULTS.items():
            f = self.m.faults[key]
            with ui.element('div').classes('ngc-card q-pa-sm w-full') as card:
                learn(tour(card, f'faults.{key}'), f'fault.{key}')
                with ui.row().classes('w-full items-center no-wrap'):
                    ui.switch(cls.label, value=f.enabled,
                              on_change=lambda e, k=key: self._arm(k, e.value)).props('dense').classes('text-sm')
                ui.label(cls.detail).classes('text-xs faint').style('line-height:1.4; margin-top:2px')
                if f.enabled:
                    param_form(f, lambda new, k=key: self.ws.set(f'faults.{k}', new, 'fault_params'), skip=('enabled',))

    def _targets(self, e):
        self.ws.set('mission.targets', list(e.value), 'mission_list')
        e.sender.props(f'display-value="{len(e.value)} of {len(IMAGING_TARGETS)} fields"')

    def _arm(self, key, on):
        self.ws.set(f'faults.{key}', replace(self.m.faults[key], enabled=bool(on)), 'faults')

    # --- Analyses -------------------------------------------------------------------------------------

    def _analyses(self):
        ui.label('Each analysis takes the configuration as it is and answers a different question.  Set its '
                 'parameters here; run it from the menu beside Run, or with its button.').classes('field-hint')
        for name, cls in ANALYSIS_TYPES.items():
            a = self.m.analyses[name]
            with ui.expansion(cls.name, icon=_icon(cls)).classes('w-full ngc-card').props('dense') as ex:
                learn(tour(ex, f'analysis-{name}'), f'analysis.{name}')
                if _first_param(cls):
                    param_form(a, lambda new, n=name: self.ws.set(f'analyses.{n}', new, 'analysis_params'))
                else:
                    ui.label('No parameters: it flies the configuration once.').classes('field-hint')
                if self.s.hosted and hasattr(a, 'n_runs'):
                    ui.label('The hosted demo caps campaigns at 20 runs.').classes('field-hint')
                ui.button(f'Run {cls.name}', icon='play_arrow', on_click=lambda n=name: self.s.emit('start', n)).props(
                    'unelevated dense no-caps color=primary')


def _first_param(cls):
    from ..params import tunable_fields
    f = tunable_fields(cls)
    return f[0].name if f else None


def _icon(cls) -> str:
    return {'SingleRun': 'play_circle', 'MonteCarlo': 'scatter_plot', 'TipOffMonteCarlo': 'casino',
            'LinearAnalysis': 'graphic_eq', 'PointingBudgetAnalysis': 'center_focus_strong',
            'GainDesignAnalysis': 'tune', 'SizingAnalysis': 'architecture', 'DataBudgetAnalysis': 'storage',
            'AnomalyDrillAnalysis': 'emergency', 'LifetimeAnalysis': 'hourglass_bottom'}.get(cls.__name__, 'analytics')


def _jd_text(jd: float) -> str:
    from datetime import datetime, timedelta
    return (datetime(2000, 1, 1, 12) + timedelta(days=jd - 2451545.0)).strftime('%Y-%m-%d %H:%M UTC')
