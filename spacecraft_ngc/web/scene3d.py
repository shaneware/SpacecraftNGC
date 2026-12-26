"""
The 3D view (three.js through ui.scene).

Bus view: the spacecraft as configured: arrays, rods, wheels, sensors and their boresights,
the body axes.  After a run it turns with the flown attitude, drawn in a local frame that
follows the orbit (x along track, y orbit normal, z zenith), with the Sun, nadir and the
magnetic field as arrows, so a tumble and its damping are visible directly.

Orbit view: the Earth, the orbit flown and the spacecraft on it.

Clicking a face places the item chosen in the toolbar: a rod, a solar array or a sensor.
"""

from __future__ import annotations

import numpy as np
from nicegui import ui

from ..physics.magnetorquer import FACE_NORMALS
from ..utils.frames import sun_vector_eci
from ..utils.quaternions import quat_to_dcm
from .forms import learn, tour

SCALE = 10.0                 # metres → scene units on the bus view
R_EARTH_KM = 6378.137
AXIS_COLOURS = ('#eb6263', '#0aac23', '#338ced')
KIND_COLOURS = {'imu': '#c3ccd8', 'magnetometer': '#9887ef', 'star_tracker': '#e6ebf2', 'sun_sensor': '#d28e05',
                'coarse_sun': '#d28e05', 'gnss': '#00a888'}
SUN, NADIR, FIELD, VEL = '#f2c94c', '#e76624', '#b39ddb', '#93a1b5'


def _rot_from(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """The rotation taking unit vector a to unit vector b (Rodrigues)."""
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    v, c = np.cross(a, b), float(np.dot(a, b))
    if c < -0.999999:
        p = np.array([1.0, 0, 0]) if abs(a[0]) < 0.9 else np.array([0, 1.0, 0])
        k = np.cross(a, p)
        k /= np.linalg.norm(k)
        return 2 * np.outer(k, k) - np.eye(3)
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx / (1 + c)


ALT_SCALE = 4.0     # LEO is 6% of an Earth radius up: drawn to scale it hugs the globe


def _display(r_eci, metres: bool) -> np.ndarray:
    """ECI positions in Earth radii for the orbit view, with the altitude exaggerated ALT_SCALE times."""
    r = np.atleast_2d(r_eci) / (1000.0 if metres else 1.0) / R_EARTH_KM
    n = np.linalg.norm(r, axis=1, keepdims=True)
    return r / n * (1.0 + (n - 1.0) * ALT_SCALE)


def _R(m: np.ndarray) -> list:
    return [[float(x) for x in row] for row in m]


def orbit_frame(r: np.ndarray, v: np.ndarray) -> np.ndarray:
    """ECI → display: rows are along-track, orbit normal, zenith."""
    z = r / np.linalg.norm(r)
    h = np.cross(r, v)
    y = h / np.linalg.norm(h)
    return np.vstack([np.cross(y, z), y, z])


class Scene3D:
    def __init__(self, session, height: int = 360):
        self.s = session
        self.mode = 'bus'
        self.place = None                     # None | 'rod' | 'array' | 'sensor'
        self.on_place = None                  # callback(kind, face)
        with ui.element('div').classes('scene-wrap w-full') as wrap:
            learn(tour(wrap, 'scene'), 'scene.view')
            self.scene = ui.scene(height=height, background_color='#05080f', grid=False,
                                  on_click=self._clicked).classes('w-full')
            self.scene.props('width=100%')
            with ui.element('div').classes('scene-toolbar'):
                self.mode_toggle = ui.toggle({'bus': 'Bus', 'orbit': 'Orbit'}, value='bus',
                                             on_change=lambda e: self.set_mode(e.value)).props(
                    'dense no-caps size=sm color=grey-10 text-color=grey-4 toggle-color=primary')
                learn(self.mode_toggle, 'scene.mode')
            self.hint = ui.label('').classes('scene-hint')
            with ui.element('div').classes('scene-legend'):
                for name, col, key in (('Sun', SUN, 'scene.sun'), ('nadir', NADIR, 'scene.nadir'),
                                       ('field B', FIELD, 'scene.field'), ('velocity', VEL, '')):
                    lab = ui.label(name).style(f'color:{col}')
                    if key:
                        learn(lab, key).style('pointer-events:auto')
        self._build()
        session.on('config', lambda what=None: self._rebuild_bus())
        session.on('result', self._result)
        session.on('time', self.update)

    # --- building ----------------------------------------------------------------------

    def _build(self):
        sc = self.scene
        with sc:
            self.body = sc.group()
            self.world = sc.group()
            with self.world:
                self.vectors = {}
                for key, col, label in (('sun', SUN, 'Sun'), ('nadir', NADIR, 'nadir'), ('field', FIELD, 'B'),
                                        ('vel', VEL, 'v')):
                    ln = sc.line([0, 0, 0], [1, 0, 0]).material(col)
                    tx = sc.text(label, f'color:{col}; font-size:11px; font-weight:600')
                    ln.visible(False)
                    tx.visible(False)
                    self.vectors[key] = (ln, tx)
            self.orbit = sc.group()
            with self.orbit:
                sc.sphere(1.0, 48, 32).material('#1d4f91')
                sc.sphere(1.003, 24, 16, wireframe=True).material('#3f7fd0', 0.25)
                self.orbit_line = None
                self.sat = sc.sphere(0.06).material('#f2c94c')
                self.orbit_sun = sc.line([0, 0, 0], [1, 0, 0]).material(SUN)
            self.orbit.visible(False)
        self._rebuild_bus()
        self.scene.move_camera(x=3.9, y=-4.6, z=2.9, look_at_x=0, look_at_y=0, look_at_z=0, duration=0)

    def _rebuild_bus(self):
        m = self.s.ws.m
        sc = self.scene
        for child in list(self.body.children):
            child.delete()
        L = np.array(self.s.ws.lengths) * SCALE
        half = L / 2
        with self.body:
            sc.box(*L).material('#7d8899', 0.28)          # see-through: rods, wheels and the IMU are inside
            sc.box(*(L * 1.002), wireframe=True).material('#c3ccd8', 0.6)
            for face, n in FACE_NORMALS.items():
                n = np.asarray(n, float)
                k = int(np.argmax(np.abs(n)))
                dims = L.copy()
                dims[k] = 0.02
                plate = sc.box(*(dims * np.where(np.arange(3) == k, 1, 0.94)))
                plate.move(*(n * (half[k] + 0.012)))
                if face in m.solar_faces:
                    plate.material('#1f3f8f')
                else:
                    plate.material('#ffffff', 0.0)
                plate.with_name(f'face:{face}')
            for j, rod in enumerate(m.rods):
                axis = np.asarray(rod.axis_body, float)
                face = rod.location.split()[0]
                # A face rod sits just inside its face; an internal rod near the centre, staggered
                pos = (np.asarray(FACE_NORMALS[face], float) * (half - 0.25) if face in FACE_NORMALS
                       else (np.roll(np.array([0.0, 0.35, -0.35]), j) * half.min()))
                c = sc.cylinder(0.05, 0.05, 0.7, 12).material('#c87533')
                c.rotate_R(_R(_rot_from(np.array([0, 1.0, 0]), axis))).move(*pos)
            for i, w in enumerate(m.wheels):
                axis = np.asarray(w.axis_body, float)
                off = np.array([-0.25, 0.0, 0.25, 0.0])[i % 4], 0.0, np.array([0, -0.25, 0, 0.25])[i % 4]
                c = sc.cylinder(0.32, 0.32, 0.12, 24).material('#b0b8c4', 0.9)
                c.rotate_R(_R(_rot_from(np.array([0, 1.0, 0]), axis))).move(*(np.array(off) * L.min()))
            for s in m.sensors:
                p = np.asarray(s.mount.position_m, float) * SCALE
                b = np.asarray(s.mount.axis, float)
                col = KIND_COLOURS.get(s.kind, '#c3ccd8')
                op = 1.0 if s.enabled else 0.35
                sc.box(0.22, 0.22, 0.22).material(col, op).move(*p)
                if s.kind not in ('imu', 'magnetometer'):
                    sc.line(list(p), list(p + b * 1.4)).material(col, op)
            if m.payload is not None:
                b = np.asarray(getattr(m.payload, 'boresight', (0, 0, -1)), float)
                p = b * (half + 0.05) * np.abs(b)
                c = sc.cylinder(0.32, 0.38, 0.35, 24).material('#2a2f38')
                c.rotate_R(_R(_rot_from(np.array([0, 1.0, 0]), b))).move(*p)
                sc.line(list(p), list(p + b * 2.5)).material('#e24d8b', 0.8)
            for k, col in enumerate(AXIS_COLOURS):
                e = np.eye(3)[k] * (half[k] + 1.2)
                sc.line([0, 0, 0], list(e)).material(col)
                sc.text(f'+{"xyz"[k]}', f'color:{col}; font-size:12px; font-weight:700').move(*(e * 1.08))
        self.update()

    def _result(self):
        r = self.s.nominal
        if self.orbit_line is not None:
            self.orbit_line.delete()
            self.orbit_line = None
        if r is not None and len(r.t):
            pts = _display(r.r_eci[:: max(1, len(r.t) // 500)], np.abs(r.r_eci).max() > 1e5)
            with self.orbit:
                self.orbit_line = self.scene.polyline([[float(x) for x in p] for p in pts]).material('#b8abff')
        self.update()

    # --- time ---------------------------------------------------------------------------

    def update(self):
        r = self.s.nominal
        hide = self.s.drill_open
        if r is None or not len(r.t) or hide:
            self.body.rotate_R(_R(np.eye(3)))
            for ln, tx in self.vectors.values():
                ln.visible(False)
                tx.visible(False)
            self.hint.set_text('Hidden during a drill: the ground cannot see the attitude.' if hide
                               else 'As configured.  Drag to orbit, scroll to zoom.')
            return
        i = min(self.s.idx, len(r.t) - 1)
        t = float(r.t[i])
        T = orbit_frame(r.r_eci[i], r.v_eci[i])
        Rb = quat_to_dcm(r.q_hist[i])                  # body → ECI
        self.body.rotate_R(_R(T @ Rb))
        sun = sun_vector_eci(t, r.epoch_jd)
        vecs = {'sun': T @ sun, 'nadir': np.array([0, 0, -1.0]), 'vel': T @ (r.v_eci[i] / np.linalg.norm(r.v_eci[i]))}
        if len(getattr(r, 'B_body_hist', ())) > i:
            B = Rb @ r.B_body_hist[i]
            if np.linalg.norm(B) > 0:
                vecs['field'] = T @ (B / np.linalg.norm(B))
        reach = 4.2
        for key, (ln, tx) in self.vectors.items():
            d = vecs.get(key)
            if d is None:
                ln.visible(False)
                tx.visible(False)
                continue
            d = d / np.linalg.norm(d)
            ln.rotate_R(_R(_rot_from(np.array([1.0, 0, 0]), d))).scale(reach)
            tx.move(*(d * (reach + 0.3)))
            ln.visible(True)
            tx.visible(True)
        self.sat.move(*[float(x) for x in _display(r.r_eci[i:i + 1], np.abs(r.r_eci).max() > 1e5)[0]])
        self.orbit_sun.rotate_R(_R(_rot_from(np.array([1.0, 0, 0]), sun))).scale(2.2)
        self.hint.set_text(f't = {t / 60:.1f} min · ' + ('inertial frame, Earth to scale, altitude ×4'
                           if self.mode == 'orbit' else 'frame: along-track x, orbit-normal y, zenith z'))

    def set_mode(self, mode: str):
        self.mode = mode
        self.body.visible(mode == 'bus')
        self.world.visible(mode == 'bus')
        self.orbit.visible(mode == 'orbit')
        if mode == 'orbit':
            self.scene.move_camera(x=2.1, y=-2.1, z=1.5, look_at_x=0, look_at_y=0, look_at_z=0)
            self.update()
        else:
            self.scene.move_camera(x=3.9, y=-4.6, z=2.9, look_at_x=0, look_at_y=0, look_at_z=0)

    def _clicked(self, e):
        faces = [h.object_name[5:] for h in e.hits if (h.object_name or '').startswith('face:')]
        if not faces:
            return
        if self.place is None:
            ui.notify(f'{faces[0]} face.  Choose what to place (Actuators or Sensors panel), then click a face.',
                      position='bottom')
            return
        if self.on_place is not None:
            self.on_place(self.place, faces[0])
