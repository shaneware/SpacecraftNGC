"""
Spacecraft configuration panel — bus mass properties, solar faces, and the
placement of magnetorquers, reaction wheels and sensors.  Titles and the 3D bus
drawing follow the configured bus (name and dimensions), so other box-shaped
buses need no panel changes.
"""

import tkinter as tk
from dataclasses import replace
from tkinter import ttk
import numpy as np
import matplotlib
matplotlib.use('TkAgg')
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from ..catalog import products_of
from ..physics.magnetorquer import TorqueRod, MagnetorquerAssembly, FACE_NORMALS
from ..buses import BUS_PRESETS, apply_preset
from ..physics.attitude import SpacecraftProperties
from ..physics.reaction_wheel import ReactionWheel, WheelAssembly
from ..sensors import SENSOR_TYPES, Mount, face_mount
from .scroll_frame import ScrollFrame

GENERIC = 'Generic (no datasheet)'
SENSOR_COLORS = {'imu': '#fab387', 'magnetometer': '#cba6f7', 'star_tracker': '#f5f5ff',
                 'sun_sensor': '#f9e2af', 'css': '#f2cdcd'}
WHEEL_COLOR = '#94e2d5'


# ---------------------------------------------------------------------------
# Colour scheme
# ---------------------------------------------------------------------------
BG       = '#1e1e2e'
BG2      = '#2a2a3e'
ACCENT   = '#89b4fa'
TEXT     = '#cdd6f4'
GREEN    = '#a6e3a1'
RED      = '#f38ba8'
YELLOW   = '#f9e2af'
SUBTEXT  = '#6c7086'

FACE_COLORS = {
    '+X': '#ff7675', '-X': '#fd79a8',
    '+Y': '#55efc4', '-Y': '#00b894',
    '+Z': '#74b9ff', '-Z': '#0984e3',
}

AXIS_LABELS = ['+X', '-X', '+Y', '-Y', '+Z', '-Z',
               'Internal X', 'Internal Y', 'Internal Z']


class SpacecraftPanel(ttk.Frame):
    """
    Left-panel tab: configure the bus geometry and magnetorquer placement.
    """

    def __init__(self, parent, assembly: MagnetorquerAssembly,
                 sc_props: SpacecraftProperties, wheels: WheelAssembly = None,
                 sensors: list = None, on_sensors_change=None, **kwargs):
        super().__init__(parent, **kwargs)
        self.assembly = assembly
        self.sc_props = sc_props
        self.wheels = wheels if wheels is not None else WheelAssembly()
        self.sensors = sensors if sensors is not None else []
        self.on_sensors_change = on_sensors_change or (lambda: None)
        self._rod_vars = {}   # checkbox vars keyed by location label

        # Solar panel face checkboxes — keyed by face name ('+X', '-Y', etc.)
        self._solar_vars: dict[str, tk.BooleanVar] = {}

        self._build_ui()

    # ------------------------------------------------------------------
    # UI construction
    # ------------------------------------------------------------------

    def _build_ui(self):
        self.configure(padding=4)

        # Title
        self._title = ttk.Label(self, text=f"{self.sc_props.name} Configuration",
                                font=('Helvetica', 11, 'bold'))
        self._title.pack(fill='x', pady=(0, 4))

        # 3D bus view
        self._build_bus_canvas()

        body = ScrollFrame(self)
        body.pack(fill='both', expand=True)
        self._body = body.inner

        self._build_mass_props()
        self._build_solar_panel_section()
        self._build_torquerods_section()
        self._build_wheels_section()
        self._build_sensors_section()
        self._draw_bus()

    def _build_bus_canvas(self):
        """Embed a small matplotlib 3D view of the bus."""
        frame = ttk.LabelFrame(self, text="Bus Geometry (click face to add rod)")
        frame.pack(fill='x', padx=2, pady=2)

        fig = Figure(figsize=(3.0, 2.2), dpi=80, facecolor=BG)
        self._bus_fig = fig
        self._bus_ax  = fig.add_subplot(111, projection='3d',
                                         facecolor=BG)
        self._draw_bus()

        canvas = FigureCanvasTkAgg(fig, master=frame)
        canvas.get_tk_widget().pack(fill='both', expand=True)
        canvas.mpl_connect('button_press_event', self._on_bus_click)
        self._bus_canvas = canvas

    def _draw_bus(self):
        ax = self._bus_ax
        ax.clear()

        L, W, H = self.sc_props.length_x, self.sc_props.length_y, self.sc_props.length_z
        ax.set_facecolor(BG)

        # Draw box faces — colour encodes what's on each face:
        #   magnetorquer only  → face colour, solid
        #   solar panel only   → yellow tint, thick gold edge
        #   both               → face colour + gold edge
        #   neither            → dark grey
        verts = _box_faces(L, W, H)
        face_names = ['+Y', '-Y', '+Z', '-Z', '+X', '-X']  # order matches _box_faces
        solar_faces = {f for f, v in self._solar_vars.items() if v.get()} \
            if self._solar_vars else set()
        for verts_face, fname in zip(verts, face_names):
            has_rod   = any(r.location.startswith(fname) for r in self.assembly.rods)
            has_solar = fname in solar_faces
            if has_rod and has_solar:
                color, alpha, edge, lw = FACE_COLORS[fname], 0.90, '#f9e2af', 2.0
            elif has_rod:
                color, alpha, edge, lw = FACE_COLORS[fname], 0.85, '#aaaacc', 0.5
            elif has_solar:
                color, alpha, edge, lw = '#f9e2af',          0.55, '#f9e2af', 2.0
            else:
                color, alpha, edge, lw = '#444466',          0.30, '#555577', 0.5
            poly = Poly3DCollection([verts_face], alpha=alpha, facecolor=color,
                                    edgecolor=edge, linewidths=lw)
            ax.add_collection3d(poly)

        # Small sun marker on solar-panel face centres
        face_centres = {
            '+Y': ( 0,  W/2,   0), '-Y': ( 0, -W/2,  0),
            '+Z': ( 0,   0,  H/2), '-Z': ( 0,   0, -H/2),
            '+X': (L/2,  0,   0), '-X': (-L/2,  0,  0),
        }
        for fname in solar_faces:
            cx, cy, cz = face_centres[fname]
            ax.text(cx, cy, cz, '☀', color=YELLOW, fontsize=8, ha='center', va='center')

        # Draw internal rods as arrows
        for rod in self.assembly.rods:
            if rod.location.startswith('Internal'):
                ax.quiver(0, 0, 0,
                          rod.axis_body[0] * L/2,
                          rod.axis_body[1] * W/2,
                          rod.axis_body[2] * H/2,
                          color=YELLOW, linewidth=2, arrow_length_ratio=0.3)

        # Reaction wheels: arrow along the spin axis from the mount point
        for w in self.wheels.wheels:
            p, a = w.position_body, w.axis_body * min(L, W, H) * 0.45
            ax.quiver(*p, *a, color=WHEEL_COLOR, linewidth=2.5, arrow_length_ratio=0.25)

        # Sensors: dot at the mount point, arrow along the boresight
        for s in self.sensors:
            p, b = s.mount.position, s.mount.axis * min(L, W, H) * 0.5
            color = SENSOR_COLORS.get(s.kind, TEXT)
            ax.scatter(*p, color=color, s=22 if s.enabled else 8, depthshade=False)
            ax.quiver(*p, *b, color=color, linewidth=1, arrow_length_ratio=0.3,
                      alpha=1.0 if s.enabled else 0.3)
            ax.text(*(p + b * 1.1), s.name.split()[0][:4], color=color, fontsize=6)

        # Axis labels
        ax.set_xlim(-L/2, L/2);  ax.set_xlabel('X', color=TEXT, fontsize=7)
        ax.set_ylim(-W/2, W/2);  ax.set_ylabel('Y', color=TEXT, fontsize=7)
        ax.set_zlim(-H/2, H/2);  ax.set_zlabel('Z', color=TEXT, fontsize=7)
        ax.tick_params(colors=SUBTEXT, labelsize=6)
        for pane in [ax.xaxis.pane, ax.yaxis.pane, ax.zaxis.pane]:
            pane.fill = False
            pane.set_edgecolor(SUBTEXT)
        ax.set_title(self.sc_props.name, color=TEXT, fontsize=9, pad=2)
        ax.view_init(elev=20, azim=-50)

        if hasattr(self, '_bus_canvas'):
            self._bus_canvas.draw()

    def _on_bus_click(self, event):
        """Detect clicks near a face label and toggle a rod (simplified)."""
        # We can't easily hit-test faces in matplotlib 3D, so we use a popup
        self._show_face_selector()

    def _show_face_selector(self):
        """Show a dialog to select which face/axis to add a rod on."""
        dlg = tk.Toplevel(self)
        dlg.title("Add / Remove Magnetorquer")
        dlg.configure(bg=BG)
        dlg.resizable(False, False)

        ttk.Label(dlg, text="Select placement:").pack(padx=10, pady=(10, 4))

        sel_var = tk.StringVar(value='+X face')
        options = [f"{f} face" for f in FACE_NORMALS.keys()] + \
                  ['Internal X-axis', 'Internal Y-axis', 'Internal Z-axis']
        cb = ttk.Combobox(dlg, textvariable=sel_var, values=options, state='readonly', width=20)
        cb.pack(padx=10, pady=4)

        ttk.Label(dlg, text="Max dipole moment (A·m²):").pack(padx=10, pady=(8, 2))
        m_var = tk.DoubleVar(value=0.2)
        ttk.Entry(dlg, textvariable=m_var, width=10).pack(padx=10)

        def add_rod():
            loc = sel_var.get()
            m_max = float(m_var.get())
            # Determine axis
            if 'face' in loc:
                face = loc.split(' ')[0]
                axis = FACE_NORMALS[face].copy()
            else:
                direction = loc.split('Internal ')[1].replace('-axis', '')
                axes = {'X': np.array([1., 0., 0.]),
                        'Y': np.array([0., 1., 0.]),
                        'Z': np.array([0., 0., 1.])}
                axis = axes[direction]
            rod = TorqueRod(location=loc, axis_body=axis, m_max=m_max)
            self.assembly.add_rod(rod)
            self.refresh()
            dlg.destroy()

        def remove_existing():
            # Remove rod by index from listbox selection
            sel = self._rod_listbox.curselection()
            if sel:
                self.assembly.remove_rod(sel[0])
                self.refresh()
            dlg.destroy()

        btn_frame = ttk.Frame(dlg)
        btn_frame.pack(pady=10, padx=10, fill='x')
        ttk.Button(btn_frame, text="Add Rod", command=add_rod).pack(side='left', padx=4)
        ttk.Button(btn_frame, text="Remove Selected", command=remove_existing).pack(side='left', padx=4)
        ttk.Button(btn_frame, text="Cancel", command=dlg.destroy).pack(side='right', padx=4)

    def _build_mass_props(self):
        frame = ttk.LabelFrame(self._body, text="Bus and Mass Properties")
        frame.pack(fill='x', padx=2, pady=2)

        row = ttk.Frame(frame)
        row.pack(fill='x', padx=4, pady=(2, 3))
        ttk.Label(row, text="Bus preset", width=14).pack(side='left')
        self._preset_var = tk.StringVar(value=self.sc_props.name if self.sc_props.name in BUS_PRESETS else '')
        preset = ttk.Combobox(row, textvariable=self._preset_var, values=list(BUS_PRESETS),
                              state='readonly', width=18)
        preset.pack(side='left')
        preset.bind('<<ComboboxSelected>>', lambda e: self._apply_preset(self._preset_var.get()))

        props = [
            ("Mass (kg)",   'mass_kg',    self.sc_props.mass_kg),
            ("Length X (m)", 'length_x',  self.sc_props.length_x),
            ("Length Y (m)", 'length_y',  self.sc_props.length_y),
            ("Length Z (m)", 'length_z',  self.sc_props.length_z),
        ]
        self._mass_vars = {}
        for label, attr, default in props:
            row = ttk.Frame(frame)
            row.pack(fill='x', padx=4, pady=1)
            ttk.Label(row, text=label, width=14).pack(side='left')
            var = tk.DoubleVar(value=default)
            self._mass_vars[attr] = var
            ent = ttk.Entry(row, textvariable=var, width=8)
            ent.pack(side='left')
            ent.bind('<Return>', lambda e: self._update_sc_props())
            ent.bind('<FocusOut>', lambda e: self._update_sc_props())

        self._vector_vars = {}
        for label, attr in (("CG offset (m)", 'cg_offset_m'), ("Residual dipole (A·m²)", 'residual_dipole_Am2')):
            row = ttk.Frame(frame)
            row.pack(fill='x', padx=4, pady=1)
            ttk.Label(row, text=label, width=20).pack(side='left')
            var = tk.StringVar(value=_vec_text(getattr(self.sc_props, attr)))
            self._vector_vars[attr] = var
            ent = ttk.Entry(row, textvariable=var, width=18)
            ent.pack(side='left')
            ent.bind('<Return>', lambda e: self._update_sc_props())
            ent.bind('<FocusOut>', lambda e: self._update_sc_props())
        ttk.Label(frame, text="  x, y, z in body axes; both drive disturbance torques",
                  font=('Helvetica', 7)).pack(fill='x', padx=4)

        # Inertia display (read-only)
        self._inertia_label = ttk.Label(frame, text="", font=('Courier', 8))
        self._inertia_label.pack(fill='x', padx=4, pady=(4, 2))
        self._update_sc_props()

    def _update_sc_props(self):
        self.sc_props.mass_kg   = self._mass_vars['mass_kg'].get()
        self.sc_props.length_x  = self._mass_vars['length_x'].get()
        self.sc_props.length_y  = self._mass_vars['length_y'].get()
        self.sc_props.length_z  = self._mass_vars['length_z'].get()
        for attr, var in self._vector_vars.items():
            try:
                v = tuple(float(x) for x in var.get().split(','))
                if len(v) != 3:
                    raise ValueError
                setattr(self.sc_props, attr, v)
            except ValueError:
                var.set(_vec_text(getattr(self.sc_props, attr)))   # reject: restore the last good value
        I = self.sc_props.I
        self._inertia_label.config(
            text=f"Ixx={I[0,0]*1e3:.2f}  Iyy={I[1,1]*1e3:.2f}  Izz={I[2,2]*1e3:.2f}  (g·m²)"
        )

    def _build_solar_panel_section(self):
        """Checkboxes to designate which faces carry solar panels."""
        frame = ttk.LabelFrame(self._body, text="Solar Panels  (select faces with cells)")
        frame.pack(fill='x', padx=2, pady=2)

        ttk.Label(frame,
                  text="Checked faces contribute to solar power generation.\n"
                       "Yellow highlight on bus = solar face.",
                  font=('Helvetica', 8), justify='left').pack(fill='x', padx=4, pady=(4, 2))

        grid = ttk.Frame(frame)
        grid.pack(fill='x', padx=4, pady=(2, 4))

        # Default: +Z and -Z faces have solar panels
        defaults = {'+Z': True, '-Z': True}
        faces = list(FACE_NORMALS.keys())   # ['+X', '-X', '+Y', '-Y', '+Z', '-Z']
        for i, face in enumerate(faces):
            var = tk.BooleanVar(value=defaults.get(face, False))
            self._solar_vars[face] = var
            cb = ttk.Checkbutton(
                grid, text=f"{face} face",
                variable=var,
                command=self._draw_bus    # redraw bus to show updated highlights
            )
            cb.grid(row=i // 3, column=i % 3, sticky='w', padx=4, pady=1)

    def set_solar_panel_normals(self, normals):
        """Check the faces whose outward normals are in `normals` (each must be a face normal)."""
        normals = [np.asarray(n, float) for n in normals]
        for n in normals:
            if not any(np.allclose(n, fn) for fn in FACE_NORMALS.values()):
                raise ValueError(f"solar array normal {n} is not a bus face; this panel shows face arrays only")
        for face, var in self._solar_vars.items():
            var.set(any(np.allclose(FACE_NORMALS[face], n) for n in normals))
        self._draw_bus()

    def get_solar_panel_normals(self) -> list:
        """Return list of outward normal vectors (in body frame) for checked solar faces."""
        normals = []
        for face, var in self._solar_vars.items():
            if var.get():
                normals.append(FACE_NORMALS[face].copy())
        return normals

    def _build_torquerods_section(self):
        frame = ttk.LabelFrame(self._body, text="Torque Rods  (click bus above to add)")
        frame.pack(fill='x', padx=2, pady=2)

        # Listbox of current rods
        list_frame = ttk.Frame(frame)
        list_frame.pack(fill='both', expand=True, padx=4, pady=4)

        scroll = ttk.Scrollbar(list_frame)
        scroll.pack(side='right', fill='y')
        self._rod_listbox = tk.Listbox(
            list_frame, yscrollcommand=scroll.set,
            bg=BG2, fg=TEXT, selectbackground=ACCENT, height=4,
            font=('Courier', 8)
        )
        self._rod_listbox.pack(fill='both', expand=True)
        scroll.config(command=self._rod_listbox.yview)

        btn_row = ttk.Frame(frame)
        btn_row.pack(fill='x', padx=4, pady=(0, 4))
        ttk.Button(btn_row, text="+ Add", width=8,
                   command=self._show_face_selector).pack(side='left', padx=2)
        ttk.Button(btn_row, text="− Remove", width=8,
                   command=self._remove_selected_rod).pack(side='left', padx=2)
        ttk.Button(btn_row, text="Clear All", width=8,
                   command=self._clear_rods).pack(side='left', padx=2)

        self._refresh_rod_list()

    def _apply_preset(self, name: str):
        apply_preset(self.sc_props, name)
        self.refresh()

    def _load_bus_fields(self):
        for attr, var in self._mass_vars.items():
            var.set(getattr(self.sc_props, attr))
        for attr, var in self._vector_vars.items():
            var.set(_vec_text(getattr(self.sc_props, attr)))
        self._preset_var.set(self.sc_props.name if self.sc_props.name in BUS_PRESETS else '')
        self._title.config(text=f"{self.sc_props.name} Configuration")
        self._update_sc_props()

    def refresh(self):
        """Redraw everything after the bus, rods, wheels or sensors changed."""
        self._load_bus_fields()
        self._refresh_rod_list()
        self._refresh_wheel_list()
        self._refresh_sensor_list()
        self._draw_bus()

    def _refresh_rod_list(self):
        self._rod_listbox.delete(0, 'end')
        for rod in self.assembly.rods:
            ax = rod.axis_body
            self._rod_listbox.insert(
                'end',
                f"{rod.location:18s}  m={rod.m_max:.2f} A·m²  "
                f"axis=[{ax[0]:+.1f},{ax[1]:+.1f},{ax[2]:+.1f}]"
            )

    def _remove_selected_rod(self):
        sel = self._rod_listbox.curselection()
        if sel:
            self.assembly.remove_rod(sel[0])
            self.refresh()

    def _clear_rods(self):
        self.assembly.clear()
        self.refresh()

    # ------------------------------------------------------------------
    # Reaction wheels
    # ------------------------------------------------------------------

    def _listbox(self, frame, height):
        lb = tk.Listbox(frame, bg=BG2, fg=TEXT, selectbackground=ACCENT, height=height,
                        font=('Courier', 8), exportselection=False)
        lb.pack(fill='x', padx=4, pady=4)
        return lb

    def _build_wheels_section(self):
        frame = ttk.LabelFrame(self._body, text="Reaction Wheels")
        frame.pack(fill='x', padx=2, pady=2)
        self._wheel_listbox = self._listbox(frame, 3)
        btn_row = ttk.Frame(frame)
        btn_row.pack(fill='x', padx=4, pady=(0, 4))
        ttk.Button(btn_row, text="+ Add Wheel", command=self._show_wheel_dialog).pack(side='left', padx=2)
        ttk.Button(btn_row, text="− Remove Wheel", command=self._remove_selected_wheel).pack(side='left', padx=2)
        self._refresh_wheel_list()

    def _refresh_wheel_list(self):
        self._wheel_listbox.delete(0, 'end')
        for w in self.wheels.wheels:
            a = w.axis_body
            self._wheel_listbox.insert(
                'end', f"{w.location:16s} {w.product.split()[-1]}  h≤{w.h_max:.3f} N·m·s  "
                       f"τ≤{w.tau_max*1e3:.0f} mN·m  axis=[{a[0]:+.0f},{a[1]:+.0f},{a[2]:+.0f}]")

    def _show_wheel_dialog(self):
        dlg = tk.Toplevel(self)
        dlg.title("Add Reaction Wheel")
        dlg.configure(bg=BG)
        dlg.resizable(False, False)
        grid = ttk.Frame(dlg, padding=10)
        grid.pack()
        ttk.Label(grid, text="Spin axis:").grid(row=0, column=0, sticky='w', pady=2)
        axis_var = tk.StringVar(value='Internal X-axis')
        ttk.Combobox(grid, textvariable=axis_var, state='readonly', width=20,
                     values=[f'Internal {a}-axis' for a in ('X', 'Y', 'Z')]).grid(row=0, column=1, padx=4)
        ttk.Label(grid, text="Product:").grid(row=1, column=0, sticky='w', pady=2)
        prod_var = tk.StringVar(value=products_of('wheel')[0])
        ttk.Combobox(grid, textvariable=prod_var, state='readonly', width=32,
                     values=products_of('wheel')).grid(row=1, column=1, padx=4)

        def add():
            loc = axis_var.get()
            axis = np.eye(3)['XYZ'.index(loc.split()[1][0])]
            self.wheels.add_wheel(ReactionWheel.from_datasheet(prod_var.get(), loc, axis))
            self.refresh()
            dlg.destroy()

        btns = ttk.Frame(dlg)
        btns.pack(pady=10, padx=10, fill='x')
        ttk.Button(btns, text="Add Wheel", command=add).pack(side='left', padx=4)
        ttk.Button(btns, text="Cancel", command=dlg.destroy).pack(side='right', padx=4)

    def _remove_selected_wheel(self):
        sel = self._wheel_listbox.curselection()
        if sel:
            self.wheels.remove_wheel(sel[0])
            self.refresh()

    # ------------------------------------------------------------------
    # Sensors
    # ------------------------------------------------------------------

    def _build_sensors_section(self):
        frame = ttk.LabelFrame(self._body, text="Sensors  (error models on Sim Config → Sensors)")
        frame.pack(fill='x', padx=2, pady=2)
        self._sensor_listbox = self._listbox(frame, 4)
        btn_row = ttk.Frame(frame)
        btn_row.pack(fill='x', padx=4, pady=(0, 4))
        ttk.Button(btn_row, text="+ Add Sensor", command=lambda: self._show_sensor_dialog(None)
                   ).pack(side='left', padx=2)
        ttk.Button(btn_row, text="Edit Placement", command=self._edit_selected_sensor
                   ).pack(side='left', padx=2)
        ttk.Button(btn_row, text="− Remove Sensor", command=self._remove_selected_sensor
                   ).pack(side='left', padx=2)
        self._refresh_sensor_list()

    def _refresh_sensor_list(self):
        self._sensor_listbox.delete(0, 'end')
        for s in self.sensors:
            p, b = s.mount.position, s.mount.axis
            self._sensor_listbox.insert(
                'end', f"{'✓' if s.enabled else '✗'} {s.name:13s} {s.product:30s} "
                       f"@({p[0]:+.2f},{p[1]:+.2f},{p[2]:+.2f}) m  bore=[{b[0]:+.1f},{b[1]:+.1f},{b[2]:+.1f}]")

    def _edit_selected_sensor(self):
        sel = self._sensor_listbox.curselection()
        if sel:
            self._show_sensor_dialog(sel[0])

    def _remove_selected_sensor(self):
        sel = self._sensor_listbox.curselection()
        if sel:
            self.sensors.pop(sel[0])
            self.refresh()
            self.on_sensors_change()

    def _show_sensor_dialog(self, index):
        """Add a sensor (index None) or move an existing one."""
        existing = self.sensors[index] if index is not None else None
        lengths = (self.sc_props.length_x, self.sc_props.length_y, self.sc_props.length_z)
        types = {cls.label: cls for cls in SENSOR_TYPES}

        dlg = tk.Toplevel(self)
        dlg.title("Edit Sensor Placement" if existing else "Add Sensor")
        dlg.configure(bg=BG)
        dlg.resizable(False, False)
        grid = ttk.Frame(dlg, padding=10)
        grid.pack()

        def row(label, widget, r):
            ttk.Label(grid, text=label).grid(row=r, column=0, sticky='w', pady=2)
            widget.grid(row=r, column=1, columnspan=3, sticky='ew', padx=4)

        type_var = tk.StringVar(value=existing.label if existing else SENSOR_TYPES[0].label)
        type_cb = ttk.Combobox(grid, textvariable=type_var, values=list(types), state='readonly',
                               width=28)
        if existing:
            type_cb.config(state='disabled')
        row("Sensor type:", type_cb, 0)

        prod_var = tk.StringVar()
        prod_cb = ttk.Combobox(grid, textvariable=prod_var, state='readonly', width=34)
        row("Product:", prod_cb, 1)

        name_var = tk.StringVar()
        row("Name:", ttk.Entry(grid, textvariable=name_var, width=20), 2)

        loc_var = tk.StringVar()
        loc_cb = ttk.Combobox(grid, textvariable=loc_var, state='readonly', width=20,
                              values=[f"{f} face" for f in FACE_NORMALS] + ['Internal'])
        row("Location:", loc_cb, 3)

        pos_vars = [tk.DoubleVar() for _ in range(3)]
        bore_vars = [tk.DoubleVar() for _ in range(3)]
        for r, (label, vars_) in enumerate((("Position x, y, z (m):", pos_vars),
                                            ("Boresight x, y, z:", bore_vars)), start=4):
            ttk.Label(grid, text=label).grid(row=r, column=0, sticky='w', pady=2)
            for c, v in enumerate(vars_):
                ttk.Entry(grid, textvariable=v, width=7).grid(row=r, column=1 + c, padx=2)

        def set_mount(mount):
            loc_var.set(mount.location if mount.location in loc_cb['values'] else 'Internal')
            for v, x in zip(pos_vars, mount.position_m):
                v.set(round(float(x), 4))
            for v, x in zip(bore_vars, mount.boresight):
                v.set(round(float(x), 4))

        def on_type(*_):
            cls = types[type_var.get()]
            products = products_of(cls.kind) + [GENERIC]
            prod_cb.config(values=products)
            prod_var.set(existing.product if existing else products[0])
            if not existing:
                taken = {s.name for s in self.sensors}
                name, n = cls.label.split(' (')[0], 2
                while name in taken:
                    name, n = f"{cls.label.split(' (')[0]} {n}", n + 1
                name_var.set(name)

        def on_location(*_):
            loc = loc_var.get()
            if loc.endswith('face'):
                set_mount(face_mount(loc.split()[0], lengths))

        type_cb.bind('<<ComboboxSelected>>', on_type)
        loc_cb.bind('<<ComboboxSelected>>', on_location)
        on_type()
        if existing:
            name_var.set(existing.name)
            set_mount(existing.mount)
        else:
            loc_var.set('+X face')
            on_location()

        def save():
            mount = Mount(location=loc_var.get() if loc_var.get() != 'Internal' else 'Internal',
                          position_m=tuple(v.get() for v in pos_vars),
                          boresight=tuple(v.get() for v in bore_vars))
            if not np.any(mount.boresight):
                return
            cls, product, name = types[type_var.get()], prod_var.get(), name_var.get().strip()
            if existing and product == existing.product:
                sensor = replace(existing, name=name, mount=mount)
            elif product == GENERIC:
                sensor = cls(name=name, product=GENERIC, mount=mount)
            else:
                sensor = cls.from_datasheet(product, mount, name=name)
            if existing:
                self.sensors[index] = sensor
            else:
                self.sensors.append(sensor)
            self.refresh()
            self.on_sensors_change()
            dlg.destroy()

        btns = ttk.Frame(dlg)
        btns.pack(pady=(0, 10), padx=10, fill='x')
        ttk.Button(btns, text="Save Sensor", command=save).pack(side='left', padx=4)
        ttk.Button(btns, text="Cancel", command=dlg.destroy).pack(side='right', padx=4)


# ---------------------------------------------------------------------------
# Utility: generate box face vertices for 3D drawing
# ---------------------------------------------------------------------------

def _vec_text(v) -> str:
    return ', '.join(f'{x:g}' for x in v)


def _box_faces(lx: float, ly: float, lz: float) -> list:
    """Return list of 4-vertex arrays for each face of a box centered at origin."""
    x, y, z = lx/2, ly/2, lz/2
    faces = [
        # +Y
        [[-x, y, -z], [ x, y, -z], [ x, y,  z], [-x, y,  z]],
        # -Y
        [[-x,-y, -z], [ x,-y, -z], [ x,-y,  z], [-x,-y,  z]],
        # +Z
        [[-x,-y,  z], [ x,-y,  z], [ x, y,  z], [-x, y,  z]],
        # -Z
        [[-x,-y, -z], [ x,-y, -z], [ x, y, -z], [-x, y, -z]],
        # +X
        [[ x,-y, -z], [ x, y, -z], [ x, y,  z], [ x,-y,  z]],
        # -X
        [[-x,-y, -z], [-x, y, -z], [-x, y,  z], [-x,-y,  z]],
    ]
    return [np.array(f) for f in faces]
