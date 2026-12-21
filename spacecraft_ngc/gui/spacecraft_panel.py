"""
Spacecraft configuration panel — bus mass properties, solar faces, and
magnetorquer placement.  Titles and the 3D bus drawing follow the configured
bus (name and dimensions), so other box-shaped buses need no panel changes.
"""

import tkinter as tk
from tkinter import ttk
import numpy as np
import matplotlib
matplotlib.use('TkAgg')
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from ..physics.magnetorquer import TorqueRod, MagnetorquerAssembly, FACE_NORMALS
from ..physics.attitude import SpacecraftProperties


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
                 sc_props: SpacecraftProperties, **kwargs):
        super().__init__(parent, **kwargs)
        self.assembly = assembly
        self.sc_props = sc_props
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
        ttk.Label(self, text=f"{self.sc_props.name} Configuration",
                  font=('Helvetica', 11, 'bold')).pack(fill='x', pady=(0, 4))

        # 3D bus view
        self._build_bus_canvas()

        ttk.Separator(self, orient='horizontal').pack(fill='x', pady=6)

        # Spacecraft mass properties
        self._build_mass_props()

        ttk.Separator(self, orient='horizontal').pack(fill='x', pady=6)

        # Solar panel face assignment
        self._build_solar_panel_section()

        ttk.Separator(self, orient='horizontal').pack(fill='x', pady=6)

        # Magnetorquer placement
        self._build_torquerods_section()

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

        self._bus_canvas.draw() if hasattr(self, '_bus_canvas') else None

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
        frame = ttk.LabelFrame(self, text="Mass Properties")
        frame.pack(fill='x', padx=2, pady=2)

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

        # Inertia display (read-only)
        self._inertia_label = ttk.Label(frame, text="", font=('Courier', 8))
        self._inertia_label.pack(fill='x', padx=4, pady=(4, 2))
        self._update_sc_props()

    def _update_sc_props(self):
        self.sc_props.mass_kg   = self._mass_vars['mass_kg'].get()
        self.sc_props.length_x  = self._mass_vars['length_x'].get()
        self.sc_props.length_y  = self._mass_vars['length_y'].get()
        self.sc_props.length_z  = self._mass_vars['length_z'].get()
        I = self.sc_props.I
        self._inertia_label.config(
            text=f"Ixx={I[0,0]*1e3:.2f}  Iyy={I[1,1]*1e3:.2f}  Izz={I[2,2]*1e3:.2f}  (g·m²)"
        )

    def _build_solar_panel_section(self):
        """Checkboxes to designate which faces carry solar panels."""
        frame = ttk.LabelFrame(self, text="Solar Panels  (select faces with cells)")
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

    def get_solar_panel_normals(self) -> list:
        """Return list of outward normal vectors (in body frame) for checked solar faces."""
        normals = []
        for face, var in self._solar_vars.items():
            if var.get():
                normals.append(FACE_NORMALS[face].copy())
        return normals

    def _build_torquerods_section(self):
        frame = ttk.LabelFrame(self, text="Torque Rods  (click bus above to add)")
        frame.pack(fill='both', expand=True, padx=2, pady=2)

        # Listbox of current rods
        list_frame = ttk.Frame(frame)
        list_frame.pack(fill='both', expand=True, padx=4, pady=4)

        scroll = ttk.Scrollbar(list_frame)
        scroll.pack(side='right', fill='y')
        self._rod_listbox = tk.Listbox(
            list_frame, yscrollcommand=scroll.set,
            bg=BG2, fg=TEXT, selectbackground=ACCENT, height=5,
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

    def refresh(self):
        """Redraw the rod list and bus after the assembly changed."""
        self._refresh_rod_list()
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


# ---------------------------------------------------------------------------
# Utility: generate box face vertices for 3D drawing
# ---------------------------------------------------------------------------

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
