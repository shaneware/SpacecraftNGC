"""
Disturbance torques: the environment pushing on the bus.

Every attitude-control design starts from them.  Their sum over an orbit is
the momentum the wheels must store and the magnetorquers must dump, so they
size the actuators; their fluctuation sets how hard the controller works to
hold a target.

Sizes measured on the reference 6U CubeSat (0.24 × 0.10 × 0.34 m, 8 kg) holding
an inertial attitude for one orbit (RMS):

  gravity gradient   ~1e-7 N·m      3μ/r³ · (I_max − I_min) · sin 2θ / 2.  Pulls the
                                    long (minimum-inertia) axis toward the local
                                    vertical.  Falls off as 1/r³; nearly constant in LEO.
  residual dipole    ~2e-6 N·m      m_res × B.  The bus's own magnetism (current loops,
                                    magnetized parts) against Earth's field.  The
                                    largest torque on this CubeSat; cut by careful
                                    harness routing and magnetic cleanliness.  Mostly
                                    cyclic over an orbit, so it stores less momentum
                                    than its size suggests.
  aerodynamic        ~7e-8 (500 km) ½ρv²·Cd·A acting at the centre of pressure, offset
                     ~4e-7 (400 km) from the centre of mass.  Density rises ~10× per
                                    100 km going down and ~10× from solar minimum to
                                    maximum, so it dominates low orbits.
  solar radiation    ~1e-8 N·m      Sunlight's momentum (4.56 µN/m² at 1 AU) at the
                                    centre of pressure; zero in eclipse.  Small in LEO,
                                    dominant above ~1000 km.

A symmetric box with its centre of mass at the geometric centre feels no
aerodynamic or solar torque: every face's push is balanced.  The torque comes
from the CG offset, which is why mechanical engineers track it and deployers
bound it.

Facet model: the surface is a set of flat plates (SpacecraftProperties.facets);
a plate facing the flow or the Sun is pushed at its centre.  Self-shadowing is
ignored (exact for a convex box; an approximation once arrays are added).

To add a disturbance: write torque(geom, r, v, R, B_body, sun_eci, sunlit) and
append a Disturbance to DISTURBANCES.
"""

from typing import Callable, NamedTuple

import numpy as np

from .atmosphere import DRAG_COEFFICIENT, OMEGA_EARTH, density
from .orbit import MU_EARTH
from ..utils.quaternions import cross3

SOLAR_PRESSURE = 4.56e-6   # N/m²: solar flux 1361 W/m² ÷ c, at 1 AU


class BusGeometry:
    """What the disturbance models need from the bus, precomputed once per run."""

    def __init__(self, bus):
        self.I = bus.I
        self.normals, self.areas, self.centres = bus.facets()
        self.centres_x_normals = np.cross(self.centres, self.normals)
        self.m_res = np.asarray(bus.residual_dipole_Am2, float)
        self.specular, self.diffuse = bus.specular, bus.diffuse


def gravity_gradient(g: BusGeometry, r, v, R, B_body, sun_eci, sunlit) -> np.ndarray:
    """τ = 3μ/r³ · r̂ × (I r̂), r̂ the nadir-to-zenith unit vector in body axes."""
    rn = np.sqrt(r @ r)
    rb = R.T @ (r / rn)
    return (3.0 * MU_EARTH / rn**3) * cross3(rb, g.I @ rb)


def residual_dipole(g: BusGeometry, r, v, R, B_body, sun_eci, sunlit) -> np.ndarray:
    """τ = m_res × B."""
    return cross3(g.m_res, B_body)


def aerodynamic(g: BusGeometry, r, v, R, B_body, sun_eci, sunlit) -> np.ndarray:
    """
    Each windward plate i (n_i·v̂ > 0) takes F_i = −½ρ|v|²·Cd·A_i(n_i·v̂)·v̂ at its centre c_i:
        τ = Σ c_i × F_i = −½ρ|v|²Cd · (Σ w_i c_i) × v̂,   w_i = A_i max(0, n_i·v̂)
    v is the velocity relative to the co-rotating atmosphere.
    """
    v_rel = v - cross3(OMEGA_EARTH, r)
    speed = np.sqrt(v_rel @ v_rel)
    if speed == 0.0:
        return np.zeros(3)
    vb = R.T @ (v_rel / speed)
    w = g.areas * np.maximum(g.normals @ vb, 0.0)
    return -(0.5 * density(r) * DRAG_COEFFICIENT * speed * speed) * cross3(w @ g.centres, vb)


def solar_radiation(g: BusGeometry, r, v, R, B_body, sun_eci, sunlit) -> np.ndarray:
    """
    Each lit plate (cos θ_i = n_i·ŝ > 0, ŝ toward the Sun) takes
        F_i = −P·A_i cos θ_i [(1 − ρs) ŝ + 2(ρs cos θ_i + ρd/3) n_i]
    at its centre: absorbed and diffusely scattered light push along the
    sunlight; mirror-like and diffuse reflection push along the plate normal.
    """
    if not sunlit:
        return np.zeros(3)
    sb = R.T @ sun_eci
    cos = np.maximum(g.normals @ sb, 0.0)
    w = g.areas * cos
    along_sun = (1.0 - g.specular) * cross3(w @ g.centres, sb)
    along_normal = 2.0 * ((w * (g.specular * cos + g.diffuse / 3.0)) @ g.centres_x_normals)
    return -SOLAR_PRESSURE * (along_sun + along_normal)


class Disturbance(NamedTuple):
    key: str
    label: str
    torque: Callable
    topic: str = 'disturbance_torques'


DISTURBANCES: tuple[Disturbance, ...] = (
    Disturbance('gravity_gradient', 'Gravity gradient', gravity_gradient),
    Disturbance('residual_dipole', 'Residual magnetic dipole', residual_dipole),
    Disturbance('aerodynamic', 'Aerodynamic (CG offset)', aerodynamic),
    Disturbance('solar_radiation', 'Solar radiation pressure', solar_radiation),
)
DISTURBANCE_KEYS = tuple(d.key for d in DISTURBANCES)
_BY_KEY = {d.key: d for d in DISTURBANCES}


def disturbance(key: str) -> Disturbance:
    return _BY_KEY[key]
