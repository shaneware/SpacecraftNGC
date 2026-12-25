"""
Two-body orbital mechanics in ECI frame.

The only force modeled here is Earth's central gravitational attraction.
This is the simplest (and oldest) orbital model — adequate for short
educational simulations where perturbations would obscure the core physics.

State vector layout (13 elements total):
  [0:3]  r   — position in ECI (m)
  [3:6]  v   — velocity in ECI (m/s)
  [6:10] q   — attitude quaternion [x,y,z,w] (body → ECI)
  [10:13] ω  — angular velocity in body frame (rad/s)

Key constants:
  μ = GM_Earth = 3.986004418e14 m³/s²
  R_Earth = 6.3781e6 m
"""

import numpy as np
from dataclasses import dataclass, field


# ---------------------------------------------------------------------------
# Physical constants
# ---------------------------------------------------------------------------
MU_EARTH  = 3.986004418e14   # gravitational parameter (m³/s²)
R_EARTH   = 6.3781e6         # mean equatorial radius (m)
# Earth's oblateness: the second zonal harmonic of the gravity field (EGM96 / WGS-84), and
# the reference radius it is defined with.  The equatorial bulge pulls an inclined orbit's
# plane round: at 500 km and 97.4° the node moves east about 1° a day, which is exactly
# what makes the orbit sun-synchronous.
J2_EARTH   = 1.08262668e-3
R_J2       = 6378137.0       # m
OMEGA_EARTH = 7.2921150e-5   # Earth rotation rate (rad/s)


# ---------------------------------------------------------------------------
# Orbital element helpers
# ---------------------------------------------------------------------------

@dataclass
class OrbitalElements:
    """Classical Keplerian orbital elements."""
    sma_km: float   = 6778.0    # semi-major axis (km)
    ecc:    float   = 0.001     # eccentricity (dimensionless)
    inc_deg: float  = 51.6      # inclination (degrees)
    raan_deg: float = 0.0       # right ascension of ascending node (degrees)
    argp_deg: float = 0.0       # argument of perigee (degrees)
    nu_deg:  float  = 0.0       # true anomaly (degrees)

    @property
    def altitude_km(self) -> float:
        return self.sma_km - R_EARTH / 1000.0

    @property
    def period_s(self) -> float:
        a = self.sma_km * 1000.0
        return 2 * np.pi * np.sqrt(a**3 / MU_EARTH)


def elements_to_eci(oe: OrbitalElements):
    """
    Convert classical Keplerian elements to ECI position and velocity.

    Returns
    -------
    r_eci : ndarray (3,)  — position in meters
    v_eci : ndarray (3,)  — velocity in m/s
    """
    a  = oe.sma_km * 1000.0
    e  = oe.ecc
    i  = np.radians(oe.inc_deg)
    Om = np.radians(oe.raan_deg)
    w  = np.radians(oe.argp_deg)
    nu = np.radians(oe.nu_deg)

    # Distance from focus
    p = a * (1 - e**2)
    r = p / (1 + e * np.cos(nu))

    # Position and velocity in perifocal (PQW) frame
    r_pqw = r * np.array([np.cos(nu), np.sin(nu), 0.0])
    v_pqw = np.sqrt(MU_EARTH / p) * np.array([-np.sin(nu), e + np.cos(nu), 0.0])

    # Rotation matrix: perifocal → ECI  (3-1-3 Euler: -Om, -i, -w)
    R = _pqw_to_eci_dcm(i, Om, w)

    r_eci = R @ r_pqw
    v_eci = R @ v_pqw
    return r_eci, v_eci


def eci_to_elements(r_eci: np.ndarray, v_eci: np.ndarray) -> dict:
    """
    Convert ECI state vectors to classical orbital elements.
    Returns a dict with keys: sma_km, ecc, inc_deg, raan_deg, argp_deg, nu_deg,
    altitude_km, period_s.
    """
    r_mag = np.linalg.norm(r_eci)
    v_mag = np.linalg.norm(v_eci)

    # Angular momentum vector
    h = np.cross(r_eci, v_eci)
    h_mag = np.linalg.norm(h)

    # Node vector
    K = np.array([0., 0., 1.])
    N = np.cross(K, h)
    N_mag = np.linalg.norm(N)

    # Eccentricity vector (points toward perigee)
    e_vec = ((v_mag**2 - MU_EARTH/r_mag) * r_eci - np.dot(r_eci, v_eci) * v_eci) / MU_EARTH
    e = np.linalg.norm(e_vec)

    # Specific energy
    energy = v_mag**2 / 2 - MU_EARTH / r_mag

    # Semi-major axis
    sma = -MU_EARTH / (2 * energy)

    # Inclination
    inc = np.arccos(np.clip(h[2] / h_mag, -1, 1))

    # RAAN
    raan = np.arccos(np.clip(N[0] / N_mag, -1, 1)) if N_mag > 1e-10 else 0.0
    if N[1] < 0:
        raan = 2*np.pi - raan

    # Argument of perigee
    argp = np.arccos(np.clip(np.dot(N, e_vec) / (N_mag * e), -1, 1)) if (N_mag > 1e-10 and e > 1e-10) else 0.0
    if e_vec[2] < 0:
        argp = 2*np.pi - argp

    # True anomaly
    nu = np.arccos(np.clip(np.dot(e_vec, r_eci) / (e * r_mag), -1, 1)) if e > 1e-10 else 0.0
    if np.dot(r_eci, v_eci) < 0:
        nu = 2*np.pi - nu

    return {
        'sma_km':   sma / 1000.0,
        'ecc':      e,
        'inc_deg':  np.degrees(inc),
        'raan_deg': np.degrees(raan),
        'argp_deg': np.degrees(argp),
        'nu_deg':   np.degrees(nu),
        'altitude_km': (sma - R_EARTH) / 1000.0,
        'period_s': 2 * np.pi * np.sqrt(sma**3 / MU_EARTH),
    }


def accel_j2(r: np.ndarray) -> np.ndarray:
    """Acceleration from J2 (m/s²), ECI with z along Earth's spin axis.

        a = −(3/2) J2 μ Re² / r⁵ · [x(1 − 5z²/r²), y(1 − 5z²/r²), z(3 − 5z²/r²)]

    About 0.012 m/s² at 500 km: a thousandth of the central term, but enough to move a
    two-body prediction tens of kilometres in an hour."""
    x, y, z = r
    r2 = x * x + y * y + z * z
    s = 5.0 * z * z / r2
    k = -1.5 * J2_EARTH * MU_EARTH * R_J2 * R_J2 / (r2 * r2 * np.sqrt(r2))
    return k * np.array([x * (1.0 - s), y * (1.0 - s), z * (3.0 - s)])


def accel_gravity(r: np.ndarray) -> np.ndarray:
    """Central term plus J2 (m/s²): the truth's gravity."""
    return -(MU_EARTH / np.linalg.norm(r) ** 3) * r + accel_j2(r)


# ---------------------------------------------------------------------------
# Equations of motion (orbital only)
# ---------------------------------------------------------------------------

def orbital_eom(t: float, state_orb: np.ndarray) -> np.ndarray:
    """
    Orbital equations of motion — two-body, no perturbations.

    Parameters
    ----------
    t : float  (unused, but required by scipy solve_ivp)
    state_orb : ndarray (6,) = [x, y, z, vx, vy, vz]  in ECI (m, m/s)

    Returns
    -------
    dstate : ndarray (6,)  derivatives
    """
    r = state_orb[:3]
    v = state_orb[3:6]
    r_mag = np.linalg.norm(r)
    a_grav = -(MU_EARTH / r_mag**3) * r
    return np.concatenate([v, a_grav])


# ---------------------------------------------------------------------------
# Orbit ground track
# ---------------------------------------------------------------------------

def ground_track(r_eci: np.ndarray, t_seconds: float) -> tuple:
    """
    Convert ECI position to geographic latitude and longitude (degrees).
    Uses simple sidereal rotation, ignores polar flattening.

    Returns (latitude_deg, longitude_deg).
    """
    # Rotate ECI to ECEF
    theta = OMEGA_EARTH * t_seconds   # Earth rotation angle (rad)
    cos_t, sin_t = np.cos(theta), np.sin(theta)

    r_ecef = np.array([
        cos_t * r_eci[0] + sin_t * r_eci[1],
       -sin_t * r_eci[0] + cos_t * r_eci[1],
        r_eci[2]
    ])

    r_mag = np.linalg.norm(r_ecef)
    lat = np.degrees(np.arcsin(r_ecef[2] / r_mag))
    lon = np.degrees(np.arctan2(r_ecef[1], r_ecef[0]))
    return lat, lon


# ---------------------------------------------------------------------------
# Private helpers
# ---------------------------------------------------------------------------

def _pqw_to_eci_dcm(i: float, Om: float, w: float) -> np.ndarray:
    """Rotation matrix from perifocal (PQW) frame to ECI."""
    cO, sO = np.cos(Om), np.sin(Om)
    ci, si = np.cos(i),  np.sin(i)
    cw, sw = np.cos(w),  np.sin(w)
    return np.array([
        [ cO*cw - sO*sw*ci,  -cO*sw - sO*cw*ci,  sO*si],
        [ sO*cw + cO*sw*ci,  -sO*sw + cO*cw*ci, -cO*si],
        [ sw*si,              cw*si,              ci   ],
    ])
