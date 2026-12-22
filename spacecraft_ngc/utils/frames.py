"""
Reference frame transforms for spacecraft navigation.

Frames implemented:
  ECI  (Earth-Centered Inertial, J2000):
        Origin at Earth center.  +X toward vernal equinox (J2000.0),
        +Z toward celestial north pole, +Y = +Z × +X.
        Inertial — does NOT rotate with Earth.

  LVLH (Local Vertical Local Horizontal):
        Origin at spacecraft.  +Z toward nadir (Earth center),
        +X along velocity vector (for circular orbit), +Y = +Z × +X
        (completes right-hand system, points out of orbit plane).
        Rotates with spacecraft along its orbit.

  BODY:
        Fixed to spacecraft.  Principal axes aligned with CubeSat geometry.
        +Z typically toward payload deck or primary sensor.

  HELIOCENTRIC (simplified):
        Used for solar power analysis.
        Origin at Earth.  +X toward the Sun, +Z = ecliptic north, +Y completes.
        Sun vector in ECI is computed from simplified solar position model.
"""

import numpy as np


# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------
OBLIQUITY_DEG = 23.4393      # Earth axial tilt (degrees)
J2000_JD = 2451545.0         # Julian date of J2000.0 epoch


# ---------------------------------------------------------------------------
# ECI ↔ LVLH
# ---------------------------------------------------------------------------

def eci_to_lvlh_dcm(r_eci: np.ndarray, v_eci: np.ndarray) -> np.ndarray:
    """
    Compute DCM that transforms vectors FROM ECI TO LVLH.
    R_lvlh_eci such that v_lvlh = R_lvlh_eci @ v_eci

    LVLH axes:
      z_hat = -r̂  (nadir direction, toward Earth)
      y_hat = -h̄/|h̄| where h̄ = r × v  (negative orbit normal)
      x_hat = y_hat × z_hat  (along-track for circular orbit)
    """
    r_hat = r_eci / np.linalg.norm(r_eci)
    h = np.cross(r_eci, v_eci)
    h_hat = h / np.linalg.norm(h)

    z_hat = -r_hat          # nadir
    y_hat = -h_hat          # negative orbit normal
    x_hat = np.cross(y_hat, z_hat)   # along-track

    # Rows of DCM are LVLH axes expressed in ECI
    R = np.array([x_hat, y_hat, z_hat])
    return R


def lvlh_to_eci_dcm(r_eci: np.ndarray, v_eci: np.ndarray) -> np.ndarray:
    """DCM that transforms FROM LVLH TO ECI."""
    return eci_to_lvlh_dcm(r_eci, v_eci).T


# ---------------------------------------------------------------------------
# Sun vector in ECI (simplified analytical model)
# ---------------------------------------------------------------------------

def gmst_rad(jd_ut1: float) -> float:
    """
    Greenwich mean sidereal time (rad): the angle from ECI +X to the Greenwich
    meridian.  IAU-82 expression (Vallado eq. 3-45), linear term plus the
    small quadratic/cubic corrections; accurate to well under 0.1 s of time.
    """
    T = (jd_ut1 - J2000_JD) / 36525.0
    seconds = (67310.54841 + (876600.0 * 3600.0 + 8640184.812866) * T
               + 0.093104 * T * T - 6.2e-6 * T ** 3)
    return np.radians((seconds % 86400.0) / 240.0)


def sun_vector_eci(t_seconds: float, epoch_jd: float = J2000_JD) -> np.ndarray:
    """
    Compute unit sun vector in ECI frame using simplified circular orbit model.
    Accurate to ~1° for educational purposes.

    Parameters
    ----------
    t_seconds : float
        Seconds elapsed since simulation epoch.
    epoch_jd : float
        Julian date of simulation epoch (default J2000.0).

    Returns
    -------
    s_eci : ndarray shape (3,)
        Unit vector from Earth toward Sun in ECI frame.
    """
    # Days since J2000.0
    d = (epoch_jd - J2000_JD) + t_seconds / 86400.0

    # Mean longitude of Sun (degrees)
    L = (280.460 + 0.9856474 * d) % 360.0

    # Mean anomaly (degrees)
    g = np.radians((357.528 + 0.9856003 * d) % 360.0)

    # Ecliptic longitude (degrees) — includes equation of center
    lam = np.radians(L + 1.915 * np.sin(g) + 0.020 * np.sin(2*g))

    eps = np.radians(OBLIQUITY_DEG)  # obliquity of ecliptic

    s_eci = np.array([
        np.cos(lam),
        np.sin(lam) * np.cos(eps),
        np.sin(lam) * np.sin(eps),
    ])
    return s_eci / np.linalg.norm(s_eci)


# ---------------------------------------------------------------------------
# Heliocentric frame DCM (for solar power analysis)
# ---------------------------------------------------------------------------

def heliocentric_dcm(t_seconds: float, epoch_jd: float = J2000_JD) -> np.ndarray:
    """
    DCM that transforms FROM ECI TO a heliocentric-like frame where:
      +X points toward the Sun
      +Z = ecliptic north (fixed)
      +Y completes right-hand system

    Useful for visualizing solar panel orientation relative to the Sun.
    """
    s_eci = sun_vector_eci(t_seconds, epoch_jd)
    eps = np.radians(OBLIQUITY_DEG)
    z_ecl = np.array([0.0, -np.sin(eps), np.cos(eps)])  # ecliptic north in ECI

    x_hat = s_eci
    y_hat = np.cross(z_ecl, x_hat)
    norm = np.linalg.norm(y_hat)
    if norm < 1e-10:
        y_hat = np.array([0., 1., 0.])
    else:
        y_hat /= norm
    z_hat = np.cross(x_hat, y_hat)

    return np.array([x_hat, y_hat, z_hat])


# ---------------------------------------------------------------------------
# Solar power analysis
# ---------------------------------------------------------------------------

def solar_power_fraction(q_body_to_eci: np.ndarray,
                          t_seconds: float,
                          panel_normals_body: list,
                          epoch_jd: float = J2000_JD) -> list:
    """
    Compute solar irradiance fraction for each solar panel face.

    Parameters
    ----------
    q_body_to_eci : ndarray shape (4,)
        Quaternion rotating body-frame vectors to ECI.
    t_seconds : float
        Current simulation time in seconds.
    panel_normals_body : list of ndarray shape (3,)
        Outward unit normals of each solar panel face in body frame.
    epoch_jd : float
        Epoch Julian date.

    Returns
    -------
    fractions : list of float
        cos(θ) for each panel (0 if panel faces away from Sun).
        Maximum possible is 1.0 (panel directly facing Sun).
    """
    from .quaternions import quat_rotate
    s_eci = sun_vector_eci(t_seconds, epoch_jd)

    fractions = []
    for n_body in panel_normals_body:
        n_eci = quat_rotate(q_body_to_eci, n_body)
        dot = np.dot(n_eci, s_eci)
        fractions.append(max(0.0, dot))
    return fractions


# ---------------------------------------------------------------------------
# Ecliptic / shadow
# ---------------------------------------------------------------------------

def in_eclipse(r_eci: np.ndarray, t_seconds: float,
               epoch_jd: float = J2000_JD) -> bool:
    """
    Cylindrical shadow model: spacecraft is in eclipse if it is behind Earth
    relative to the Sun direction.

    Returns True if the spacecraft is in Earth's shadow.
    """
    R_EARTH = 6.371e6  # m
    s_eci = sun_vector_eci(t_seconds, epoch_jd)

    # Component of spacecraft position along sun direction
    r_sun_proj = np.dot(r_eci, s_eci)

    # Only possible to be in shadow if spacecraft is on the night side
    if r_sun_proj > 0:
        return False

    # Perpendicular distance from Sun-Earth line
    r_perp = r_eci - r_sun_proj * s_eci
    return np.linalg.norm(r_perp) < R_EARTH
