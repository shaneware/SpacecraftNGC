"""
Earth's magnetic field — tilted dipole model.

The International Geomagnetic Reference Field (IGRF) is the gold standard
for spacecraft magnetic field estimation.  For this low-fidelity educational
simulation we use the tilted-dipole approximation, which captures the key
features engineers care about for detumbling and B-dot control design:

  • Field strength variation with altitude (~1/r³)
  • Dipole tilt (~11.5° from geographic north)
  • Field direction variation around the orbit

The dipole field at position r is:

    B = (μ₀ / 4π) * [3(m̂·r̂)r̂ - m̂] * M_E / r³

where:
    M_E = 7.94 × 10²² A·m²  (Earth's magnetic dipole moment magnitude)
    m̂  = unit vector of dipole axis in ECI frame
    r̂  = unit position vector of spacecraft
    r   = |r|

The dipole axis is tilted 11.5° from the spin axis (+Z in ECI) and currently
points roughly toward geographic coordinates 80°N, 72°W (Ellesmere Island area).
For simplicity (and because the dipole drifts slowly) we treat the axis as fixed.

Output units: Tesla (T)
Typical LEO field strength: 20–60 µT (2–6 × 10⁻⁵ T)
"""

import numpy as np


# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------
MU0_OVER_4PI = 1e-7               # μ₀/(4π) in T·m/A
M_EARTH      = 7.94e22            # Earth dipole moment magnitude (A·m²)
DIPOLE_TILT_DEG  = 11.5           # tilt of magnetic axis from geographic north
DIPOLE_LONG_DEG  = 291.6          # geomagnetic north pole longitude in ECI ≈ geographic

# Unit vector of Earth's magnetic dipole axis in ECI (J2000-like, approximate)
_tilt = np.radians(DIPOLE_TILT_DEG)
_long = np.radians(DIPOLE_LONG_DEG)
DIPOLE_AXIS_ECI = np.array([
    np.sin(_tilt) * np.cos(_long),
    np.sin(_tilt) * np.sin(_long),
    np.cos(_tilt),
])


# ---------------------------------------------------------------------------
# Main field function
# ---------------------------------------------------------------------------

def magnetic_field_eci(r_eci: np.ndarray) -> np.ndarray:
    """
    Compute Earth's magnetic field vector at position r_eci using tilted dipole.

    Parameters
    ----------
    r_eci : ndarray shape (3,)
        Spacecraft position in ECI frame (meters).

    Returns
    -------
    B_eci : ndarray shape (3,)
        Magnetic field vector in ECI frame (Tesla).
    """
    r_mag = np.linalg.norm(r_eci)
    r_hat = r_eci / r_mag

    m_hat = DIPOLE_AXIS_ECI
    m_dot_r = np.dot(m_hat, r_hat)

    # Dipole field formula
    B_eci = (MU0_OVER_4PI * M_EARTH / r_mag**3) * (3.0 * m_dot_r * r_hat - m_hat)
    return B_eci


def magnetic_field_body(r_eci: np.ndarray, q_body_to_eci: np.ndarray) -> np.ndarray:
    """
    Compute Earth's magnetic field in the spacecraft body frame.

    Parameters
    ----------
    r_eci : ndarray (3,)
        Spacecraft position in ECI (m).
    q_body_to_eci : ndarray (4,)
        Quaternion [x,y,z,w] rotating body vectors to ECI.

    Returns
    -------
    B_body : ndarray (3,)
        Magnetic field in body frame (Tesla).
    """
    from ..utils.quaternions import quat_rotate_inv
    B_eci = magnetic_field_eci(r_eci)
    return quat_rotate_inv(q_body_to_eci, B_eci)


def field_strength_ut(r_eci: np.ndarray) -> float:
    """Return magnetic field magnitude in microtesla at position r_eci."""
    return np.linalg.norm(magnetic_field_eci(r_eci)) * 1e6


# ---------------------------------------------------------------------------
# IGRF uncertainty model (for Monte Carlo)
# ---------------------------------------------------------------------------

def magnetic_field_with_noise(r_eci: np.ndarray, sigma_nT: float = 100.0,
                               rng: np.random.Generator = None) -> np.ndarray:
    """
    Add Gaussian noise to dipole field model to simulate IGRF truncation
    and local anomalies.

    Parameters
    ----------
    r_eci : ndarray (3,)
    sigma_nT : float
        1-sigma noise in nanotesla (default 100 nT ≈ 0.1 µT,
        representative of IGRF model uncertainty in LEO).
    rng : numpy Generator (optional)

    Returns
    -------
    B_eci : ndarray (3,) with added noise (Tesla)
    """
    if rng is None:
        rng = np.random.default_rng()
    B_nominal = magnetic_field_eci(r_eci)
    noise = rng.standard_normal(3) * (sigma_nT * 1e-9)
    return B_nominal + noise


# ---------------------------------------------------------------------------
# Orbit-averaged field characteristics (educational utility)
# ---------------------------------------------------------------------------

def orbit_averaged_field_strength(sma_m: float, inc_deg: float,
                                   n_points: int = 360) -> dict:
    """
    Sample the magnetic field magnitude along a circular orbit and return stats.
    Useful for control torque budget and magnetorquer sizing.

    Returns dict with keys: mean_uT, min_uT, max_uT, std_uT
    """
    from ..physics.orbit import _pqw_to_eci_dcm
    R_orbit = sma_m
    inc = np.radians(inc_deg)

    strengths = []
    for nu_deg in np.linspace(0, 360, n_points, endpoint=False):
        nu = np.radians(nu_deg)
        # Simple circular orbit — position in orbital plane
        r_pqw = R_orbit * np.array([np.cos(nu), np.sin(nu), 0.0])
        R_dcm = _pqw_to_eci_dcm(inc, 0.0, 0.0)
        r_eci = R_dcm @ r_pqw
        strengths.append(field_strength_ut(r_eci))

    strengths = np.array(strengths)
    return {
        'mean_uT': float(np.mean(strengths)),
        'min_uT':  float(np.min(strengths)),
        'max_uT':  float(np.max(strengths)),
        'std_uT':  float(np.std(strengths)),
    }
