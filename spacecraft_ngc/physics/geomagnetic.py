"""
Geomagnetic field models: IGRF-14 and the legacy fixed dipole.

IGRF (International Geomagnetic Reference Field) describes Earth's main field
as a spherical-harmonic expansion of a scalar potential:

    V(r, θ, φ) = a Σ_{n=1..N} (a/r)^{n+1} Σ_{m=0..n} [g_n^m cos mφ + h_n^m sin mφ] P_n^m(cos θ)
    B = −∇V

with a = 6371.2 km, θ = geocentric colatitude, φ = east longitude, and
P_n^m the Schmidt semi-normalized associated Legendre functions.  The
coefficients (nT) come from the official IAGA table in
data/igrf14coeffs.txt (https://www.ngdc.noaa.gov/IAGA/vmod/coeffs/igrf14coeffs.txt):
5-year epochs from 1900, linear interpolation between them, secular
variation after the last epoch.

What each degree means physically:
  n = 1      the tilted dipole: ~99% of the field at LEO altitude
  n = 2..8   large-scale non-dipole structure (South Atlantic Anomaly, etc.)
  n = 9..13  smaller features; at 500 km they contribute tens of nT

The field is fixed to the rotating Earth, so its direction in inertial space
turns once per sidereal day.  ECI → ECEF here is a rotation by Greenwich mean
sidereal time only (precession and nutation ignored: < 0.5° over decades).

The legacy model (`fixed_dipole`) is a tilted dipole frozen in ECI, kept so
earlier results stay reproducible.  It does not rotate with Earth.

Every model is called as model(r_eci, t) -> B_eci and offers over_step(), the
form the dynamics integrate across one control step.
"""

from functools import lru_cache
from pathlib import Path
from typing import Callable

import numpy as np

from .magnetic_field import magnetic_field_eci as _fixed_dipole_eci
from ..utils.frames import J2000_JD, gmst_rad

A_REF_M = 6371.2e3
_COEFF_FILE = Path(__file__).resolve().parents[1] / 'data' / 'igrf14coeffs.txt'

@lru_cache(maxsize=1)
def _table():
    """(epochs, {(g|h, n, m): row of coefficients per epoch}, {(g|h, n, m): SV nT/yr})."""
    rows = [l.split() for l in _COEFF_FILE.read_text().splitlines()
            if l and not l.startswith('#')]
    header = next(r for r in rows if r[0] == 'g/h')
    epochs = np.array([float(x) for x in header[3:-1]])
    coeffs, sv = {}, {}
    for r in rows:
        if r[0] in ('g', 'h'):
            key = (r[0], int(r[1]), int(r[2]))
            coeffs[key] = np.array([float(x) for x in r[3:-1]])
            sv[key] = float(r[-1])
    return epochs, coeffs, sv


# Validation data from an independent implementation (ppigrf, IGRF-14 coefficients):
# geocentric (r km, colatitude °, east longitude °, decimal year) -> (B_r, B_θ, B_φ) nT.
PPIGRF_REFERENCE = (
    ((6878.0, 40.0, -75.0, 2025.0), (-41175.941104, -12404.8485, -2807.051322)),
    ((6778.0, 120.0, 150.0, 2025.0), (39516.50261, -21553.286085, 4091.172549)),
    ((6971.2, 105.0, -40.0, 2010.0), (8878.182856, -15434.573966, -5690.162853)),
)


def spherical_components(B: np.ndarray, colat: float, lon: float) -> np.ndarray:
    """(B_r, B_θ, B_φ) of a Cartesian vector at geocentric colatitude/longitude (rad)."""
    st, ct, sp, cp = np.sin(colat), np.cos(colat), np.sin(lon), np.cos(lon)
    return np.array([B @ np.array([st * cp, st * sp, ct]),
                     B @ np.array([ct * cp, ct * sp, -st]),
                     B @ np.array([-sp, cp, 0.0])])


def reference_errors_nT() -> np.ndarray:
    """|ours − ppigrf| per component at each PPIGRF_REFERENCE point."""
    out = []
    for (rkm, th_deg, ph_deg, year), expected in PPIGRF_REFERENCE:
        th, ph = np.radians(th_deg), np.radians(ph_deg)
        r = rkm * 1e3 * np.array([np.sin(th) * np.cos(ph), np.sin(th) * np.sin(ph), np.cos(th)])
        g, h = igrf_coefficients(year, 13)
        out.append(np.abs(spherical_components(igrf_field_ecef(r, g, h) * 1e9, th, ph) - expected))
    return np.array(out)


def decimal_year(jd: float) -> float:
    return 2000.0 + (jd - J2000_JD) / 365.25


def igrf_coefficients(year: float, nmax: int = 13):
    """Schmidt g, h (nT) as (nmax+1)×(nmax+1) arrays for a decimal year."""
    epochs, coeffs, sv = _table()
    g = np.zeros((nmax + 1, nmax + 1))
    h = np.zeros((nmax + 1, nmax + 1))
    if year < epochs[0]:
        raise ValueError(f"IGRF starts in {epochs[0]:.0f}; got {year:.1f}")
    for (kind, n, m), row in coeffs.items():
        if n > nmax:
            continue
        if year >= epochs[-1]:
            value = row[-1] + sv[(kind, n, m)] * (year - epochs[-1])
        else:
            i = np.searchsorted(epochs, year, side='right') - 1
            frac = (year - epochs[i]) / (epochs[i + 1] - epochs[i])
            value = row[i] + frac * (row[i + 1] - row[i])
        (g if kind == 'g' else h)[n, m] = value
    return g, h


NMAX = 13
_N = np.arange(NMAX + 1)[:, None]
_M = np.arange(NMAX + 1)[None, :]
with np.errstate(invalid='ignore', divide='ignore'):
    _A_INV = np.where(_M < _N, 1.0 / np.sqrt(np.maximum(_N**2 - _M**2, 0)), 0.0)   # 1/√(n²−m²)
    _B = np.where(_M < _N, np.sqrt(np.maximum((_N - 1)**2 - _M**2, 0)), 0.0)       # √((n−1)²−m²)
_K = np.sqrt(np.maximum(2 * _N[:, 0] - 1, 0) / np.maximum(2 * _N[:, 0], 1))                    # √((2n−1)/2n)


def _legendre(nmax: int, theta: float):
    """
    Schmidt semi-normalized P_n^m(cos θ) and dP/dθ, (nmax+1)×(nmax+1).
    Standard recursion: the diagonal from P_{n−1}^{n−1}, the rest of row n from rows n−1, n−2.
    """
    c, s = np.cos(theta), np.sin(theta)
    P = np.zeros((nmax + 1, nmax + 1))
    dP = np.zeros((nmax + 1, nmax + 1))
    P[0, 0] = 1.0
    if nmax >= 1:
        P[1, 0], dP[1, 0] = c, -s
        P[1, 1], dP[1, 1] = s, c
    for n in range(2, nmax + 1):
        P[n, n] = _K[n] * s * P[n - 1, n - 1]
        dP[n, n] = _K[n] * (c * P[n - 1, n - 1] + s * dP[n - 1, n - 1])
        k = 2 * n - 1
        P[n, :n] = (k * c * P[n - 1, :n] - _B[n, :n] * P[n - 2, :n]) * _A_INV[n, :n]
        dP[n, :n] = (k * (c * dP[n - 1, :n] - s * P[n - 1, :n]) - _B[n, :n] * dP[n - 2, :n]) * _A_INV[n, :n]
    return P, dP


def igrf_field_ecef(r_ecef: np.ndarray, g: np.ndarray, h: np.ndarray) -> np.ndarray:
    """Main-field vector (T) in ECEF at a geocentric position (m), for given coefficients (nT)."""
    nmax = g.shape[0] - 1
    x, y, z = r_ecef
    r = np.sqrt(x * x + y * y + z * z)
    theta = np.arccos(z / r)
    phi = np.arctan2(y, x)
    P, dP = _legendre(nmax, theta)
    st, ct = np.sin(theta), np.cos(theta)
    m = np.arange(nmax + 1)
    cos_m, sin_m = np.cos(m * phi), np.sin(m * phi)
    n = _N[:nmax + 1]
    F = (A_REF_M / r) ** (n + 2)                              # (a/r)^(n+2), one per degree
    gc = g * cos_m + h * sin_m
    gs = (h * cos_m - g * sin_m) * m
    Br = np.sum(F * (n + 1) * gc * P)
    Bt = -np.sum(F * gc * dP)
    Bp = -np.sum(F * gs * P) / max(st, 1e-12)
    cp, sp = np.cos(phi), np.sin(phi)
    B = (Br * np.array([st * cp, st * sp, ct])
         + Bt * np.array([ct * cp, ct * sp, -st])
         + Bp * np.array([-sp, cp, 0.0]))
    return B * 1e-9


def _rot_z(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])   # ECI → ECEF


class IgrfField:
    """
    IGRF to degree `nmax`, coefficients frozen at the epoch's date (the main
    field changes by ~0.03 nT over a simulated day, far below everything else).
    """

    def __init__(self, epoch_jd: float, nmax: int):
        self.epoch_jd, self.nmax = epoch_jd, nmax
        self.g, self.h = igrf_coefficients(decimal_year(epoch_jd), nmax)

    def __call__(self, r_eci: np.ndarray, t: float) -> np.ndarray:
        """B (T, ECI) at position r_eci (m), t seconds after the epoch."""
        R = _rot_z(gmst_rad(self.epoch_jd + t / 86400.0))
        return R.T @ igrf_field_ecef(R @ r_eci, self.g, self.h)

    def over_step(self, t0: float, r0: np.ndarray, v0: np.ndarray, dt: float):
        """
        B(t, r) for the dynamics across one control step: linear in time between
        the field at the step's start and at the predicted end position.

        Why: one degree-13 evaluation costs ~0.1 ms and the integrator asks for
        the field ~20 times a step.  The field direction turns ~0.1° per second
        along the orbit, so the linear fit's error over a 1 s step is ~1e-6 of
        the field: invisible next to sensor noise.  The end position comes from
        a two-body Taylor step (centimetre-level over a few seconds).
        """
        from .orbit import MU_EARTH
        B0 = self(r0, t0)
        a0 = -MU_EARTH * r0 / np.linalg.norm(r0) ** 3
        B1 = self(r0 + v0 * dt + 0.5 * a0 * dt * dt, t0 + dt)
        slope = (B1 - B0) / dt
        return lambda t, r: B0 + (t - t0) * slope


class FixedDipoleField:
    """The legacy model: a tilted dipole frozen in ECI (it does not turn with Earth)."""

    def __init__(self, epoch_jd: float = J2000_JD):
        pass

    def __call__(self, r_eci: np.ndarray, t: float) -> np.ndarray:
        return _fixed_dipole_eci(r_eci)

    def over_step(self, t0, r0, v0, dt):
        """Exact: cheap enough to evaluate inside the dynamics."""
        return lambda t, r: _fixed_dipole_eci(r)


# key -> (label, factory(epoch_jd) -> field model)
FIELD_MODELS: dict[str, tuple[str, Callable]] = {
    'igrf13': ('IGRF-14, degree 13 (full model)', lambda jd: IgrfField(jd, 13)),
    'igrf8': ('IGRF-14, degree 8 (typical onboard model)', lambda jd: IgrfField(jd, 8)),
    'igrf1': ('IGRF-14 dipole (degree 1, turns with Earth)', lambda jd: IgrfField(jd, 1)),
    'fixed_dipole': ('Tilted dipole fixed in ECI (legacy)', FixedDipoleField),
}


def field_model(key: str, epoch_jd: float):
    """A field model: model(r_eci, t) -> B_eci (T) and model.over_step(t0, r0, v0, dt)."""
    return FIELD_MODELS[key][1](epoch_jd)
