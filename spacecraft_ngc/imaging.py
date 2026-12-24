"""
The imager and the geometry of looking at the ground.

A push-broom imager has one row of pixels across the ground track.  The orbit carries
that row over the ground, and the camera reads it out every line time, so the image is
built line by line.  Everything the attitude system must deliver for a good image
follows from a few numbers on the datasheet:

    IFOV  = pixel / focal length                 one pixel's angle (rad); 9.48 µrad
    GSD   = slant range × IFOV                   one pixel on the ground; 4.74 m from 500 km
    swath = pixels × GSD                         19.4 km
    line time = GSD / ground speed               the camera must read a line before the
                                                 ground moves one pixel: 0.67 ms
    integration = TDI stages × line time         time delay integration adds up the same
                                                 ground line seen by successive rows, for
                                                 signal; 32 stages take 21 ms

Off nadir the slant range grows and the ground tilts away from the line of sight, so a
pixel covers more ground across the track:

    GSD_along = R·IFOV,     GSD_cross = R·IFOV / cos(incidence)

Smear.  If the line of sight drifts at rate ω during the integration, the image of a
point moves ω·t_int/IFOV pixels: a blur.  A third of a pixel is a common limit
(ADCS-015).  The Earth is a sphere here, as in guidance (fsw/guidance.py).
"""

from dataclasses import dataclass

import numpy as np

from .catalog import datasheet

R_EARTH_M = 6378137.0
MU_EARTH = 3.986004418e14
DEFAULT_IMAGER = 'Simera Sense MultiScape100'


@dataclass(frozen=True)
class Imager:
    product: str
    focal_length_m: float
    pixel_m: float
    pixels: int
    tdi_max: int
    power_imaging_W: float

    @classmethod
    def from_datasheet(cls, product: str = DEFAULT_IMAGER) -> 'Imager':
        d = datasheet(product)
        return cls(product, d.value('focal_length_mm') * 1e-3, d.value('pixel_um') * 1e-6,
                   int(d.value('pixels_across')), int(d.value('tdi_max')), d.value('power_imaging_W'))

    @property
    def ifov(self) -> float:
        """One pixel's angle (rad)."""
        return self.pixel_m / self.focal_length_m

    @property
    def fov(self) -> float:
        """Full field of view across the track (rad)."""
        return 2.0 * np.arctan(0.5 * self.pixels * self.pixel_m / self.focal_length_m)

    def gsd(self, slant_m: float, incidence: float = 0.0) -> tuple[float, float]:
        """(along-track, cross-track) ground sample distance (m)."""
        g = slant_m * self.ifov
        return g, g / np.cos(incidence)

    def swath_m(self, altitude_m: float) -> float:
        return self.pixels * altitude_m * self.ifov

    def line_time_s(self, altitude_m: float, slant_m: float = None) -> float:
        """Time for the ground to move one along-track pixel: slant·IFOV / ground speed.
        Off nadir the pixel is longer (slant > altitude), so lines may be read more slowly."""
        return (slant_m or altitude_m) * self.ifov / ground_speed(altitude_m)

    def integration_s(self, altitude_m: float, tdi: int, slant_m: float = None) -> float:
        return tdi * self.line_time_s(altitude_m, slant_m)

    def smear_px(self, los_rate: float, altitude_m: float, tdi: int, slant_m: float = None) -> float:
        """Pixels the image moves during one integration at line-of-sight rate error los_rate (rad/s)."""
        return los_rate * self.integration_s(altitude_m, tdi, slant_m) / self.ifov


def ground_speed(altitude_m: float) -> float:
    """Speed of the sub-satellite point for a circular orbit (Earth rotation ignored), m/s."""
    r = R_EARTH_M + altitude_m
    return np.sqrt(MU_EARTH / r) * R_EARTH_M / r


def off_nadir_geometry(altitude_m: float, off_nadir: float) -> tuple[float, float]:
    """(slant range m, incidence angle rad) looking `off_nadir` rad from nadir at a spherical Earth."""
    rs = R_EARTH_M + altitude_m
    s = rs * np.sin(off_nadir)
    slant = rs * np.cos(off_nadir) - np.sqrt(R_EARTH_M ** 2 - s * s)
    return float(slant), float(np.arcsin(s / R_EARTH_M))


def max_off_nadir_for_gsd(imager: Imager, altitude_m: float, gsd_max_m: float) -> float:
    """Largest off-nadir angle (rad) at which the coarser GSD (cross track) is still gsd_max_m."""
    lo, hi = 0.0, np.radians(60.0)
    if imager.gsd(*off_nadir_geometry(altitude_m, 0.0))[1] > gsd_max_m:
        return 0.0
    for _ in range(60):                                       # bisection: GSD grows with the angle
        mid = 0.5 * (lo + hi)
        if imager.gsd(*off_nadir_geometry(altitude_m, mid))[1] <= gsd_max_m:
            lo = mid
        else:
            hi = mid
    return lo


def ground_intercept(r: np.ndarray, u: np.ndarray, radius: float = R_EARTH_M) -> np.ndarray:
    """Where the ray r + s·u (s > 0, u a unit vector) first meets the sphere |x| = radius.

    Solve |r + s·u|² = radius²: s² + 2(r·u)s + |r|² − radius² = 0, nearer root.
    NaN if the ray misses the Earth.
    """
    b = float(r @ u)
    c = float(r @ r) - radius * radius
    disc = b * b - c
    if disc < 0.0:
        return np.full(3, np.nan)
    return r + (-b - np.sqrt(disc)) * u
