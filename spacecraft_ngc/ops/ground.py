"""
Places on the Earth: ground stations and imaging targets, and their geometry.

The Earth is a sphere of radius 6378137 m rotating at the sidereal rate; a site's ECI
position is its Earth-fixed position rotated by Greenwich sidereal time (utils/frames.py
gmst_rad).  Ignoring flattening moves a site by up to 21 km, which changes a contact's
start by a few seconds and a target's off-nadir angle by a fraction of a degree: small
next to a 30° agility limit.  The flight software uses the same model (guidance.py,
fsw_cpp/src/guidance.cpp), so ground plans and onboard checks agree.
"""

from dataclasses import dataclass

import numpy as np

from ..utils.frames import gmst_rad

R_EARTH_M = 6378137.0
OMEGA_EARTH = 7.2921150e-5          # rad/s


def site_eci(lat_deg: float, lon_deg: float, alt_m: float, t: float, epoch_jd: float) -> np.ndarray:
    """ECI position (m) of an Earth-fixed site at flight time t."""
    lat, lon = np.radians(lat_deg), np.radians(lon_deg) + gmst_rad(epoch_jd + t / 86400.0)
    r = R_EARTH_M + alt_m
    return r * np.array([np.cos(lat) * np.cos(lon), np.cos(lat) * np.sin(lon), np.sin(lat)])


def elevation_deg(site: np.ndarray, r_sc: np.ndarray) -> float:
    """Elevation of the spacecraft above the site's horizon (deg)."""
    los = r_sc - site
    up = site / np.linalg.norm(site)
    return float(np.degrees(np.arcsin(np.clip(los @ up / np.linalg.norm(los), -1.0, 1.0))))


@dataclass(frozen=True)
class GroundStation:
    name: str
    lat_deg: float
    lon_deg: float
    alt_m: float = 0.0
    min_elevation_deg: float = 5.0

    def in_view(self, r_sc: np.ndarray, t: float, epoch_jd: float) -> bool:
        site = site_eci(self.lat_deg, self.lon_deg, self.alt_m, t, epoch_jd)
        return elevation_deg(site, r_sc) >= self.min_elevation_deg


# Polar and high-latitude stations see a sun-synchronous orbit on most orbits.
GROUND_STATIONS: dict[str, GroundStation] = {s.name: s for s in (
    GroundStation('Svalbard', 78.23, 15.41, 500.0),
    GroundStation('Fairbanks', 64.86, -147.85, 200.0),
    GroundStation('Troll (Antarctica)', -72.01, 2.53, 1270.0),
)}


@dataclass(frozen=True)
class ImagingTarget:
    name: str
    lat_deg: float
    lon_deg: float
    alt_m: float = 0.0


# Agricultural survey regions (MIS-001: between 60°S and 60°N).  Approximate centres.
IMAGING_TARGETS: dict[str, ImagingTarget] = {t.name: t for t in (
    ImagingTarget('Iowa, USA', 42.0, -93.5, 300.0),
    ImagingTarget('Kansas, USA', 38.5, -98.0, 500.0),
    ImagingTarget('Saskatchewan, Canada', 51.5, -106.0, 550.0),
    ImagingTarget('Central Valley, USA', 37.0, -120.5, 50.0),
    ImagingTarget('Sinaloa, Mexico', 25.0, -107.5, 50.0),
    ImagingTarget('Mato Grosso, Brazil', -13.0, -56.0, 350.0),
    ImagingTarget('Pampas, Argentina', -34.5, -61.0, 50.0),
    ImagingTarget('Beauce, France', 48.3, 1.7, 140.0),
    ImagingTarget('Po Valley, Italy', 45.1, 10.5, 50.0),
    ImagingTarget('Ukraine steppe', 48.5, 34.0, 100.0),
    ImagingTarget('Nile Delta, Egypt', 30.8, 31.0, 10.0),
    ImagingTarget('Kano, Nigeria', 12.0, 8.5, 480.0),
    ImagingTarget('Rift Valley, Kenya', -0.5, 36.0, 1900.0),
    ImagingTarget('Free State, South Africa', -28.5, 26.5, 1400.0),
    ImagingTarget('Punjab, India', 30.9, 75.8, 250.0),
    ImagingTarget('Ganges Plain, India', 26.0, 82.0, 80.0),
    ImagingTarget('Mekong Delta, Vietnam', 10.0, 105.8, 2.0),
    ImagingTarget('North China Plain', 36.5, 116.0, 50.0),
    ImagingTarget('Heilongjiang, China', 46.5, 127.0, 200.0),
    ImagingTarget('Java, Indonesia', -7.3, 110.5, 100.0),
    ImagingTarget('Murray-Darling, Australia', -34.5, 144.0, 100.0),
    ImagingTarget('Canterbury, New Zealand', -43.6, 172.0, 100.0),
    ImagingTarget('Kazakh steppe', 52.0, 70.0, 300.0),
    ImagingTarget('Anatolia, Turkey', 38.5, 33.0, 1000.0),
)}
