"""
Bus presets: the 6U reference vehicle and other box-shaped spacecraft.

A preset is a complete SpacecraftProperties: size, mass, and the properties the
disturbance torques depend on (CG offset, residual dipole, surface optics).
Inertia comes from a uniform-density box unless a measured tensor is given.

Larger buses need larger actuators: the default rods (0.2 A·m²) and RWP050
wheels (0.05 N·m·s) are sized for a 6U.  Flying the ESPA-class bus with them
shows what an undersized ADCS looks like (sizing tools are on the roadmap).

Values are representative, not a specific product: masses are typical of
integrated vehicles, CG offsets sit inside common deployer limits, and residual
dipoles scale with bus size from measured CubeSat values (~0.02–0.14 A·m²).
"""

from dataclasses import fields

from .physics.attitude import SpacecraftProperties

BUS_PRESETS: dict[str, dict] = {
    '3U CubeSat': dict(length_x=0.100, length_y=0.100, length_z=0.340, mass_kg=4.0,
                       cg_offset_m=(0.005, -0.004, 0.015), residual_dipole_Am2=(0.01, -0.01, 0.02)),
    '6U CubeSat': dict(),                                   # the reference vehicle: SpacecraftProperties defaults
    '12U CubeSat': dict(length_x=0.226, length_y=0.226, length_z=0.366, mass_kg=20.0,
                        cg_offset_m=(0.015, -0.010, 0.025), residual_dipole_Am2=(0.05, -0.04, 0.07)),
    'ESPA-class microsat': dict(length_x=0.60, length_y=0.70, length_z=0.95, mass_kg=150.0,
                                cg_offset_m=(0.020, -0.015, 0.040), residual_dipole_Am2=(0.3, -0.2, 0.4),
                                specular=0.15, diffuse=0.25),
}
REFERENCE_BUS = '6U CubeSat'


def bus_preset(name: str) -> SpacecraftProperties:
    """A fresh bus (SpacecraftProperties is mutable: the GUI edits it in place)."""
    return SpacecraftProperties(name=name, **BUS_PRESETS[name])


def apply_preset(bus: SpacecraftProperties, name: str) -> SpacecraftProperties:
    """Overwrite `bus` in place with a preset (the GUI panels share one bus object)."""
    preset = bus_preset(name)
    for f in fields(SpacecraftProperties):
        setattr(bus, f.name, getattr(preset, f.name))
    return bus
