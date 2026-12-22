"""
Magnetorquer (torque rod) model for a 6U CubeSat.

A torque rod is a ferromagnetic rod wrapped in a coil. When current flows
through the coil, it creates a magnetic dipole moment m (A·m²).

The interaction with Earth's magnetic field B produces a torque:
    τ = m × B

Key constraint: the torque component along B is always zero.
    τ · B̂ = (m × B) · B̂ = 0

This means magnetorquers can NEVER produce torque about the local
magnetic field direction. This is the fundamental limitation that
makes magnetorquer control an underactuated problem — at any instant,
only 2 of 3 rotation axes can be independently controlled.

6U bus face labeling (standard CubeSat convention):
  +X face (right),  -X face (left)   — 100mm × 340mm faces
  +Y face (top),    -Y face (bottom)  — 240mm × 340mm faces
  +Z face (front),  -Z face (back)    — 240mm × 100mm faces

Magnetorquer placement options:
  • On a face: rod axis normal to the face (= aligned with face's outward normal)
  • Inside bus: user selects axis direction (+X, +Y, or +Z in body frame)

Units: dipole moment in A·m²,  field in T,  torque in N·m
Typical small CubeSat rod: 0.1 – 1.0 A·m²
"""

import numpy as np
from dataclasses import dataclass, field


# ---------------------------------------------------------------------------
# Faces of a box-shaped bus
# ---------------------------------------------------------------------------

# Outward normal vectors for each face in body frame
FACE_NORMALS: dict[str, np.ndarray] = {
    '+X': np.array([ 1.,  0.,  0.]),
    '-X': np.array([-1.,  0.,  0.]),
    '+Y': np.array([ 0.,  1.,  0.]),
    '-Y': np.array([ 0., -1.,  0.]),
    '+Z': np.array([ 0.,  0.,  1.]),
    '-Z': np.array([ 0.,  0., -1.]),
}


@dataclass
class TorqueRod:
    """
    One torque rod: where it sits, which way its dipole points, how strong it is.

    location      : human-readable label, e.g. '+X face', 'Internal X-axis'
    axis_body     : unit dipole axis in the body frame
    m_max         : maximum dipole moment magnitude (A·m²)
    product       : catalog product the m_max came from
    position_body : rod center from the CoM (m); sets its field at the magnetometer
    """
    location:  str        = '+X face'
    axis_body: np.ndarray = field(default_factory=lambda: np.array([1., 0., 0.]))
    m_max:     float      = 0.2        # A·m²  — NewSpace NCTR-M002
    product:   str        = 'NewSpace Systems NCTR-M002'
    position_body: np.ndarray = field(default_factory=lambda: np.zeros(3))


def default_rods(lengths=(0.24, 0.10, 0.34)) -> list[TorqueRod]:
    """The starting configuration: one NCTR-M002 (0.2 A·m²) rod on the +X, +Y and +Z faces."""
    half = np.asarray(lengths, float) / 2.0
    return [TorqueRod(location=f'{face} face', axis_body=FACE_NORMALS[face].copy(), m_max=0.2,
                      position_body=FACE_NORMALS[face] * half)
            for face in ('+X', '+Y', '+Z')]


class MagnetorquerAssembly:
    """
    The rods mounted on the spacecraft.

    The assembly is configuration only: `realize` turns a requested dipole into
    the dipole the rods can actually produce, without storing any command, so
    one assembly can be shared by concurrent simulation runs.
    """

    def __init__(self, rods: list[TorqueRod] = None):
        self.rods: list[TorqueRod] = list(rods or [])

    def add_rod(self, rod: TorqueRod):
        self.rods.append(rod)

    def remove_rod(self, index: int):
        if 0 <= index < len(self.rods):
            self.rods.pop(index)

    def clear(self):
        self.rods.clear()

    def rod_dipoles(self, m_desired: np.ndarray) -> list[np.ndarray]:
        """
        Dipole (A·m², body frame) each rod produces when the assembly is asked for m_desired.

        Each rod drives along its own axis with the projection of m_desired onto
        that axis, saturated at its m_max; cross-axis coupling is ignored.
        """
        dipoles = []
        for rod in self.rods:
            fraction = np.dot(m_desired, rod.axis_body) / rod.m_max if rod.m_max > 0 else 0.0
            fraction = float(np.clip(fraction, -1.0, 1.0))
            dipoles.append(rod.m_max * fraction * rod.axis_body)
        return dipoles

    def realize(self, m_desired: np.ndarray) -> np.ndarray:
        """Total dipole the rods actually produce (what the request becomes after saturation)."""
        m_total = np.zeros(3)
        for m in self.rod_dipoles(m_desired):
            m_total += m
        return m_total


# ---------------------------------------------------------------------------
# Control allocation: desired torque → dipole moment command
# ---------------------------------------------------------------------------

def torque_to_dipole(tau_desired: np.ndarray, B_body: np.ndarray) -> np.ndarray:
    """
    Compute the optimal magnetic dipole moment to produce tau_desired.

    Since τ = m × B, we need m such that m × B = τ_desired.
    The component of m along B produces no torque, so we choose:

        m_opt = (B × τ_desired) / |B|²

    This gives the minimum-norm solution that produces the desired torque.
    Note: any vector parallel to B can be added without changing the torque —
    the "null space" of the mapping m → m × B is spanned by B̂.

    Parameters
    ----------
    tau_desired : ndarray (3,)  — desired torque (N·m)
    B_body      : ndarray (3,)  — field in body frame (T)

    Returns
    -------
    m_opt : ndarray (3,)  — optimal dipole moment (A·m²)
    """
    B_sq = np.dot(B_body, B_body)
    if B_sq < 1e-20:
        return np.zeros(3)
    return np.cross(B_body, tau_desired) / B_sq


def achievable_torque_fraction(tau_desired: np.ndarray,
                                B_body: np.ndarray) -> float:
    """
    Compute what fraction of tau_desired can actually be achieved.
    Returns 0.0 if tau_desired is parallel to B (impossible direction).
    Returns 1.0 if tau_desired is perpendicular to B (fully achievable).
    """
    B_hat = B_body / (np.linalg.norm(B_body) + 1e-20)
    tau_mag = np.linalg.norm(tau_desired)
    if tau_mag < 1e-20:
        return 1.0
    tau_hat = tau_desired / tau_mag
    return float(np.sqrt(max(0.0, 1.0 - np.dot(tau_hat, B_hat)**2)))
