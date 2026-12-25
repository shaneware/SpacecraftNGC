"""
Actuator allocation: the control law's body-axis requests become one command per rod and wheel.

This runs in the flight software, because only the flight software knows which units
are healthy (fdir.py).  The hardware models then apply only their physical limits.

Wheels.  The bus feels −A·u from motor torques u (A: 3 × n spin axes).  The smallest
u that delivers a torque τ is the pseudo-inverse solution

    u = −Aᵀ (A Aᵀ)⁻¹ τ

A failed wheel's column is set to zero, so it gets no command and the others share its
work.  With 4 wheels in a pyramid any 3 still span 3 axes; with 3 orthogonal wheels
one failure leaves A Aᵀ singular, and 3-axis wheel control is lost (`wheels_span`).
Each motor command is then limited to its torque limit, as the motor driver would.

Rods.  Each rod drives the projection of the requested dipole on its axis, limited to
its dipole limit.  Cross-coupling between rods is ignored.  An isolated rod gets no
command; with three orthogonal rods the dipole along its axis is lost, so momentum
dumping works only while the field turns the others' torque the right way.

The C++ (fsw_cpp/src/allocation.cpp) does the same arithmetic in the same order.
"""

import numpy as np


def wheels_span(axes: np.ndarray, healthy: np.ndarray) -> bool:
    """True if the healthy wheels' axes span all three body axes."""
    A = axes * healthy
    return bool(abs(np.linalg.det(A @ A.T)) > 1e-9)


def wheel_motor_torques(axes: np.ndarray, healthy: np.ndarray, tau_body: np.ndarray,
                        tau_max: np.ndarray) -> np.ndarray:
    """Motor torque per wheel (ḣ = u) that puts tau_body on the bus; zero for failed wheels."""
    if axes.shape[1] == 0:
        return np.zeros(0)
    A = axes * healthy                         # zero the columns of failed wheels
    M = A @ A.T
    if abs(np.linalg.det(M)) <= 1e-9:
        return np.zeros(axes.shape[1])         # cannot give 3-axis torque: command nothing
    u = -A.T @ np.linalg.solve(M, tau_body)
    return np.clip(u, -tau_max, tau_max)


def rod_dipoles(axes: np.ndarray, m_max: np.ndarray, m_body: np.ndarray, healthy=None) -> np.ndarray:
    """Dipole per rod along its axis (axes: n × 3); zero for rods not healthy."""
    if len(axes) == 0:
        return np.zeros(0)
    d = np.clip(axes @ m_body, -m_max, m_max)
    return d if healthy is None else d * healthy
