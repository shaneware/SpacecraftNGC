"""
B-dot Detumbling Controller.

B-dot is the go-to attitude control law immediately after spacecraft separation
from the launch vehicle.  At that point, the spacecraft may be spinning rapidly
and has no knowledge of its attitude.  B-dot requires only a 3-axis magnetometer
and 3 magnetorquers — no attitude knowledge at all.

Algorithm:
-----------
1. Measure magnetic field in body frame: b(t)
2. Estimate field rate: ḃ ≈ [b(t) - b(t-Δt)] / Δt
3. Command dipole moment: m = -k * ḃ

Physical intuition:
-------------------
The torque produced is τ = m × b = -k(ḃ × b).

If the spacecraft is spinning, the body-frame field b rotates with it.
The rate ḃ is dominated by this rotation: ḃ ≈ -ω × b (where ω is
body angular velocity).  Therefore:

    τ = -k(ḃ × b) ≈ -k(-ω × b) × b = k(ω × b) × b

By the vector triple product identity: (ω × b) × b = ω|b|² - b(ω·b)
This is the component of ω perpendicular to b, scaled by |b|².

The energy dissipation rate is negative (energy is removed from rotation),
proving that B-dot is a globally stable detumbling law — it will always
reduce spin, regardless of initial conditions.  This is a critical property:
you can't "tune it wrong" into instability.

Limitation:
-----------
B-dot cannot maintain a fixed attitude.  Once the spacecraft is detumbled
(ω ≈ 0), the controller goes silent (ḃ ≈ 0, m ≈ 0).  You then hand off
to a pointing controller (PD, etc.).

Gain selection:
---------------
Higher k → faster detumbling but higher peak dipole moments → verify rod saturation.
Typical: k ≈ I_max * ω_max_initial / (m_max * B_orbit_avg)

Reference: Wertz, "Spacecraft Attitude Determination and Control", Ch. 7
"""

import numpy as np


class BdotController:
    """
    B-dot detumbling controller with optional low-pass filtering.

    Parameters
    ----------
    gain : float
        B-dot gain k (A·m²·s/T).  Positive value required.
    m_max : float
        Maximum dipole moment per axis (A·m²).  Used to clip commands.
    filter_alpha : float in (0,1]
        Low-pass filter coefficient for ḃ estimate.
        1.0 = no filtering (pure finite-difference).
        Lower values = more smoothing but more lag.
    """

    def __init__(self, gain: float = 1e4, m_max: float = 0.2,
                 filter_alpha: float = 1.0):
        self.gain         = gain
        self.m_max        = m_max
        self.filter_alpha = filter_alpha

        self._b_prev      = None   # previous body-frame field measurement
        self._bdot_filt   = np.zeros(3)   # filtered bdot estimate
        self._initialized = False

    def compute(self, B_body: np.ndarray, dt: float) -> np.ndarray:
        """
        Compute commanded magnetic dipole moment.

        Parameters
        ----------
        B_body : ndarray (3,)
            Current magnetic field measurement in body frame (Tesla).
        dt : float
            Time step since last call (seconds).

        Returns
        -------
        m_cmd : ndarray (3,)
            Commanded dipole moment (A·m²), magnitude clipped to m_max.
        """
        if not self._initialized or self._b_prev is None:
            self._b_prev = B_body.copy()
            self._initialized = True
            return np.zeros(3)

        # Finite-difference estimate of ḃ
        bdot_raw = (B_body - self._b_prev) / max(dt, 1e-6)
        self._b_prev = B_body.copy()

        # Low-pass filter
        alpha = self.filter_alpha
        self._bdot_filt = alpha * bdot_raw + (1 - alpha) * self._bdot_filt

        # B-dot law: m = -k * ḃ
        m_cmd = -self.gain * self._bdot_filt

        # Clip to maximum dipole moment (rod saturation)
        m_cmd = np.clip(m_cmd, -self.m_max, self.m_max)

        return m_cmd

    def gain_recommendation(self, I_max: float, omega0_rad_s: float,
                             B_avg_T: float) -> float:
        """
        Heuristic gain recommendation.

        Parameters
        ----------
        I_max    : maximum principal moment of inertia (kg·m²)
        omega0   : expected initial spin rate (rad/s)
        B_avg_T  : orbit-average magnetic field magnitude (T)

        Returns
        -------
        k_recommended : float (A·m²·s/T)
        """
        return I_max * omega0_rad_s / (self.m_max * B_avg_T)
