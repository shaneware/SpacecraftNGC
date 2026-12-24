"""
Phase 5 control design: gains from the ground (control/design.py), the flight
software's gain-matrix controller (control/pointing.py), and the flight-software rate.

Each test states the property a GNC engineer would check by hand.
"""

import sys
import unittest
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from spacecraft_ngc.control import design
from spacecraft_ngc.control.laws import ControlInputs, LQRWheels, PIDWheels
from spacecraft_ngc.control.pointing import PointingController
from spacecraft_ngc.fsw.modes import ModeConfig
from spacecraft_ngc.fsw.uplink import fsw_params, gains_from_params
from spacecraft_ngc.simulation import SimConfig
from spacecraft_ngc.verification import flight_config

I_REF = np.diag([0.0837, 0.1155, 0.0451])      # RefSat-6, kg·m²


def _axis_inputs(theta, w, dt=1.0):
    """Rotation by theta about z, rate w about z, target the identity."""
    q = np.array([0.0, 0.0, np.sin(theta / 2), np.cos(theta / 2)])
    return ControlInputs(q, np.array([0.0, 0.0, w]), np.zeros(3), np.zeros(3), dt, np.array([0.0, 0.0, 0.0, 1.0]))


def _gains(Kp, Ki, Kd, **kw):
    base = dict(p_limit=1.0, i_zone=1.0, i_max=1.0, tau_sat=1.0, k_dump=0.0, m_max=0.0)
    base.update(kw)
    return design.PointingGains(Kp * np.eye(3), Ki * np.eye(3), Kd * np.eye(3), **base)


def _hold_against(gains, d, seconds, I=0.05, dt=1.0):
    """One axis, I θ̈ = τ + d, closed through the controller; the final angle (rad)."""
    c = PointingController(gains, I * np.eye(3))
    theta = w = 0.0
    for _ in range(int(seconds / dt)):
        tau = c(_axis_inputs(theta, w, dt)).wheel_torque[2]
        acc = (tau + d) / I                     # held for the step: zero-order hold
        theta += w * dt + 0.5 * acc * dt * dt
        w += acc * dt
    return theta


class GainDesign(unittest.TestCase):
    def test_pid_puts_the_poles_where_asked(self):
        wn, zeta, ratio = 0.1, 0.7, 0.25
        Kp, Ki, Kd = design.pid_gains(I_REF, wn, zeta, ratio)
        want = np.sort_complex(np.roots(np.polymul([1, 2 * zeta * wn, wn ** 2], [1, ratio * wn])))
        for a in range(3):
            got = np.sort_complex(np.roots([I_REF[a, a], Kd[a, a], Kp[a, a], Ki[a, a]]))
            np.testing.assert_allclose(got, want, atol=1e-12)

    def test_lqr_stabilizes_the_discrete_loop_it_was_designed_for(self):
        dt = 1.0
        Kp, Ki, Kd = LQRWheels().matrices(I_REF, dt)
        A, B = design.augmented_model(I_REF)
        import control as ct
        sd = ct.c2d(ct.ss(A, B, np.eye(9), np.zeros((9, 3))), dt, 'zoh')
        Ad, Bd = np.array(sd.A), np.array(sd.B)
        Ad[0:3, :], Bd[0:3, :] = 0.0, 0.0
        Ad[0:3, 0:3], Ad[0:3, 3:6] = np.eye(3), dt * np.eye(3)
        K = np.hstack([Ki, Kp, Kd])
        self.assertLess(np.abs(np.linalg.eigvals(Ad - Bd @ K)).max(), 1.0)

    def test_cheaper_torque_buys_a_stiffer_loop(self):
        soft = LQRWheels(torque_max_Nm=1e-6).matrices(I_REF, 1.0)[0]
        stiff = LQRWheels(torque_max_Nm=1e-5).matrices(I_REF, 1.0)[0]
        self.assertTrue(np.all(np.diag(stiff) > np.diag(soft)))

    def test_rate_limit_caps_the_steady_slew_rate(self):
        Kd = np.diag([0.01, 0.02, 0.005])
        p = design.rate_limit(Kd, np.radians(0.5))
        # in a steady slew Kd·ω = sat(Kp·e): the slowest-damped axis reaches the limit exactly
        self.assertAlmostEqual(p / 0.005, np.radians(0.5))

    def test_the_table_carries_the_design_exactly(self):
        cfg = replace(flight_config(), control=LQRWheels(ff_dipole=True, dipole_est_Am2=(0.01, 0.02, 0.03)))
        want = cfg.control.gains(cfg)
        got = gains_from_params(fsw_params(cfg))
        for name in ('Kp', 'Ki', 'Kd', 'dipole_est'):
            np.testing.assert_array_equal(getattr(got, name), getattr(want, name), name)
        self.assertEqual((got.p_limit, got.i_zone, got.ff_dipole), (want.p_limit, want.i_zone, want.ff_dipole))

    def test_mode_manager_uses_the_chosen_law(self):
        cfg = flight_config()
        for law, cls in (('PID', PIDWheels), ('LQR', LQRWheels)):
            got = gains_from_params(fsw_params(replace(cfg, modes=ModeConfig(pointing_law=law))))
            np.testing.assert_array_equal(got.Kp, cls().gains(cfg).Kp, law)


class ModeConfigRoundTrip(unittest.TestCase):
    def test_with_pointing_is_the_inverse_of_pointing(self):
        """A law chosen on the Control tab must reach the mode manager unchanged."""
        from spacecraft_ngc.control.laws import PDGainWheels
        for law in (PIDWheels(wn_rad_s=0.13, ff_gravity=True), LQRWheels(angle_max_deg=0.05, i_max_Nm=2e-5),
                    PDGainWheels(kp=3e-3, dipole_est_Am2=(0.01, 0.0, -0.02))):
            self.assertEqual(ModeConfig().with_pointing(law).pointing(), law)


class Controller(unittest.TestCase):
    def test_proportional_alone_leaves_the_steady_error_d_over_kp(self):
        Kp, d = 1e-3, 2e-6
        self.assertAlmostEqual(_hold_against(_gains(Kp, 0.0, 2e-2), d, 3000.0), d / Kp, delta=1e-6)

    def test_integral_action_removes_the_steady_error(self):
        Kp, d = 1e-3, 2e-6
        self.assertLess(abs(_hold_against(_gains(Kp, 2e-5, 2e-2), d, 3000.0)), 1e-3 * d / Kp)

    def test_anti_windup_does_not_sum_large_errors(self):
        c = PointingController(_gains(1e-3, 1e-5, 1e-2, i_zone=np.radians(1.0)), 0.05 * np.eye(3))
        for _ in range(10):
            c(_axis_inputs(np.radians(5.0), 0.0))
        self.assertFalse(np.any(c.z))

    def test_anti_windup_pauses_while_the_wheels_saturate(self):
        c = PointingController(_gains(1e-3, 1e-5, 1e-2, tau_sat=1e-4), 0.05 * np.eye(3))
        for _ in range(10):
            c(_axis_inputs(np.radians(0.1), 0.05))      # |Kd·ω| = 5e-4 N·m > tau_sat
        self.assertFalse(np.any(c.z))

    def test_the_integral_torque_is_capped(self):
        c = PointingController(_gains(1e-3, 1e-3, 1e-2, i_max=1e-6), 0.05 * np.eye(3))
        for _ in range(100):
            c(_axis_inputs(np.radians(0.5), 0.0))
        self.assertAlmostEqual(np.linalg.norm(c.g.Ki @ c.z), 1e-6, delta=1e-15)

    def test_gravity_gradient_matches_the_textbook_formula(self):
        I, r = np.diag([0.08, 0.11, 0.05]), 6.878e6
        tau = design.gravity_gradient_torque(I, r * np.array([0.0, np.sin(np.pi / 4), np.cos(np.pi / 4)]))
        mu = 3.986004418e14
        self.assertAlmostEqual(tau[0], 1.5 * mu / r ** 3 * (0.05 - 0.11), delta=1e-15)
        self.assertAlmostEqual(np.abs(tau[1:]).max(), 0.0, delta=1e-20)


class LinearAnalysis(unittest.TestCase):
    def test_sampled_gain_margin_matches_the_hand_formula(self):
        """At z = −1 the held plant gives L = −Kd·dt/(2I): GM = 2I/(Kd·dt)."""
        from spacecraft_ngc.analysis.linear import analyze
        for hz in (0.5, 1.0, 5.0):
            rep = analyze(replace(flight_config(), control=PIDWheels(), fsw_rate_hz=hz))
            for a in rep.axes:
                self.assertAlmostEqual(a.gm_upper_db, 20 * np.log10(2 * a.inertia / (a.Kd * rep.dt)), places=6)

    def test_pd_cannot_be_destabilized_by_lowering_its_gain(self):
        from spacecraft_ngc.analysis.linear import analyze
        from spacecraft_ngc.control.laws import PDWheels
        rep = analyze(replace(flight_config(), control=PDWheels()))
        self.assertTrue(all(a.gm_lower_db == -np.inf for a in rep.axes))

    def test_the_linear_model_predicts_the_simulation(self):
        from spacecraft_ngc.analysis.linear import LinearAnalysis
        res = LinearAnalysis(duration_s=200.0).run(replace(flight_config(), modes=ModeConfig()), lambda *a: None)
        self.assertLess(res.linear.validation_error, 0.01)
        self.assertTrue(res.linear.meets())

    def test_needs_a_wheel_pointing_law(self):
        from spacecraft_ngc.analysis.linear import analyze
        from spacecraft_ngc.control.laws import BdotDetumble
        with self.assertRaisesRegex(ValueError, 'reaction-wheel pointing law'):
            analyze(replace(flight_config(), control=BdotDetumble()))


class SlewReference(unittest.TestCase):
    def test_the_reference_is_one_the_held_plant_follows_exactly(self):
        """Fly the slew reference open loop through I·θ̈ = I·ω̇_ref (zero-order hold): no error grows."""
        from spacecraft_ngc.fsw.guidance import Slew
        from spacecraft_ngc.utils.quaternions import attitude_error_angle_deg, quat_mult
        dt = 1.0
        s = Slew(np.radians(0.5), np.radians(0.05))
        q0 = np.array([0.0, 0.0, 0.0, 1.0])
        s.reset(q0, np.zeros(3))
        axis = np.array([1.0, 0.0, 0.0])
        q_tgt = np.concatenate([np.sin(np.radians(15.0)) * axis, [np.cos(np.radians(15.0))]])
        theta, w, worst = 0.0, 0.0, 0.0
        for _ in range(120):
            q_ref, w_ref, w_dot = s.step(q_tgt, np.zeros(3), dt)
            ref_angle = 2 * np.arctan2(np.linalg.norm(q_ref[:3]), q_ref[3])
            worst = max(worst, abs(theta - ref_angle), abs(w - w_ref[0]))
            theta += w * dt + 0.5 * w_dot[0] * dt * dt       # the body under the held torque
            w += w_dot[0] * dt
        self.assertLess(worst, 1e-12)
        self.assertLess(attitude_error_angle_deg(q_ref, q_tgt), 1e-3)   # and it arrives


class FlightSoftwareRate(unittest.TestCase):
    def test_a_run_can_set_its_own_rate(self):
        self.assertEqual(SimConfig().steps()[0], 1.0)                    # Standard: 1 Hz
        self.assertAlmostEqual(SimConfig(fsw_rate_hz=5.0).steps()[0], 0.2)
        with self.assertRaisesRegex(ValueError, 'positive'):
            SimConfig(fsw_rate_hz=0.0).steps()

    def test_the_gains_follow_the_rate(self):
        """LQR is designed in discrete time: a different step gives different gains."""
        slow = LQRWheels().gains(replace(flight_config(), fsw_rate_hz=0.5)).Kp
        fast = LQRWheels().gains(replace(flight_config(), fsw_rate_hz=10.0)).Kp
        self.assertFalse(np.allclose(slow, fast))


if __name__ == '__main__':
    unittest.main()
