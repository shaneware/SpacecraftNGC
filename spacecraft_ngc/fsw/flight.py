"""
The flight software with its mode manager: the reference the C++ (fsw_cpp/src/fsw.cpp) matches.

One step, in this order (the C++ keeps the same order, so the two agree):

   1. mask isolated units: their data never reaches the estimator
   2. estimate attitude and rate (estimation.py)
   3. field for the controller: the magnetometer, or the onboard model at the estimated
      attitude once the magnetometer is isolated
   4. magnetometer rate estimate, for the detumble criteria (needs no gyro)
   5. fault monitors (fdir.py), then the responses: isolate, reallocate, reset, safe mode
   6. uplink: check and store the command this step carries (commands.py)
   7. run every stored command whose time has come
   8. autonomous transitions: detumble → sun-safe, battery, imaging and calibration ends,
      safe mode when a mode's units are lost
   9. guidance for the ADCS mode: target, slew, reference (guidance.py)
  10. the mode's control law, then allocation to each rod and wheel (allocation.py)
  11. telemetry: knowledge, modes, reference, health, acknowledgements, events

Safe-mode wheel spin-down.  DETUMBLE and SUN_SAFE use only the magnetorquers, but the
wheels may still hold momentum from pointing.  Stored momentum makes the bus a gyrostat:
the sun-safe spin then settles about the total momentum, not the array normal, and the
array misses the Sun.  So in those modes each healthy wheel is driven to rest,

    u = −h / T_spin-down,    |u| ≤ ½ m_max |B|

The bus takes the momentum and B-dot removes it.  The limit is half the largest torque
the rods can apply, so the bus never gains momentum faster than B-dot can take it away.
DETUMBLE ends only when the wheels are nearly at rest.  Only the tachometers are needed.

Rate for the detumble criteria: the gyro while the IMU is healthy, else the magnetometer
rate below.  The magnetometer rate assumes the body turns little in one step; at tens of
degrees per second and a 2 s step it aliases and reads low.

Magnetometer rate.  Over one step the field is nearly fixed in space, so the body-frame
field changes only by the rotation: Ḃ = B × ω.  Crossing with B gives the rate
component perpendicular to B:

    ω⊥ = −(B × Ḃ) / |B|²

The component along B is invisible, but the field direction turns twice per orbit, so a
rate cannot hide there for long.  The estimate is low-pass filtered (20 s).

Star-tracker reset.  A heavy ion can latch a CMOS circuit into a short between supply and
ground (single-event latch-up): the unit stops working and draws extra current until its
power is removed.  Isolation alone leaves it latched, so FDIR follows the isolation with a
power cycle: the switch opens for fdir_star_reset_time, then the tracker boots.  If it
gives a solution before the predicted-clear time adds up to fdir_star_time again, it
returns to use (UNIT_RECOVERED); otherwise it stays isolated, as a dead tracker would.
A reset is the first rung of the usual recovery ladder: reset the unit, then switch to a
redundant unit, then safe mode and the ground.
"""

import numpy as np

from . import calibration
from ..control.laws import BdotDetumble, CalibrationManeuver, ControlInputs, sun_safe_step
from ..control.pointing import PointingController
from ..estimation import PerfectKnowledge
from ..physics.geomagnetic import field_model
from ..utils.frames import sun_vector_eci
from ..utils.quaternions import quat_conj, quat_mult, quat_normalize, quat_rotate_inv
from . import allocation, guidance as g
from .commands import CommandQueue
from .fdir import Fdir
from .messages import (EVENTS, UNITS, ActuatorCommand, AdcsMode as M, CommandStatus as C, FswEvent as E,
                       GroundCommand, KnowledgeSource as Src, Monitor, Opcode, Reason as R, SensorFrame,
                       SystemMode as S, Telemetry, Unit)
from .modes import ALLOWED, ENTRY, POINTING_MODES, WHEEL_MODES
from .navigation import Navigator
from .runtime import fill_navigation
from .uplink import gains_from_params

RATE_FILTER_S = 20.0             # magnetometer rate estimate: low-pass time constant
STAR_CLEAR_MARGIN = np.radians(5.0)   # predicted clear: at least this far outside both keep-outs
NO_ATTITUDE_LIMIT_S = 60.0       # a wheel mode without an attitude estimate for this long: safe mode
WHEEL_SPINDOWN_S = 100.0         # safe modes: time constant to bring the wheels to rest
WHEELS_AT_REST_NMS = 1e-3        # DETUMBLE → SUN_SAFE needs every wheel below this momentum
_MASKS = ((Unit.IMU, 'imu'), (Unit.MAGNETOMETER, 'mag'), (Unit.STAR_TRACKER, 'star'), (Unit.CSS, 'css'),
          (Unit.SUN_SENSOR, 'sun'))


def _angle_q(q1, q2) -> float:
    d = quat_mult(quat_conj(q1), q2)
    return float(2.0 * np.arctan2(np.linalg.norm(d[:3]), abs(d[3])))


class ModeFsw:
    """The flight software in modes; built from the run's config and its FswParams table."""

    def __init__(self, cfg, p):
        self.cfg, self.p = cfg, p
        self.dt = p.dt
        self.estimate = cfg.estimator.start(cfg)
        self.navigate = Navigator(p)
        self.nav = None                      # this step's navigation solution
        self.perfect = isinstance(cfg.estimator, PerfectKnowledge)
        self.field = None if self.perfect else field_model(cfg.estimator.reference_field, cfg.epoch_jd)
        self.L = g.Layout(p)
        n, k = int(p.n_wheels), int(p.n_rods)
        self.n_wheels = n
        self.wheel_axes = p.wheel_axes[:3 * n].reshape(n, 3).T
        self.wheel_tau_max = p.wheel_tau_max[:n]
        self.rod_axes = p.rod_axes[:3 * k].reshape(k, 3)
        self.rod_m_max = p.rod_m_max[:k]
        self.I = np.asarray(p.inertia, float).reshape(3, 3)
        self.slew = g.Slew(p.slew_rate, p.slew_accel)
        self.fdir = Fdir(p)
        self.queue = CommandQueue()
        self.failed = np.zeros(UNITS, dtype=bool)
        self.system, self.adcs = S(p.initial_system_mode), M(p.initial_adcs_mode)
        self.events = []
        self.cmd_seq, self.cmd_status = 0, C.NONE
        self.rate_vec, self.b_prev, self.b_prev_t = np.zeros(3), None, 0.0
        self.low_rate_time = 0.0
        self.no_attitude_time = 0.0
        self.power_hold = False
        self.roll = 0.0                            # TARGET: the strip's roll from nadir (rad)
        self.t_start = self.t_end = 0.0
        self.track_sign = 1.0
        self.cal_end = 0.0
        self.q_inertial = np.array([0.0, 0.0, 0.0, 1.0])
        self.payload_on = False
        self.pointing_error = 0.0
        self.u_prev, self.h_prev, self.rod_prev = None, None, None
        self.star_off_until = 0.0                  # star-tracker reset: power off until this time
        self.star_resetting = False                # after the reset: watching for a solution
        self.star_watch = 0.0                      # predicted-clear time watched so far (s)
        self.imu_ok = False
        self.entry_pending = True                  # reset the first mode's law and slew on the first step
        self._start_laws()

    # ---------------------------------------------------------------- laws
    def _start_laws(self):
        """Fresh per-mode controllers: called at boot and on every ADCS mode change."""
        cfg, p = self.cfg, self.p
        self.law_detumble = BdotDetumble(gain=p.bdot_gain, m_max=p.bdot_m_max).start(cfg)
        self.law_sun_safe = sun_safe_step(np.asarray(p.array_axis, float), p.ss_gain, p.ss_kp, p.ss_spin, p.ss_m_max)
        self.law_pointing = PointingController(gains_from_params(p), self.I)     # gains as uplinked
        self.law_calibration = CalibrationManeuver(rate_deg_s=np.degrees(p.cal_rate), period_s=p.cal_period,
                                                   kd=p.cal_kd, kp=p.cal_kp).start(cfg)

    # ---------------------------------------------------------------- events
    def _event(self, kind: E, arg: int = 0, detail: int = 0):
        self.events.append((kind, int(arg), int(detail)))

    def _report(self, seq: int, status: C):
        self.cmd_seq, self.cmd_status = int(seq), status
        self._event(E.COMMAND, seq, status)

    def _set_adcs(self, mode: M, reason: R, know):
        if mode == self.adcs:
            return
        keep = self.adcs in POINTING_MODES and mode in POINTING_MODES
        self.adcs = mode
        self._event(E.ADCS_MODE, mode, reason)
        self._enter(know, keep_pointing=keep)

    def _enter(self, know, keep_pointing: bool = False):
        """
        Mode entry: fresh laws, and a reference that starts where the spacecraft is.
        Between two pointing modes the pointing controller is kept (bumpless transfer):
        its integral holds the torque that balances the disturbances, which a slew does
        not change, and relearning it from zero costs a minute of pointing error.
        """
        self.low_rate_time = 0.0
        self.no_attitude_time = 0.0
        pointing = self.law_pointing
        self._start_laws()
        if keep_pointing:
            self.law_pointing = pointing
        self.slew.reset(know.q, know.omega)

    def _set_system(self, mode: S, reason: R):
        if mode != self.system:
            self.system = mode
            self._event(E.SYSTEM_MODE, mode, reason)

    def _enter_safe(self, reason: R, know, rate: float):
        self._set_system(S.SAFE, reason)
        self.queue.clear()
        self.power_hold = False
        h = np.abs(self.h_prev) if self.h_prev is not None else np.zeros(0)
        busy = rate > self.p.detumble_exit_rate or bool(np.any(h >= WHEELS_AT_REST_NMS))
        target = M.DETUMBLE if busy else M.SUN_SAFE
        if self.adcs not in ALLOWED[S.SAFE] or (self.adcs == M.SUN_SAFE and target == M.DETUMBLE):
            self._set_adcs(target, reason, know)

    def _wheels_ok(self) -> bool:
        healthy = ~self.failed[Unit.WHEEL_1:Unit.WHEEL_1 + self.n_wheels]
        return (self.n_wheels > 0 and not self.failed[Unit.IMU]
                and allocation.wheels_span(self.wheel_axes, healthy.astype(float)))

    # ---------------------------------------------------------------- guidance
    def _target(self, mode: M, t: float, r, v, sun):
        if mode == M.SUN_POINT:
            return g.sun_point(self.L, r, sun)
        if mode == M.NADIR:
            return g.nadir(self.L, r, sun)
        if mode == M.TARGET:
            return g.strip(self.L, r, v, self.roll, self.track_sign)
        return self.q_inertial

    def _target_and_rate(self, mode: M, t: float, r, v):
        sun = sun_vector_eci(t, self.p.epoch_jd)
        q0 = self._target(mode, t, r, v, sun)
        if mode == M.INERTIAL:
            return q0, np.zeros(3)
        h = g.TARGET_RATE_STEP_S
        a = g.accel_two_body(r)
        r1, v1 = r + h * v + (0.5 * h * h) * a, v + h * a
        q1 = self._target(mode, t + h, r1, v1, sun)
        return q0, g.rate_between(q0, q1, h)

    # ---------------------------------------------------------------- commands
    def _execute(self, c, t, f, know, attitude_known) -> C:
        p, op = self.p, c.opcode
        wheel_ready = self._wheels_ok() and attitude_known
        if op == Opcode.SET_SYSTEM_MODE:
            s = c.system_mode
            if s == self.system:
                return C.EXECUTED
            if s == S.SAFE:
                self._enter_safe(R.GROUND_COMMAND, know, self._rate(know))
                return C.EXECUTED
            if (self.system == S.SAFE and self.adcs != M.SUN_SAFE) or not wheel_ready:
                return C.SKIPPED_NOT_ALLOWED
            self._set_system(s, R.GROUND_COMMAND)
            self.power_hold = False
            self._set_adcs(ENTRY[s], R.GROUND_COMMAND, know)
            return C.EXECUTED
        if op == Opcode.SET_ADCS_MODE:
            m = c.adcs_mode
            if m not in ALLOWED[self.system] or m in (M.TARGET, M.DIRECT) or (m in WHEEL_MODES and not wheel_ready):
                return C.SKIPPED_NOT_ALLOWED
            self.power_hold = False
            self._set_adcs(m, R.GROUND_COMMAND, know)
            return C.EXECUTED
        if op == Opcode.IMAGE_TARGET:
            if self.system != S.NOMINAL or self.adcs not in (M.NADIR, M.SUN_POINT, M.INERTIAL) or not wheel_ready:
                return C.SKIPPED_NOT_ALLOWED
            if f.eps_soc < p.soc_imaging:
                return C.SKIPPED_LOW_POWER
            if not self.L.has_star or self.failed[Unit.STAR_TRACKER]:
                return C.SKIPPED_NO_STAR_TRACKER
            lat, lon, alt, dur = np.radians(c.arg[0]), np.radians(c.arg[1]), c.arg[2], c.arg[3]
            t_start = (c.exec_time if c.exec_time != 0.0 else t) + p.imaging_lead
            t_mid = t_start + 0.5 * dur
            r_mid, v_mid = g.predict(self.nav.r, self.nav.v, t_mid - t)
            site = g.site_eci(lat, lon, alt, t_mid, p.epoch_jd)
            roll = g.strip_roll(r_mid, v_mid, site)
            if abs(roll) > p.max_off_nadir:                  # the imaging off-nadir angle sets the GSD
                return C.SKIPPED_OUT_OF_REACH
            sun = sun_vector_eci(t_mid, p.epoch_jd)
            q, best_sign = g.sunward_strip(self.L, r_mid, v_mid, roll, sun)
            if min(g.keep_out_margins(self.L, q, r_mid, sun)) < 0.0:
                return C.SKIPPED_KEEP_OUT
            self.roll = roll
            self.t_start, self.t_end, self.track_sign = t_start, t_start + dur, best_sign
            self.power_hold = False
            self._set_adcs(M.TARGET, R.IMAGING_START, know)
            return C.EXECUTED
        if op == Opcode.START_CALIBRATION:
            if self.system != S.COMMISSIONING or not wheel_ready:
                return C.SKIPPED_NOT_ALLOWED
            self.cal_end = t + c.arg[0]
            self._set_adcs(M.CALIBRATION, R.GROUND_COMMAND, know)
            return C.EXECUTED
        if op == Opcode.SET_INERTIAL_TARGET:
            if self.system == S.SAFE or not wheel_ready:
                return C.SKIPPED_NOT_ALLOWED
            self.q_inertial = quat_normalize(np.array(c.arg, float))
            if self.adcs == M.INERTIAL:
                return C.EXECUTED
            self.power_hold = False
            self._set_adcs(M.INERTIAL, R.GROUND_COMMAND, know)
            return C.EXECUTED
        if op == Opcode.CLEAR_FAULTS:
            self.failed[:] = False
            self.fdir.reset()
            self.star_off_until, self.star_resetting = 0.0, False
            self._event(E.FAULTS_CLEARED)
            return C.EXECUTED
        return C.REJECTED_BAD_ARGUMENT

    def _rate(self, know) -> float:
        """Rate for the detumble criteria: gyro while the IMU is healthy, else the magnetometer rate."""
        if self.imu_ok or self.failed[Unit.MAGNETOMETER]:
            return float(np.linalg.norm(know.omega))
        return float(np.linalg.norm(self.rate_vec))

    # ---------------------------------------------------------------- step
    def step(self, frame: SensorFrame, command: GroundCommand) -> tuple[ActuatorCommand, Telemetry]:
        p, dt, t = self.p, self.dt, frame.t
        self.events = []

        # 1. correct the sensors with the uploaded calibration, and mask isolated units.
        # FDIR reads the raw frame: it judges the hardware, not the corrections.
        f = SensorFrame.unpack(frame.pack())
        calibration.apply(f, p)
        for unit, slot in _MASKS:
            if self.failed[unit]:
                setattr(f, f'{slot}_valid', False)
                setattr(f, f'{slot}_fresh', False)

        # 2. navigate, then estimate the attitude: the field model needs the position.
        # Navigation reads the raw GNSS fix; its events come first, as in the C++.
        nav = self.nav = self.navigate.step(frame)
        self.events.extend(self.navigate.events)
        know = self.estimate(f, dt, nav.r)
        self.imu_ok = bool(f.imu_valid)
        attitude_known = know.q_source != Src.INITIALIZED_FROM_TRUTH
        if self.entry_pending:                     # boot: start the first mode from the first estimate
            self.entry_pending = False
            self._enter(know)
            self._event(E.SYSTEM_MODE, self.system, R.BOOT)
            self._event(E.ADCS_MODE, self.adcs, R.BOOT)

        # 3. field for the controller
        B, B_src = know.B_body, know.B_source
        if self.failed[Unit.MAGNETOMETER] and not self.perfect:
            if attitude_known:
                B, B_src = quat_rotate_inv(know.q, self.field(nav.r, t)), Src.MODEL_FIELD
            else:
                B, B_src = np.zeros(3), Src.MODEL_FIELD
        sun_body = f.css_s if f.css_valid else f.sun_s if f.sun_valid else None

        # 4. magnetometer rate estimate
        if f.mag_fresh and f.mag_valid:
            if self.b_prev is not None and t > self.b_prev_t:
                bdot = (f.mag_B - self.b_prev) / (t - self.b_prev_t)
                B2 = f.mag_B @ f.mag_B
                if B2 > 1e-20:
                    w_perp = -np.cross(f.mag_B, bdot) / B2
                    alpha = min(1.0, (t - self.b_prev_t) / RATE_FILTER_S)
                    self.rate_vec = self.rate_vec + alpha * (w_perp - self.rate_vec)
            self.b_prev, self.b_prev_t = np.array(f.mag_B, float), t
        rate = self._rate(know)

        # Keep-out margins at the estimated attitude
        sun_eci = sun_vector_eci(t, p.epoch_jd)
        star_sun, star_earth, _ = g.keep_out_margins(self.L, know.q, nav.r, sun_eci)
        pointing = self.adcs in POINTING_MODES and attitude_known
        star_clear = (pointing and self.L.has_star and star_sun > STAR_CLEAR_MARGIN and star_earth > STAR_CLEAR_MARGIN
                      and np.linalg.norm(know.omega) <= p.slew_rate)

        # 5. fault monitors and responses
        h = np.array(frame.wheel_h[:self.n_wheels], float)
        if p.fdir_enabled:
            field_norm = None
            if self.field is not None and frame.mag_fresh and frame.mag_valid and not self.failed[Unit.MAGNETOMETER]:
                field_norm = float(np.linalg.norm(self.field(nav.r, t)))
            trips = self.fdir.update(frame, dt, self.failed, pointing, float(np.linalg.norm(know.omega)),
                                     self.pointing_error, star_clear, self.u_prev, self.h_prev, self.rod_prev,
                                     field_norm)
            for monitor, unit in trips:
                self._event(E.FAULT, monitor, unit)
                if unit < UNITS:
                    self.failed[unit] = True
                if monitor in (Monitor.IMU_NO_DATA, Monitor.RATE_LIMIT, Monitor.POINTING_ERROR, Monitor.LOW_POWER):
                    self._enter_safe(R.FAULT if monitor != Monitor.LOW_POWER else R.LOW_POWER, know, rate)
                elif monitor == Monitor.WHEEL_MISMATCH and self.adcs in WHEEL_MODES and not self._wheels_ok():
                    self._enter_safe(R.FAULT, know, rate)
                elif monitor == Monitor.STAR_NO_SOLUTION:
                    if self.adcs == M.TARGET:
                        self._set_adcs(M.NADIR, R.FAULT, know)
                    self.star_off_until = t + p.fdir_star_reset_time
                    self.star_resetting, self.star_watch = True, 0.0
                    self._event(E.UNIT_RESET, Unit.STAR_TRACKER)
                # ROD_MISMATCH, MAG_FROZEN, MAG_FIELD_NORM: isolation is the whole response
            if self.star_resetting and t >= self.star_off_until:
                if frame.star_valid:
                    self.failed[Unit.STAR_TRACKER] = self.star_resetting = False
                    self._event(E.UNIT_RECOVERED, Unit.STAR_TRACKER)
                elif star_clear:
                    self.star_watch += dt
                    self.star_resetting = self.star_watch < p.fdir_star_time

        # 6. uplink   7. due commands
        if command.has_command:
            self._report(command.cmd_seq, self.queue.receive(command, t))
        while (c := self.queue.pop_due(t)) is not None:
            self._report(c.seq, self._execute(c, t, f, know, attitude_known))

        # 8. autonomous transitions
        wheels_at_rest = bool(np.all(np.abs(frame.wheel_h[:self.n_wheels]) < WHEELS_AT_REST_NMS))
        if self.adcs == M.DETUMBLE:
            low = rate < p.detumble_exit_rate and wheels_at_rest
            self.low_rate_time = self.low_rate_time + dt if low else 0.0
            if self.low_rate_time >= p.detumble_exit_time:
                self._set_adcs(M.SUN_SAFE, R.RATE_LOW, know)
        elif self.adcs == M.SUN_SAFE and rate > p.detumble_entry_rate:
            self._set_adcs(M.DETUMBLE, R.RATE_HIGH, know)
        if self.system == S.NOMINAL:
            if self.adcs == M.NADIR and f.eps_soc < p.soc_charge:
                self.power_hold = True
                self._set_adcs(M.SUN_POINT, R.LOW_POWER, know)
            elif self.adcs == M.SUN_POINT and self.power_hold and f.eps_soc > p.soc_resume:
                self.power_hold = False
                self._set_adcs(M.NADIR, R.POWER_RECOVERED, know)
        if self.adcs == M.TARGET and t >= self.t_end:
            self._set_adcs(M.NADIR, R.IMAGING_END, know)
        if self.adcs == M.CALIBRATION and t >= self.cal_end:
            self._set_adcs(M.SUN_POINT, R.CALIBRATION_END, know)
        if self.adcs in WHEEL_MODES:
            self.no_attitude_time = 0.0 if attitude_known else self.no_attitude_time + dt
            if not self._wheels_ok() or self.no_attitude_time >= NO_ATTITUDE_LIMIT_S:
                self._enter_safe(R.NOT_SUPPORTED, know, rate)

        payload = self.system == S.NOMINAL and self.adcs == M.TARGET and self.t_start <= t < self.t_end
        if payload != self.payload_on:
            self.payload_on = payload
            self._event(E.PAYLOAD, int(payload))

        # 9. guidance   10. control law
        n = self.n_wheels
        h_body = self.wheel_axes @ h if n else np.zeros(3)
        q_ref, w_ref, w_dot = know.q, np.zeros(3), np.zeros(3)
        tau_int = tau_ff = np.zeros(3)
        cmd = ActuatorCommand()
        inputs = ControlInputs(know.q, know.omega, B, h_body, dt, know.q, sun_body=sun_body)
        if self.adcs == M.DETUMBLE:
            cmd = self.law_detumble(inputs)
            self.pointing_error = 0.0
        elif self.adcs == M.SUN_SAFE:
            cmd = self.law_sun_safe(inputs)
            if sun_body is not None:
                self.pointing_error = g.angle_between(self.L.array, sun_body)
        elif self.adcs == M.CALIBRATION:
            cmd = self.law_calibration(inputs) if attitude_known else ActuatorCommand()
            self.pointing_error = 0.0
        elif self.adcs in POINTING_MODES:
            q_tgt, w_tgt = self._target_and_rate(self.adcs, t, nav.r, nav.v)
            q_ref, w_ref, w_dot = self.slew.step(q_tgt, w_tgt, dt)
            self.pointing_error = _angle_q(q_ref, know.q)
            if attitude_known:
                cmd = self.law_pointing(ControlInputs(know.q, know.omega, B, h_body, dt, q_ref, w_ref, w_dot, sun_body,
                                                      nav.r))
                tau_int, tau_ff = self.law_pointing.tau_int, self.law_pointing.tau_ff

        # allocation
        healthy = (~self.failed[Unit.WHEEL_1:Unit.WHEEL_1 + n]).astype(float)
        k = len(self.rod_m_max)
        rods_ok = (~self.failed[Unit.ROD_1:Unit.ROD_1 + k]).astype(float)
        cmd.rod_dipole[:k] = allocation.rod_dipoles(self.rod_axes, self.rod_m_max, cmd.dipole, rods_ok)
        if self.adcs in (M.DETUMBLE, M.SUN_SAFE):
            u_max = np.minimum(self.wheel_tau_max, 0.5 * p.bdot_m_max * float(np.linalg.norm(B)))
            u = np.clip(-h / WHEEL_SPINDOWN_S, -u_max, u_max) * healthy
            cmd.wheel_motor_torque[:n] = u
            cmd.wheel_torque = -(self.wheel_axes @ u) if n else np.zeros(3)     # the bus feels −u
        else:
            cmd.wheel_motor_torque[:n] = allocation.wheel_motor_torques(self.wheel_axes, healthy, cmd.wheel_torque,
                                                                         self.wheel_tau_max)
        cmd.payload_on = self.payload_on
        cmd.unit_power_off[Unit.ROD_1:Unit.ROD_1 + k] = self.failed[Unit.ROD_1:Unit.ROD_1 + k]
        cmd.unit_power_off[Unit.STAR_TRACKER] = t < self.star_off_until
        self.u_prev, self.h_prev, self.rod_prev = cmd.wheel_motor_torque[:n].copy(), h, cmd.rod_dipole[:k].copy()

        # 11. telemetry
        tlm = Telemetry(know.q, know.omega, B, know.q_source, know.omega_source, B_src,
                        nis=know.nis, nis_dof=know.nis_dof)
        if know.bias is not None:
            tlm.bias_est = know.bias
        if know.P is not None:
            tlm.has_cov, tlm.cov = True, know.P[np.triu_indices(6)]
        tlm.system_mode, tlm.adcs_mode = self.system, self.adcs
        tlm.q_ref, tlm.omega_ref, tlm.pointing_error = q_ref, w_ref, self.pointing_error
        tlm.tau_int, tlm.tau_ff = tau_int, tau_ff
        tlm.star_sun_margin, tlm.star_earth_margin = star_sun, star_earth
        tlm.payload_on = self.payload_on
        tlm.unit_failed = self.failed.copy()
        tlm.wheel_drag[:n] = self.fdir.drag
        tlm.cmd_last_seq, tlm.cmd_last_status, tlm.queue_depth = self.cmd_seq, self.cmd_status, len(self.queue)
        fill_navigation(tlm, nav, self.events[:EVENTS])
        return cmd, tlm
