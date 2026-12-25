"""
Single-run simulation of the spacecraft attitude control loop.

Every flight-software step (the fidelity's control_dt):

    truth ──► sensors ──► SensorFrame ══► flight software ══► ActuatorCommand ──► actuators ──► dynamics
   (state)   (readings)   (message)      (estimator + law)     (message)         (delivered)    (RK45)

  1. Truth: the integrated state (orbit, attitude, rate, wheel momentum) plus the
     environment (geomagnetic field, Sun, eclipse, drag) at this instant.
  2. Sensors sample truth through their error models (sensors/).
  3. The latest reading of each sensor kind, the wheel tachometers and the
     navigation solution are packed into a SensorFrame.
  4. The flight software (fsw/) estimates the state and runs the control law.
     It sees only the frame and the GroundCommand, never truth.
  5. Actuators deliver what they can (rod saturation, wheel torque and momentum
     limits).  Commanded and delivered values are both logged.
  6. The delivered commands are held while scipy integrates to the next step.

Around the loop:
  • the ground segment (ops/) sends one GroundCommand per step, and sees telemetry
    only while a ground station is in view;
  • the battery (physics/power.py) integrates array power minus loads; its state of
    charge goes to the flight software in the SensorFrame;
  • injected faults (faults.py) alter sensor readings, wheel torques or add a torque.

Results are logged every output step (a multiple of the control step).  A ground
segment may end the run early (mission phases complete); the logs then stop there.
"""

import zlib

import numpy as np
from scipy.integrate import solve_ivp
from dataclasses import dataclass, field
from typing import Callable, NamedTuple

from .estimation import Estimator, RateFromGyro
from .fidelity import FIDELITIES, Fidelity
from .physics.atmosphere import drag_acceleration
from .physics.orbit     import OrbitalElements, elements_to_eci
from .physics.attitude  import SpacecraftProperties, full_state_eom
from .physics.disturbances    import DISTURBANCE_KEYS, BusGeometry, disturbance
from .physics.geomagnetic      import field_model
from .physics.magnetorquer    import MagnetorquerAssembly
from .physics.reaction_wheel  import WheelAssembly
from .control.laws      import ControlLaw, BdotDetumble
from .fsw.messages      import MAX_WHEELS, UNITS, AdcsMode, FswEvent, SensorFrame, Telemetry, Unit
from .fsw.modes         import ModeConfig, POINTING_MODES
from .fsw.navigation    import NavConfig
from .fsw.runtime       import start_fsw, unpack_covariance
from .layouts           import Payload
from .ops.segment       import DirectGround
from .comms.archive     import Archive
from .comms.cdh         import Cdh, CdhConfig
from .physics.power     import PowerSystem
from .sensors           import Truth, default_sensors
from .utils.frames      import gmst_rad, sun_vector_eci, solar_power_fraction, in_eclipse
from .utils.quaternions import cross3, quat_normalize, quat_rotate_inv, quat_to_dcm, attitude_error_angle_deg
from .sensors.base      import Reading

STAR_BOOT_S = 20.0     # star tracker: power-on to first solution (boot, then lost-in-space star matching)


# ---------------------------------------------------------------------------
# Simulation configuration
# ---------------------------------------------------------------------------

@dataclass
class SimConfig:
    """All parameters that define a simulation run."""

    # Spacecraft
    spacecraft:   SpacecraftProperties  = field(default_factory=SpacecraftProperties)
    magnetorquers: MagnetorquerAssembly  = field(default_factory=MagnetorquerAssembly)
    wheels:       WheelAssembly         = field(default_factory=WheelAssembly)
    sensors:      tuple                 = field(default_factory=default_sensors)

    # Orbit
    orbital_elements: OrbitalElements   = field(default_factory=OrbitalElements)
    epoch_jd:    float = 2451545.0    # J2000.0

    # Initial conditions
    q0:    np.ndarray = field(default_factory=lambda: np.array([0., 0., 0., 1.]))
    omega0: np.ndarray = field(default_factory=lambda: np.array([0.05, 0.03, -0.02]))  # rad/s
    h_wheels0: np.ndarray = None     # N·m·s per wheel; None = wheels at rest

    # Simulation duration & step
    duration_s:  float = 5400.0    # one orbit (~90 min)
    dt_out:      float = 2.0       # output (plot) time step (seconds)
    fidelity:    Fidelity = field(default_factory=lambda: FIDELITIES['Standard'])
    fsw_rate_hz: float = None      # flight-software rate; None = the fidelity's step

    # Flight software
    control:   ControlLaw = field(default_factory=BdotDetumble)
    estimator: Estimator  = field(default_factory=RateFromGyro)
    navigation: NavConfig = field(default_factory=NavConfig)   # position and velocity on board
    q_desired: np.ndarray = field(default_factory=lambda: np.array([0., 0., 0., 1.]))
    fsw_target: str = 'python'     # a key of fsw.FSW_TARGETS: where the flight software runs
    modes:     ModeConfig = None   # mode manager, guidance and FDIR; None = direct: `control` only
    ground:    object = None       # ground segment (ops/segment.py); None = DirectGround: hold q_desired

    # Power, payload, injected faults
    power:     PowerSystem = field(default_factory=PowerSystem)
    payload:   Payload = None
    faults:    tuple = ()          # faults.Fault instances; only enabled ones apply

    # Command and data handling: housekeeping packets, the recorder, the radio link (comms/)
    cdh:       CdhConfig = field(default_factory=CdhConfig)

    # The flight unit and what the ground knows about it
    hardware_seed: int = None      # one physical spacecraft: its fixed sensor errors are the same every run;
                                   # None: each run draws a new unit
    calibration: object = None     # fsw.calibration.SensorCalibration uploaded to the FSW; None: uncorrected

    # Environment: disturbance torques acting on the bus (physics/disturbances.py)
    disturbances: tuple = DISTURBANCE_KEYS

    # Solar panels (face normals in body frame)
    solar_panel_normals: list = field(default_factory=lambda: [
        np.array([0., 0., 1.]),   # +Z face (main panel)
        np.array([0., 0., -1.]),  # -Z face
    ])

    def steps(self) -> tuple[float, int]:
        """(control step, control steps per output step)."""
        if self.fsw_rate_hz is not None and not self.fsw_rate_hz > 0:
            raise ValueError(f'flight-software rate must be positive, not {self.fsw_rate_hz} Hz')
        control_dt = 1.0 / self.fsw_rate_hz if self.fsw_rate_hz else self.fidelity.control_dt_s
        per_out = max(1, int(round(self.dt_out / control_dt)))
        return control_dt, per_out


# ---------------------------------------------------------------------------
# Simulation result container
# ---------------------------------------------------------------------------

class ActuatorTrace(NamedTuple):
    """One actuator channel: what flight software asked for vs what the hardware produced."""
    name: str
    unit: str
    requested: np.ndarray   # (n, 3)
    delivered: np.ndarray   # (n, 3)


@dataclass
class SimResult:
    """Container for simulation output time series (one row per output step)."""
    t:           np.ndarray = field(default_factory=lambda: np.zeros(0))
    r_eci:       np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    v_eci:       np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    q_hist:      np.ndarray = field(default_factory=lambda: np.zeros((0, 4)))
    omega_hist:  np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    B_body_hist: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    m_req_hist:  np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))   # dipole requested
    m_cmd_hist:  np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))   # dipole delivered
    tau_hist:    np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))   # magnetic torque m×B
    wheel_tau_req_hist: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    wheel_tau_hist:     np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    h_wheels_hist:      np.ndarray = field(default_factory=lambda: np.zeros((0, 0)))  # per wheel
    angle_error_hist: np.ndarray = field(default_factory=lambda: np.zeros(0))
    power_hist:  np.ndarray = field(default_factory=lambda: np.zeros(0))
    eclipse_hist: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=bool))

    # Flight-software knowledge vs truth
    q_est_hist:      np.ndarray = field(default_factory=lambda: np.zeros((0, 4)))
    omega_est_hist:  np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    knowledge_error_deg: np.ndarray = field(default_factory=lambda: np.zeros(0))
    q_source_hist:   list = field(default_factory=list)
    omega_source_hist: list = field(default_factory=list)
    bias_est_hist:   np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))   # estimated gyro bias
    cov_hist:        np.ndarray = field(default_factory=lambda: np.zeros((0, 6, 6)))  # NaN: no covariance
    nis_hist:        np.ndarray = field(default_factory=lambda: np.zeros(0))
    nis_dof_hist:    np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=int))

    disturbance_hist: dict = field(default_factory=dict)   # disturbance key -> (n, 3) torque, body (N·m)

    # Per sensor: '<name>.<channel>' -> (n, k) last reading (NaN when invalid),
    # '<name>.valid' -> (n,) bool, '<name>.<hidden state>' -> (n, k) e.g. true gyro bias
    sensor_hist: dict = field(default_factory=dict)
    unavailable_reasons: dict = field(default_factory=dict)   # sensor name -> {reason: count}
    sensor_kinds: dict = field(default_factory=dict)          # sensor name -> kind ('imu', ...)
    sensor_errors: dict = field(default_factory=dict)         # sensor name -> this run's fixed errors (truth)
    hardware_seed: int = None                                  # the flight unit flown (SimConfig.hardware_seed)

    # Power, modes, operations
    soc_hist:        np.ndarray = field(default_factory=lambda: np.zeros(0))   # battery state of charge
    power_in_hist:   np.ndarray = field(default_factory=lambda: np.zeros(0))   # array power (W)
    load_hist:       np.ndarray = field(default_factory=lambda: np.zeros(0))   # loads (W)
    contact_hist:    list = field(default_factory=list)          # station in view, '' when none
    system_mode_hist: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=int))
    adcs_mode_hist:  np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=int))
    q_ref_hist:      np.ndarray = field(default_factory=lambda: np.zeros((0, 4)))
    pointing_error_est_deg: np.ndarray = field(default_factory=lambda: np.zeros(0))  # what the FSW believes
    star_sun_margin_deg:   np.ndarray = field(default_factory=lambda: np.zeros(0))
    star_earth_margin_deg: np.ndarray = field(default_factory=lambda: np.zeros(0))
    payload_on_hist: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=bool))
    unit_failed_hist: np.ndarray = field(default_factory=lambda: np.zeros((0, UNITS), dtype=bool))
    wheel_drag_hist: np.ndarray = field(default_factory=lambda: np.zeros((0, 0)))   # FDIR's filtered drag (N·m)
    # Onboard navigation, as the flight software reports it (compare with r_eci, v_eci)
    r_nav_hist:      np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    v_nav_hist:      np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    nav_source_hist: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=int))
    nav_sigma_hist:  np.ndarray = field(default_factory=lambda: np.zeros((0, 6)))    # 1σ [r, v] per axis
    nav_nis_hist:    np.ndarray = field(default_factory=lambda: np.zeros(0))
    nav_fix_age_hist: np.ndarray = field(default_factory=lambda: np.zeros(0))
    # The C&DH's GNSS-disciplined time: on-board minus true time (s), and the loop's state
    clock_error_hist: np.ndarray = field(default_factory=lambda: np.zeros(0))
    clock_state_hist: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=int))   # TimeService.FREE…
    phase_hist:      np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=int))
    events:   list = field(default_factory=list)   # (t, FswEvent, arg, detail), every step
    ops_log:  list = field(default_factory=list)   # (t, text) from the ground segment
    phases:   list = field(default_factory=list)   # (phase, start, end, completed)
    modes_enabled: bool = False
    modes: ModeConfig = None       # the mode manager's parameters (thresholds for plots); None = direct
    config: object = None          # the SimConfig flown: what the ground knows of the spacecraft's design

    # Telemetry: what reached the ground (comms/)
    archive:         object = None     # comms.archive.Archive: every packet received, decoded and dated
    recorder_hist:   np.ndarray = field(default_factory=lambda: np.zeros(0))   # recorder bytes in use
    link_margin_db_hist: np.ndarray = field(default_factory=lambda: np.zeros(0))  # NaN out of contact
    cdh_stats:       dict = field(default_factory=dict)   # on-board counts: recorded, sent, lost, corrupted

    settling_time_s: float = None   # first settled time per the control law
    control_dt: float = None
    epoch_jd: float = 2451545.0

    def actuators(self) -> list[ActuatorTrace]:
        traces = [ActuatorTrace('Magnetorquer dipole', 'A·m²', self.m_req_hist, self.m_cmd_hist)]
        if self.h_wheels_hist.shape[1]:
            traces.append(ActuatorTrace('Reaction-wheel torque', 'N·m',
                                        self.wheel_tau_req_hist, self.wheel_tau_hist))
        return traces

    def metrics(self) -> dict:
        n = len(self.t)
        last10 = max(1, n // 10)
        omega_rms = float(np.sqrt(np.mean(self.omega_hist[-last10:]**2)))
        return {
            'settling_time_s': self.settling_time_s,
            'rms_omega_final_rad_s': omega_rms,
            'max_angle_error_deg': float(np.nanmax(np.abs(self.angle_error_hist))) if n else np.nan,
            'mean_power_fraction': float(np.mean(self.power_hist)),
            'eclipse_fraction': float(np.mean(self.eclipse_hist)),
            'final_knowledge_error_deg': float(self.knowledge_error_deg[-1]) if n else np.nan,
        }


# ---------------------------------------------------------------------------
# Main simulation runner
# ---------------------------------------------------------------------------

def hardware_stream(seed, sensor) -> np.random.Generator | None:
    """The random stream of one sensor unit's fixed errors: from the spacecraft's hardware
    seed and the sensor's name, so it does not depend on which other sensors are enabled."""
    if seed is None:
        return None
    return np.random.default_rng([int(seed), zlib.crc32(sensor.name.encode())])


def run_simulation(cfg: SimConfig,
                   progress_callback: Callable[[float], None] = None,
                   rng: np.random.Generator = None,
                   fsw=None) -> SimResult:
    """
    Run a single NGC simulation.

    rng seeds every random process in the run; each sensor gets its own child
    stream, so changing one sensor never changes another's noise.

    fsw: a flight-software target to use instead of starting cfg.fsw_target (the
    back-to-back test passes a recorder).  The run closes it at the end.
    """
    if rng is None:
        rng = np.random.default_rng()

    fid = cfg.fidelity
    n_wheels = len(cfg.wheels.wheels)
    r0, v0 = elements_to_eci(cfg.orbital_elements)
    h0 = np.zeros(n_wheels) if cfg.h_wheels0 is None else np.asarray(cfg.h_wheels0, float)
    state = np.concatenate([r0, v0, quat_normalize(cfg.q0.copy()), cfg.omega0.copy(), h0])

    sensors = [s for s in cfg.sensors if s.enabled]
    runs = [s.start(child, fid.full_sensor_errors, hardware_stream(cfg.hardware_seed, s))
            for s, child in zip(sensors, rng.spawn(len(sensors)))]
    primary = {}                                       # first enabled sensor of each kind feeds the frame
    for s, run in zip(sensors, runs):
        primary.setdefault(s.kind, run)
    cdh = Cdh(cfg, rng.spawn(1)[0])                    # after the sensors: their streams do not change
    if fsw is None:
        fsw = start_fsw(cfg)
    try:
        return _run(cfg, fsw, progress_callback, primary, sensors, runs, state, cdh)
    finally:
        fsw.close()


def _run(cfg, fsw, progress_callback, primary, sensors, runs, state, cdh):
    sc, asm, wheels, fid = cfg.spacecraft, cfg.magnetorquers, cfg.wheels, cfg.fidelity
    I = sc.I.copy()
    I_inv = np.linalg.inv(I)
    lengths = (sc.length_x, sc.length_y, sc.length_z)
    n_wheels = len(wheels.wheels)
    A = wheels.axes if n_wheels else None
    segment = cfg.ground if cfg.ground is not None else DirectGround()
    ground, stations = segment.start(cfg), segment.stations
    battery = cfg.power.start()
    faults = [f.start(cfg) for f in cfg.faults if f.enabled]
    rod_m_max = np.array([rod.m_max for rod in asm.rods])
    n_rods = len(rod_m_max)
    rod_meas = np.zeros(n_rods)          # each driver's current sense: last step's dipole (A·m²)
    star_dark_until = 0.0                # star tracker unpowered or booting until this time
    archive = Archive(cdh.defs, cfg.cdh.tx_latency_s)
    aos_t, station_prev = 0.0, None

    control_dt, per_out = cfg.steps()
    t_ctrl = np.arange(0.0, cfg.duration_s, control_dt)
    t_out = t_ctrl[::per_out]
    n_out = len(t_out)

    def nongrav(r, v, q):
        return drag_acceleration(r, v, q, lengths, sc.mass_kg)
    nongrav_accel = nongrav if fid.drag else None

    field_eci = field_model(fid.field_model, cfg.epoch_jd)
    geom = BusGeometry(sc)
    active = [(key, disturbance(key).torque) for key in cfg.disturbances]

    log = _Log(n_out, n_wheels, sensors, runs, cfg.disturbances)
    latest: dict = {}
    m_held = np.zeros(3)
    u_held = np.zeros(n_wheels)
    rod_dipoles = ()

    # Held over each control step (set at the top of the loop): the field along the
    # step, the Sun direction and whether the bus is sunlit.
    B_step, s_eci, sunlit = None, None, True

    def external_torque(t_, s_, m):
        r_, q_ = s_[0:3], quat_normalize(s_[6:10])
        B_body = quat_rotate_inv(q_, B_step(t_, r_))
        tau = cross3(m, B_body)
        for fault in faults:
            tau = tau + fault.torque(t_)
        if active:
            R = quat_to_dcm(q_)
            for _, torque in active:
                tau = tau + torque(geom, r_, s_[3:6], R, B_body, s_eci, sunlit)
        return tau

    def rhs(t, y, m, u):
        torque_func = lambda t_, s_: external_torque(t_, s_, m)
        if A is None:
            return full_state_eom(t, y, I, I_inv, torque_func, nongrav_accel=nongrav_accel)
        return full_state_eom(t, y, I, I_inv, torque_func, wheel_axes=A,
                              wheel_rate=lambda h: wheels.momentum_rate(u, h), nongrav_accel=nongrav_accel)

    n_logged = n_out
    for k, t_now in enumerate(t_ctrl):
        r, v = state[0:3], state[3:6]
        q, omega, h = quat_normalize(state[6:10]), state[10:13], state[13:]

        # 1. Truth
        B_step = field_eci.over_step(t_now, r, v, control_dt)
        B_true = quat_rotate_inv(q, B_step(t_now, r))
        s_eci = sun_vector_eci(t_now, cfg.epoch_jd)
        eclipse = in_eclipse(r, t_now, cfg.epoch_jd)
        sunlit = not eclipse
        a_ng = quat_rotate_inv(q, nongrav_accel(r, v, q)) if nongrav_accel else np.zeros(3)
        omega_dot = rhs(t_now, state, m_held, u_held)[10:13]
        truth = Truth(t_now, r, v, q, omega, omega_dot, B_true, s_eci, eclipse, a_ng, rod_dipoles,
                      gmst_rad(cfg.epoch_jd + t_now / 86400.0))

        # 2. Sensors   3. SensorFrame
        fresh = set()
        for s, run in zip(sensors, runs):
            reading = run.sample(truth)
            if reading is not None:
                if s.kind == 'star_tracker' and t_now < star_dark_until:
                    reading = Reading(t_now, {}, valid=False, reason='powered off or booting')
                for fault in faults:
                    reading = fault.reading(s.kind, reading)
                log.reading(s.name, reading)
                if primary[s.kind] is run:
                    latest[s.kind] = reading
                    fresh.add(s.kind)
        frame = _sensor_frame(truth, primary, latest, fresh, h)
        frame.eps_soc = battery.soc
        frame.rod_valid = n_rods > 0
        frame.rod_m_meas[:n_rods] = rod_meas

        # Ground: with a station in view, the operator works from the telemetry received so far
        site = next((st for st in stations if st.in_view(r, t_now, cfg.epoch_jd)), None)
        station = site.name if site is not None else None
        if station is not None and station != station_prev:
            aos_t = t_now
        station_prev = station
        command = ground.step(t_now, archive.downlink(t_now, station, aos_t, r, v))

        # 4. Flight software   5. Actuators
        cmd, tlm = fsw.step(frame, command)
        ground.observe(t_now, tlm)
        log.events(t_now, tlm)
        off = cmd.unit_power_off
        for fault in faults:
            fault.power(t_now, off)
        if off[Unit.STAR_TRACKER]:
            star_dark_until = t_now + control_dt + STAR_BOOT_S
        rod_meas = np.clip(cmd.rod_dipole[:n_rods], -rod_m_max, rod_m_max)
        for fault in faults:
            rod_meas = fault.rods(t_now, rod_meas)
        rod_meas = np.where(off[Unit.ROD_1:Unit.ROD_1 + n_rods], 0.0, rod_meas)
        per_rod = asm.deliver(rod_meas)
        m_held = np.sum(per_rod, axis=0) if per_rod else np.zeros(3)
        rod_dipoles = tuple((rod.position_body, m) for rod, m in zip(asm.rods, per_rod))
        u_held = wheels.deliver(cmd.wheel_motor_torque[:n_wheels], h) if A is not None else u_held
        for fault in faults:
            u_held = fault.wheels(t_now, u_held, h)

        # Power over the coming step
        fracs = solar_power_fraction(q, t_now, cfg.solar_panel_normals, cfg.epoch_jd) if sunlit else ()
        rod_fraction = sum(float(np.linalg.norm(d)) / m for d, m in zip(per_rod, rod_m_max))
        wheel_on = battery.wheel_switches(cmd.wheel_motor_torque[:n_wheels], h)
        load = battery.loads_W(int(np.count_nonzero(wheel_on)), rod_fraction, bool(cmd.payload_on), station is not None)
        load += sum(fault.load_W(t_now) for fault in faults)
        soc = battery.soc
        p_in = battery.step(max(fracs) if fracs else 0.0, load, control_dt)

        # Command and data handling: packets to the recorder and the radio, across the link
        cdh.sample(t_now, site is not None, tlm, frame, cmd, soc, p_in, load, list(rod_meas), wheel_on)
        for rx in cdh.transmit(t_now, control_dt, site, r, q):
            archive.receive(rx.raw, rx.t_rx, rx.range_m)

        if k % per_out == 0:
            i = k // per_out
            log.state(i, state, q, B_true, eclipse, cfg, t_now, tlm, s_eci)
            log.actuators(i, cmd, m_held, np.cross(m_held, B_true),
                          -A @ wheels.momentum_rate(u_held, h) if A is not None else np.zeros(3))
            log.knowledge(i, tlm, q, runs)
            log.operations(i, soc, p_in, load, station, tlm, ground.phase)
            log.recorder[i], log.margin[i] = cdh.recorder.used, cdh.margin_db
            log.clock_err[i], log.clock_state[i] = cdh.time.error, cdh.time.state
            if active:
                R = quat_to_dcm(q)
                log.disturbances(i, {key: torque(geom, r, v, R, B_true, s_eci, sunlit)
                                     for key, torque in active})
            if progress_callback and i % 10 == 0:
                progress_callback(i / n_out)

        if ground.done:                                    # mission phases complete
            n_logged = k // per_out + 1
            break

        # 6. Dynamics to the next control step, commands held
        if k < len(t_ctrl) - 1:
            sol = solve_ivp(fun=lambda t, y: rhs(t, y, m_held, u_held),
                            t_span=(t_now, t_ctrl[k + 1]), y0=state, method='RK45',
                            rtol=fid.rtol, atol=fid.atol, max_step=control_dt)
            if not sol.success:
                break
            state = sol.y[:, -1]
            state[6:10] = quat_normalize(state[6:10])

    if progress_callback:
        progress_callback(1.0)

    return log.result(t_out, cfg, control_dt, n_logged, ground, archive, cdh)


def _sensor_frame(truth: Truth, primary: dict, latest: dict, fresh: set, h: np.ndarray) -> SensorFrame:
    """What the flight computer reads this step: one sensor of each kind, tachometers, navigation."""
    wheel_h = np.zeros(MAX_WHEELS)
    wheel_h[:len(h)] = h
    frame = SensorFrame(t=truth.t, n_wheels=len(h), wheel_h=wheel_h, sim_truth_r=truth.r_eci,
                        sim_truth_v=truth.v_eci, sim_truth_q=truth.q, sim_truth_omega=truth.omega,
                        sim_truth_B=truth.B_body)
    for kind, run in primary.items():
        reading = latest.get(kind)
        slot = run.sensor.frame_slot
        setattr(frame, f'{slot}_fresh', kind in fresh)
        if reading is not None and reading.valid:
            setattr(frame, f'{slot}_valid', True)
            for channel, value in reading.values.items():
                setattr(frame, f'{slot}_{channel}', value)
    return frame


def _mode_pointing_error_deg(tlm, q, cfg, s_eci) -> float:
    """True pointing error in the mode flown: from the guidance reference, the array from the Sun in
    sun-safe, NaN where the mode points nowhere (detumble, calibration)."""
    mode = AdcsMode(tlm.adcs_mode)
    if mode in POINTING_MODES:
        return attitude_error_angle_deg(q, tlm.q_ref)
    if mode == AdcsMode.SUN_SAFE:
        a = np.asarray(cfg.solar_panel_normals[0], float)
        s = quat_rotate_inv(q, s_eci)
        return float(np.degrees(np.arctan2(np.linalg.norm(np.cross(a, s)), a @ s)))
    return np.nan


class _Log:
    """Preallocated output arrays, filled one output step at a time."""

    def __init__(self, n, n_wheels, sensors, runs, disturbance_keys):
        z = lambda *shape: np.zeros((n,) + shape)
        self.dist = {key: z(3) for key in disturbance_keys}
        self.r, self.v, self.q, self.omega, self.B = z(3), z(3), z(4), z(3), z(3)
        self.m_req, self.m, self.tau, self.wt_req, self.wt = z(3), z(3), z(3), z(3), z(3)
        self.h = z(n_wheels)
        self.angle, self.power, self.eclipse = z(), z(), np.zeros(n, dtype=bool)
        self.soc, self.p_in, self.load, self.contact = z(), z(), z(), [''] * n
        self.sys_mode, self.adcs_mode = np.zeros(n, dtype=int), np.zeros(n, dtype=int)
        self.q_ref, self.err_est, self.star_sun, self.star_earth = z(4), z(), z(), z()
        self.payload, self.failed = np.zeros(n, dtype=bool), np.zeros((n, UNITS), dtype=bool)
        self.drag = np.zeros((n, n_wheels))
        self.r_nav, self.v_nav, self.nav_sigma = z(3), z(3), z(6)
        self.nav_src, self.nav_nis, self.nav_age = np.zeros(n, dtype=int), z(), z()
        self.clock_err, self.clock_state = z(), np.zeros(n, dtype=int)
        self.phase = np.zeros(n, dtype=int)
        self.recorder, self.margin = z(), z()
        self.event_list = []
        self.q_est, self.omega_est, self.k_err = z(4), z(3), z()
        self.bias_est, self.cov, self.nis = z(3), np.full((n, 6, 6), np.nan), z()
        self.nis_dof = np.zeros(n, dtype=int)
        self.q_src, self.w_src = [''] * n, [''] * n
        self.sensors, self.runs, self.n = sensors, runs, n
        self.sensor_hist = {}
        for s, run in zip(sensors, runs):
            self.sensor_hist[f'{s.name}.valid'] = np.zeros(n, dtype=bool)
            for key, val in run.truth_channels().items():
                self.sensor_hist[f'{s.name}.{key}'] = np.full((n, len(val)), np.nan)
        self.last = {s.name: None for s in sensors}
        self.reasons = {s.name: {} for s in sensors}
        # Gyro telemetry as flight units send it: the rate averaged over each telemetry frame (a
        # delta angle / Δt), modelled here in the logger.  One sample per frame would throw away the
        # rest, and would not cover the same interval as two star-tracker attitudes a frame apart.
        self._gyro_sum = {s.name: [np.zeros(3), 0] for s in sensors if s.kind == 'imu'}

    def reading(self, name, reading):
        self.last[name] = reading
        acc = self._gyro_sum.get(name)
        if acc is not None and reading.valid:
            acc[0] = acc[0] + reading.values['omega']
            acc[1] += 1
        if not reading.valid:
            self.reasons[name][reading.reason] = self.reasons[name].get(reading.reason, 0) + 1

    def state(self, i, state, q, B, eclipse, cfg, t, tlm, s_eci):
        self.r[i], self.v[i], self.q[i], self.omega[i], self.B[i] = state[0:3], state[3:6], q, state[10:13], B
        self.h[i] = state[13:]
        self.r_nav[i], self.v_nav[i], self.nav_sigma[i] = tlm.r_est, tlm.v_est, tlm.nav_sigma
        self.nav_src[i], self.nav_nis[i], self.nav_age[i] = tlm.nav_source, tlm.nav_nis, tlm.nav_fix_age
        if cfg.modes is None:
            self.angle[i] = attitude_error_angle_deg(q, cfg.q_desired)
        else:
            self.angle[i] = _mode_pointing_error_deg(tlm, q, cfg, s_eci)
        self.eclipse[i] = eclipse
        if not eclipse:
            fracs = solar_power_fraction(q, t, cfg.solar_panel_normals, cfg.epoch_jd)
            self.power[i] = max(fracs) if fracs else 0.0

    def operations(self, i, soc, p_in, load, station, tlm, phase):
        self.soc[i], self.p_in[i], self.load[i], self.contact[i] = soc, p_in, load, station or ''
        self.sys_mode[i], self.adcs_mode[i], self.q_ref[i] = tlm.system_mode, tlm.adcs_mode, tlm.q_ref
        self.err_est[i] = np.degrees(tlm.pointing_error)
        self.star_sun[i], self.star_earth[i] = np.degrees(tlm.star_sun_margin), np.degrees(tlm.star_earth_margin)
        self.payload[i], self.failed[i], self.phase[i] = tlm.payload_on, tlm.unit_failed, phase
        self.drag[i] = tlm.wheel_drag[:self.drag.shape[1]]

    def events(self, t, tlm):
        for kind, arg, detail in zip(tlm.event_kind, tlm.event_arg, tlm.event_detail):
            if kind != FswEvent.NONE:
                self.event_list.append((t, FswEvent(kind), int(arg), int(detail)))

    def actuators(self, i, cmd, m, tau, wheel_tau):
        self.m_req[i], self.m[i], self.tau[i] = cmd.dipole, m, tau
        self.wt_req[i], self.wt[i] = cmd.wheel_torque, wheel_tau

    def disturbances(self, i, torques: dict):
        for key, tau in torques.items():
            self.dist[key][i] = tau

    def knowledge(self, i, tlm: Telemetry, q_true, runs):
        self.q_est[i], self.omega_est[i] = tlm.q_est, tlm.omega_est
        self.k_err[i] = attitude_error_angle_deg(tlm.q_est, q_true)
        self.q_src[i], self.w_src[i] = tlm.q_source.label, tlm.omega_source.label
        self.bias_est[i], self.nis[i], self.nis_dof[i] = tlm.bias_est, tlm.nis, tlm.nis_dof
        if tlm.has_cov:
            self.cov[i] = unpack_covariance(tlm.cov)
        for s, run in zip(self.sensors, runs):
            reading = self.last[s.name]
            self.sensor_hist[f'{s.name}.valid'][i] = reading is not None and reading.valid
            for ch in s.channels:
                key = f'{s.name}.{ch}'
                if reading is not None and reading.valid:
                    val = reading.values[ch]
                    if key not in self.sensor_hist:
                        self.sensor_hist[key] = np.full((self.n, np.size(val)), np.nan)   # scalars: one column
                    self.sensor_hist[key][i] = val
            for key, val in run.truth_channels().items():
                self.sensor_hist[f'{s.name}.{key}'][i] = val
        for name, acc in self._gyro_sum.items():
            key = f'{name}.omega_mean'
            if key not in self.sensor_hist:
                self.sensor_hist[key] = np.full((self.n, 3), np.nan)
            if acc[1]:
                self.sensor_hist[key][i] = acc[0] / acc[1]
            acc[0], acc[1] = np.zeros(3), 0

    def result(self, t, cfg, control_dt, n, ground, archive, cdh) -> SimResult:
        if n < self.n:                                     # stopped early: keep the logged rows
            for name, val in list(vars(self).items()):
                if isinstance(val, np.ndarray) and val.shape[:1] == (self.n,):
                    setattr(self, name, val[:n])
            self.q_src, self.w_src, self.contact = self.q_src[:n], self.w_src[:n], self.contact[:n]
            self.dist = {key: val[:n] for key, val in self.dist.items()}
            self.sensor_hist = {key: val[:n] for key, val in self.sensor_hist.items()}
            t = t[:n]
        return SimResult(
            soc_hist=self.soc, power_in_hist=self.p_in, load_hist=self.load, contact_hist=self.contact,
            system_mode_hist=self.sys_mode, adcs_mode_hist=self.adcs_mode, q_ref_hist=self.q_ref,
            pointing_error_est_deg=self.err_est, star_sun_margin_deg=self.star_sun,
            star_earth_margin_deg=self.star_earth, payload_on_hist=self.payload, unit_failed_hist=self.failed,
            wheel_drag_hist=self.drag, r_nav_hist=self.r_nav, v_nav_hist=self.v_nav,
            nav_source_hist=self.nav_src, nav_sigma_hist=self.nav_sigma, nav_nis_hist=self.nav_nis,
            nav_fix_age_hist=self.nav_age, clock_error_hist=self.clock_err, clock_state_hist=self.clock_state,
            phase_hist=self.phase, events=self.event_list, ops_log=list(ground.log),
            phases=list(getattr(ground, 'phases', [])), modes_enabled=cfg.modes is not None, modes=cfg.modes,
            config=cfg,
            t=t, r_eci=self.r, v_eci=self.v, q_hist=self.q, omega_hist=self.omega, B_body_hist=self.B,
            m_req_hist=self.m_req, m_cmd_hist=self.m, tau_hist=self.tau,
            wheel_tau_req_hist=self.wt_req, wheel_tau_hist=self.wt, h_wheels_hist=self.h,
            angle_error_hist=self.angle, power_hist=self.power, eclipse_hist=self.eclipse,
            q_est_hist=self.q_est, omega_est_hist=self.omega_est, knowledge_error_deg=self.k_err,
            q_source_hist=self.q_src, omega_source_hist=self.w_src,
            bias_est_hist=self.bias_est, cov_hist=self.cov, nis_hist=self.nis, nis_dof_hist=self.nis_dof,
            sensor_kinds={s.name: s.kind for s in self.sensors},
            sensor_errors={s.name: run.constant_errors() for s, run in zip(self.sensors, self.runs)},
            hardware_seed=cfg.hardware_seed,
            disturbance_hist=self.dist,
            sensor_hist=self.sensor_hist, unavailable_reasons=self.reasons,
            settling_time_s=None if cfg.modes is not None else cfg.control.settling_time(t, self.omega, self.angle),
            control_dt=control_dt, epoch_jd=cfg.epoch_jd,
            archive=archive, recorder_hist=self.recorder, link_margin_db_hist=self.margin,
            cdh_stats={**cdh.stats, 'overwritten': cdh.recorder.overwritten, 'peak_bytes': cdh.recorder.peak,
                       'backlog_packets': len(cdh.recorder), 'backlog_bytes': cdh.recorder.used,
                       'capacity_bytes': cdh.recorder.capacity},
        )
