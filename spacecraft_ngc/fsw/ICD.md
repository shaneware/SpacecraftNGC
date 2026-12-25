<!-- GENERATED from spacecraft_ngc/fsw/messages.toml by spacecraft_ngc/fsw/generate.py. Do not edit. -->

# Flight-software interface control document

The messages exchanged between the simulated spacecraft and the flight software.  Before the
first step the simulation sends **FswParams**, the flight parameter table.  Each step it sends
**SensorFrame** and **GroundCommand**; the flight software answers with **ActuatorCommand** and
**Telemetry**.

Wire format: fields in the order listed, little-endian, no padding. `f64` is an 8-byte IEEE
double, `u8` and `bool` are one byte (bool is 0 or 1), and an enum is one byte holding the
value's index.

Stream framing (pipe, serial or UDP): each message is preceded by its id as a little-endian
`u16`.  Every message has a fixed size, so the id also says how many bytes follow.  The flight
software answers FswParams with FswInitResult, and each SensorFrame + GroundCommand pair with
ActuatorCommand then Telemetry.

## Constants

| Name | Value | Meaning |
|---|---|---|
| `MAX_WHEELS` | 6 | Most reaction wheels the interface can carry |
| `WHEEL_AXES` | 18 | 3 × MAX_WHEELS: one spin axis (x y z) per wheel |
| `IGRF_NMAX` | 13 | Highest degree of the onboard geomagnetic model |
| `IGRF_COEFFS` | 196 | (IGRF_NMAX + 1)²: one slot per (n, m), index n·(IGRF_NMAX + 1) + m |
| `MAX_RODS` | 6 | Most magnetorquer rods the interface can carry |
| `ROD_AXES` | 18 | 3 × MAX_RODS: one dipole axis (x y z) per rod |
| `UNITS` | 17 | Units the flight software tracks the health of: one per value of Unit |
| `EVENTS` | 4 | Event slots in one Telemetry message |
| `COMMAND_QUEUE` | 16 | Time-tagged commands the flight software can hold |

## Enum `KnowledgeSource`

Where an estimated quantity came from.

| Value | Name | Label |
|---|---|---|
| 0 | `TRUTH` | truth |
| 1 | `TRUTH_NO_GYRO` | truth (no gyro) |
| 2 | `TRUTH_NO_MAGNETOMETER` | truth (no magnetometer) |
| 3 | `INITIALIZED_FROM_TRUTH` | initialized from truth |
| 4 | `GYRO` | gyro |
| 5 | `MAGNETOMETER` | magnetometer |
| 6 | `STAR_TRACKER` | star tracker |
| 7 | `TRIAD` | TRIAD |
| 8 | `QUEST` | QUEST |
| 9 | `DEAD_RECKONING` | dead reckoning |
| 10 | `GYRO_BIAS_REMOVED` | gyro, estimated bias removed |
| 11 | `MEKF_STAR` | MEKF: star tracker update |
| 12 | `MEKF_SUN` | MEKF: sun sensor update |
| 13 | `MEKF_MAG` | MEKF: magnetometer only |
| 14 | `MEKF_GYRO` | MEKF: gyro propagation only |
| 15 | `MODEL_FIELD` | onboard field model at the estimated attitude |
| 16 | `NAV_PRIOR` | navigation: the uploaded state vector, no GNSS fix yet |
| 17 | `NAV_GNSS` | navigation: filter on recent GNSS fixes |
| 18 | `NAV_PROPAGATED` | navigation: propagated, no recent GNSS fix |

## Enum `EstimatorKind`

Which estimator the flight software runs.

| Value | Name | Label |
|---|---|---|
| 0 | `PERFECT` | perfect knowledge (simulation truth) |
| 1 | `RATE_FROM_GYRO` | sensor feedback, rate from gyro |
| 2 | `MEKF` | MEKF: attitude and gyro bias |

## Enum `NavKind`

Where the flight software's position and velocity come from.

| Value | Name | Label |
|---|---|---|
| 0 | `TRUTH` | simulation truth (the orbit handed over, as before Phase 7) |
| 1 | `GNSS_EKF` | an extended Kalman filter on GNSS fixes, propagated with gravity and J2 between fixes |

## Enum `VectorMethod`

How rate-from-gyro turns the Sun and field vectors into an attitude.

| Value | Name | Label |
|---|---|---|
| 0 | `QUEST` | QUEST |
| 1 | `TRIAD` | TRIAD |

## Enum `FieldModelKind`

The onboard geomagnetic model the estimators use as a reference.

| Value | Name | Label |
|---|---|---|
| 0 | `IGRF` | IGRF from the uplinked coefficients |
| 1 | `FIXED_DIPOLE` | tilted dipole fixed in ECI (legacy) |

## Enum `ControlLawKind`

Which control law the flight software runs.

| Value | Name | Label |
|---|---|---|
| 0 | `FREE_TUMBLE` | no control |
| 1 | `BDOT` | B-dot detumbling |
| 2 | `RATE_DAMPING` | gyro rate damping |
| 3 | `PD_MAGNETIC` | PD pointing, magnetorquers |
| 4 | `PD_WHEELS` | PD pointing, reaction wheels, magnetic momentum dumping |
| 5 | `CAL_MANEUVER` | calibration maneuver, reaction wheels |
| 6 | `SUN_SAFE` | sun-safe spin, magnetorquers only |
| 7 | `WHEEL_POINTING` | gain-matrix pointing, reaction wheels (PID or LQR gains designed on the ground: wp_*) |

## Enum `SystemMode`

Spacecraft-level mode: which ADCS modes are allowed and whether the payload may be powered.

| Value | Name | Label |
|---|---|---|
| 0 | `SAFE` | safe |
| 1 | `COMMISSIONING` | commissioning |
| 2 | `NOMINAL` | nominal |

## Enum `AdcsMode`

What the attitude control system is doing.

| Value | Name | Label |
|---|---|---|
| 0 | `DIRECT` | direct: one control law, no mode manager |
| 1 | `DETUMBLE` | detumble |
| 2 | `SUN_SAFE` | sun-safe |
| 3 | `SUN_POINT` | sun-point |
| 4 | `NADIR` | nadir |
| 5 | `TARGET` | ground target |
| 6 | `CALIBRATION` | calibration maneuver |
| 7 | `INERTIAL` | inertial hold |

## Enum `Opcode`

Ground command type.  Arguments travel in GroundCommand: exec_time, system_mode, adcs_mode and arg[4].

| Value | Name | Label |
|---|---|---|
| 0 | `NONE` | no command |
| 1 | `SET_SYSTEM_MODE` | set the system mode (system_mode) |
| 2 | `SET_ADCS_MODE` | set the ADCS mode (adcs_mode) |
| 3 | `IMAGE_TARGET` | image a ground target: arg = latitude (°), longitude (°), altitude (m), imaging duration (s) |
| 4 | `START_CALIBRATION` | run the calibration maneuver: arg[0] = duration (s) |
| 5 | `SET_INERTIAL_TARGET` | hold an inertial attitude: arg = quaternion, body to ECI, [x y z w] |
| 6 | `CLEAR_FAULTS` | clear every latched fault and return isolated units to use |

## Enum `CommandStatus`

What the flight software did with a command.

| Value | Name | Label |
|---|---|---|
| 0 | `NONE` | none yet |
| 1 | `ACCEPTED` | accepted into the queue |
| 2 | `EXECUTED` | executed |
| 3 | `REJECTED_QUEUE_FULL` | rejected: queue full |
| 4 | `REJECTED_IN_PAST` | rejected: execution time already passed |
| 5 | `REJECTED_BAD_ARGUMENT` | rejected: argument out of range |
| 6 | `SKIPPED_NOT_ALLOWED` | skipped: not allowed in this mode |
| 7 | `SKIPPED_LOW_POWER` | skipped: battery too low |
| 8 | `SKIPPED_NO_STAR_TRACKER` | skipped: star tracker not available |
| 9 | `SKIPPED_OUT_OF_REACH` | skipped: target beyond the off-nadir limit |
| 10 | `SKIPPED_KEEP_OUT` | skipped: attitude would violate a keep-out constraint |

## Enum `Unit`

Sensors and actuators whose health the flight software tracks; index into Telemetry.unit_failed.

| Value | Name | Label |
|---|---|---|
| 0 | `IMU` | IMU |
| 1 | `MAGNETOMETER` | magnetometer |
| 2 | `STAR_TRACKER` | star tracker |
| 3 | `CSS` | coarse sun sensors |
| 4 | `SUN_SENSOR` | fine sun sensor |
| 5 | `WHEEL_1` | wheel 1 |
| 6 | `WHEEL_2` | wheel 2 |
| 7 | `WHEEL_3` | wheel 3 |
| 8 | `WHEEL_4` | wheel 4 |
| 9 | `WHEEL_5` | wheel 5 |
| 10 | `WHEEL_6` | wheel 6 |
| 11 | `ROD_1` | magnetorquer rod 1 |
| 12 | `ROD_2` | magnetorquer rod 2 |
| 13 | `ROD_3` | magnetorquer rod 3 |
| 14 | `ROD_4` | magnetorquer rod 4 |
| 15 | `ROD_5` | magnetorquer rod 5 |
| 16 | `ROD_6` | magnetorquer rod 6 |

## Enum `Monitor`

Fault-detection monitors.

| Value | Name | Label |
|---|---|---|
| 0 | `IMU_NO_DATA` | IMU gives no data |
| 1 | `MAG_FROZEN` | magnetometer output frozen |
| 2 | `STAR_NO_SOLUTION` | star tracker has no solution while predicted clear |
| 3 | `WHEEL_MISMATCH` | wheel momentum does not follow the motor command |
| 4 | `RATE_LIMIT` | body rate above the pointing-mode limit |
| 5 | `POINTING_ERROR` | pointing error above the limit |
| 6 | `LOW_POWER` | battery below the safe threshold |
| 7 | `ROD_MISMATCH` | rod dipole does not follow its command |
| 8 | `MAG_FIELD_NORM` | measured field strength disagrees with the onboard model |

## Enum `Reason`

Why a mode changed.

| Value | Name | Label |
|---|---|---|
| 0 | `NONE` | - |
| 1 | `BOOT` | boot |
| 2 | `RATE_LOW` | rate below the detumble exit threshold |
| 3 | `RATE_HIGH` | rate above the detumble entry threshold |
| 4 | `GROUND_COMMAND` | ground command |
| 5 | `FAULT` | fault |
| 6 | `LOW_POWER` | battery low |
| 7 | `POWER_RECOVERED` | battery recovered |
| 8 | `IMAGING_START` | imaging window |
| 9 | `IMAGING_END` | imaging window ended |
| 10 | `CALIBRATION_END` | calibration maneuver ended |
| 11 | `NOT_SUPPORTED` | required units unavailable |

## Enum `FswEvent`

Events reported in Telemetry: kind, then arg and detail as noted.

| Value | Name | Label |
|---|---|---|
| 0 | `NONE` | none |
| 1 | `SYSTEM_MODE` | system mode changed: arg = SystemMode, detail = Reason |
| 2 | `ADCS_MODE` | ADCS mode changed: arg = AdcsMode, detail = Reason |
| 3 | `COMMAND` | command handled: arg = cmd_seq, detail = CommandStatus |
| 4 | `FAULT` | fault detected: arg = Monitor, detail = Unit |
| 5 | `FAULTS_CLEARED` | faults cleared by ground command |
| 6 | `PAYLOAD` | payload power switched: arg = 1 on, 0 off |
| 7 | `UNIT_RESET` | unit power-cycled by FDIR: arg = Unit |
| 8 | `UNIT_RECOVERED` | unit returned to use after its power cycle: arg = Unit |
| 9 | `NAV_SOURCE` | navigation source changed: arg = KnowledgeSource |
| 10 | `NAV_FIX_REJECTED` | a GNSS fix failed the innovation gate (first of a run of rejections): arg = rejections so far, saturating at 255 |
| 11 | `NAV_RESET` | navigation restarted from the GNSS fix after nav_reset_fixes rejections in a row |

## Enum `InitStatus`

Result of loading a flight parameter table.

| Value | Name | Label |
|---|---|---|
| 0 | `OK` | accepted |
| 1 | `BAD_PERIOD` | control period not positive |
| 2 | `BAD_ENUM` | an enum byte outside its range |
| 3 | `TOO_MANY_WHEELS` | more wheels than MAX_WHEELS |
| 4 | `BAD_IGRF_DEGREE` | IGRF degree outside 1 to IGRF_NMAX |
| 5 | `TOO_MANY_RODS` | more rods than MAX_RODS |
| 6 | `BAD_LIMIT` | a limit, gain or threshold not positive where it must be |
| 7 | `BAD_MODE` | the initial ADCS mode is not allowed in the initial system mode |
| 8 | `BAD_CALIBRATION` | a sensor correction is not finite, or would make a sensor singular |

## `FswParams` (id 5, 4824 bytes)

The flight parameter table, sent once before the first step.  The flight software reads its whole configuration from it: estimator, filter tuning, onboard field model, control law and gains.

| Offset | Field | Type | Unit | Meaning |
|---|---|---|---|---|
| 0 | `dt` | f64 | s | Control period: time between steps |
| 8 | `epoch_jd` | f64 | day | Julian date at t = 0: sets the onboard Sun ephemeris and Earth's rotation angle |
| 16 | `inertia` | f64[9] | kg·m² | Spacecraft inertia, body axes, row by row |
| 88 | `n_wheels` | u8 | - | Wheels fitted |
| 89 | `wheel_axes` | f64[WHEEL_AXES] | - | Unit spin axis of each wheel, body axes, wheel by wheel |
| 233 | `estimator` | EstimatorKind | - | Estimator to run |
| 234 | `use_gyro` | bool | - | Rate from gyro: rate feedback from the gyro (else truth) |
| 235 | `use_magnetometer` | bool | - | Rate from gyro: field feedback from the magnetometer (else truth) |
| 236 | `use_star_tracker` | bool | - | Rate from gyro: attitude from the star tracker |
| 237 | `use_vector_method` | bool | - | Rate from gyro: attitude from the Sun and field vectors |
| 238 | `vector_method` | VectorMethod | - | Rate from gyro: vector attitude method |
| 239 | `mekf_use_star` | bool | - | MEKF: update from the star tracker (false also when none is fitted) |
| 240 | `mekf_use_sun` | bool | - | MEKF: update from the sun sensor |
| 241 | `mekf_use_mag` | bool | - | MEKF: update from the magnetometer |
| 242 | `mekf_sigma_v` | f64 | rad/√s | MEKF: gyro rate-noise density |
| 250 | `mekf_sigma_u` | f64 | rad/s/√s | MEKF: gyro bias random-walk density |
| 258 | `mekf_bias_var0` | f64 | rad²/s² | MEKF: initial bias variance per axis |
| 266 | `mekf_R_star` | f64[9] | rad² | MEKF: star-tracker attitude noise covariance, body axes, row by row |
| 338 | `mekf_sun_sigma` | f64 | rad | MEKF: sun-sensor direction error, 1σ |
| 346 | `mekf_mag_sigma` | f64 | rad | MEKF: magnetometer direction error per axis, 1σ |
| 354 | `cal_mag_dT` | f64[9] | - | Magnetometer correction T − I, row by row: B = T (B_meas − cal_mag_b).  All zero: no correction |
| 426 | `cal_mag_b` | f64[3] | T | Magnetometer hard-iron bias, removed before T |
| 450 | `cal_gyro_dC` | f64[9] | - | Gyro correction C − I, row by row: ω = C ω_meas (C = K⁻¹, scale factor and axes).  All zero: no correction |
| 522 | `field_model` | FieldModelKind | - | Onboard reference field model |
| 523 | `igrf_nmax` | u8 | - | Degree of the onboard IGRF (at most IGRF_NMAX) |
| 524 | `igrf_g` | f64[IGRF_COEFFS] | nT | Schmidt semi-normalized g(n, m) at the epoch |
| 2092 | `igrf_h` | f64[IGRF_COEFFS] | nT | Schmidt semi-normalized h(n, m) at the epoch |
| 3660 | `control` | ControlLawKind | - | Control law to run |
| 3661 | `ctrl_kp` | f64 | N·m | Proportional gain (PD laws) |
| 3669 | `ctrl_kd` | f64 | N·m·s | Derivative gain (PD laws, calibration maneuver) |
| 3677 | `ctrl_gain` | f64 | law-specific | B-dot k (A·m²·s/T), rate-damping k (N·m·s) or momentum-dump k (1/s) |
| 3685 | `ctrl_m_max` | f64 | A·m² | Dipole limit |
| 3693 | `ctrl_rate` | f64 | rad/s | Wheel PD slew-rate limit, or calibration-maneuver rate amplitude |
| 3701 | `ctrl_period` | f64 | s | Calibration-maneuver base period |
| 3709 | `ctrl_spin` | f64 | rad/s | Sun-safe spin rate about the array normal |
| 3717 | `n_rods` | u8 | - | Magnetorquer rods fitted |
| 3718 | `rod_axes` | f64[ROD_AXES] | - | Unit dipole axis of each rod, body axes, rod by rod |
| 3862 | `rod_m_max` | f64[MAX_RODS] | A·m² | Dipole limit of each rod |
| 3910 | `wheel_tau_max` | f64[MAX_WHEELS] | N·m | Motor torque limit of each wheel |
| 3958 | `wheel_h_max` | f64[MAX_WHEELS] | N·m·s | Momentum limit of each wheel |
| 4006 | `modes_enabled` | bool | - | Run the mode manager, guidance and FDIR; false runs the one control law in `control` |
| 4007 | `initial_system_mode` | SystemMode | - | System mode at boot (SAFE at separation; a later phase may start elsewhere) |
| 4008 | `initial_adcs_mode` | AdcsMode | - | ADCS mode at boot |
| 4009 | `array_axis` | f64[3] | - | Solar-array normal, body axes |
| 4033 | `payload_axis` | f64[3] | - | Imager boresight, body axes |
| 4057 | `payload_track_axis` | f64[3] | - | Imager along-track direction (detector lines across it), body axes, perpendicular to payload_axis |
| 4081 | `has_star_tracker` | bool | - | A star tracker is fitted |
| 4082 | `star_axis` | f64[3] | - | Star-tracker boresight, body axes |
| 4106 | `star_sun_excl` | f64 | rad | Star-tracker Sun keep-out half-cone |
| 4114 | `star_earth_excl` | f64 | rad | Star-tracker keep-out from the Earth limb |
| 4122 | `payload_sun_excl` | f64 | rad | Imager Sun keep-out half-cone |
| 4130 | `detumble_exit_rate` | f64 | rad/s | DETUMBLE → SUN_SAFE below this rate |
| 4138 | `detumble_exit_time` | f64 | s | … held for this long |
| 4146 | `detumble_entry_rate` | f64 | rad/s | SUN_SAFE → DETUMBLE above this rate (set above the sun-safe spin) |
| 4154 | `soc_safe` | f64 | - | State of charge below which the spacecraft goes SAFE |
| 4162 | `soc_charge` | f64 | - | Nominal NADIR → SUN_POINT below this state of charge |
| 4170 | `soc_resume` | f64 | - | SUN_POINT → NADIR above this state of charge |
| 4178 | `soc_imaging` | f64 | - | Imaging allowed at or above this state of charge |
| 4186 | `bdot_gain` | f64 | A·m²·s/T | Modes: DETUMBLE B-dot gain |
| 4194 | `bdot_m_max` | f64 | A·m² | Modes: DETUMBLE dipole limit |
| 4202 | `ss_gain` | f64 | A·m²·s/T | Modes: SUN_SAFE spin B-dot gain |
| 4210 | `ss_kp` | f64 | N·m | Modes: SUN_SAFE precession gain |
| 4218 | `ss_spin` | f64 | rad/s | Modes: SUN_SAFE spin rate about the array normal |
| 4226 | `ss_m_max` | f64 | A·m² | Modes: SUN_SAFE dipole limit |
| 4234 | `wp_Kp` | f64[9] | N·m/rad | Wheel pointing (WHEEL_POINTING law and the mode manager's pointing modes): proportional gain matrix, row by row |
| 4306 | `wp_Ki` | f64[9] | N·m/(rad·s) | Wheel pointing: integral gain matrix, row by row |
| 4378 | `wp_Kd` | f64[9] | N·m·s/rad | Wheel pointing: derivative (rate) gain matrix, row by row |
| 4450 | `wp_p_limit` | f64 | N·m | Wheel pointing: cap on the proportional torque, which limits the commanded slew rate |
| 4458 | `wp_i_zone` | f64 | rad | Wheel pointing: errors at or above this are not summed (anti-windup) |
| 4466 | `wp_i_max` | f64 | N·m | Wheel pointing: cap on the integral torque |
| 4474 | `wp_tau_sat` | f64 | N·m | Wheel pointing: a command above this saturates the wheels; the sum pauses (anti-windup) |
| 4482 | `wp_dump` | f64 | 1/s | Wheel pointing: momentum-dump gain |
| 4490 | `wp_m_max` | f64 | A·m² | Wheel pointing: momentum-dump dipole limit |
| 4498 | `wp_ff_gravity` | bool | - | Wheel pointing: cancel the predicted gravity-gradient torque |
| 4499 | `wp_ff_dipole` | bool | - | Wheel pointing: cancel the torque on the estimated residual dipole |
| 4500 | `wp_dipole_est` | f64[3] | A·m² | Wheel pointing: residual dipole measured in ground test, body axes |
| 4524 | `cal_kd` | f64 | N·m·s | Modes: calibration-maneuver rate-tracking gain |
| 4532 | `cal_kp` | f64 | N·m/rad | Modes: calibration-maneuver attitude-tracking gain |
| 4540 | `cal_rate` | f64 | rad/s | Modes: calibration-maneuver rate amplitude |
| 4548 | `cal_period` | f64 | s | Modes: calibration-maneuver base period |
| 4556 | `slew_rate` | f64 | rad/s | Guidance: slew rate limit |
| 4564 | `slew_accel` | f64 | rad/s² | Guidance: slew acceleration limit |
| 4572 | `max_off_nadir` | f64 | rad | Guidance: largest off-nadir angle for a ground target |
| 4580 | `imaging_lead` | f64 | s | Guidance: slew time allowed before an imaging window starts |
| 4588 | `fdir_enabled` | bool | - | Run the fault monitors |
| 4589 | `fdir_imu_time` | f64 | s | IMU without data for this long: failed |
| 4597 | `fdir_mag_samples` | u8 | - | This many identical magnetometer samples in a row: frozen |
| 4598 | `fdir_star_time` | f64 | s | Star tracker without a solution, while predicted clear, for this long: failed |
| 4606 | `fdir_wheel_time` | f64 | s | Wheel momentum off its command for this long: failed |
| 4614 | `fdir_wheel_tol` | f64 | N·m | Allowed difference between commanded and measured wheel torque |
| 4622 | `fdir_rate_limit` | f64 | rad/s | Body-rate limit in wheel pointing modes |
| 4630 | `fdir_pointing_limit` | f64 | rad | Pointing-error limit in wheel pointing modes |
| 4638 | `fdir_pointing_time` | f64 | s | … exceeded for this long |
| 4646 | `fdir_rod_tol` | f64 | A·m² | Allowed difference between commanded and measured rod dipole |
| 4654 | `fdir_rod_time` | f64 | s | Rod dipole off its command for this long: failed |
| 4662 | `fdir_mag_norm_tol` | f64 | - | Allowed fractional difference between measured and model field strength |
| 4670 | `fdir_mag_norm_time` | f64 | s | Field strength off the model for this long: failed |
| 4678 | `fdir_star_reset_time` | f64 | s | Star tracker isolated: hold its power off this long, then watch for solutions (clears a latch-up) |
| 4686 | `fdir_drag_time` | f64 | s | Time constant of the wheel-drag filter reported in telemetry |
| 4694 | `nav_kind` | NavKind | - | Navigation: where position and velocity come from |
| 4695 | `nav_r0` | f64[3] | m | Navigation: uploaded position at t = 0, ECI (the launch provider's state vector) |
| 4719 | `nav_v0` | f64[3] | m/s | Navigation: uploaded velocity at t = 0, ECI |
| 4743 | `nav_sigma_r0` | f64 | m | Navigation: 1σ per axis of nav_r0 |
| 4751 | `nav_sigma_v0` | f64 | m/s | Navigation: 1σ per axis of nav_v0 |
| 4759 | `nav_sigma_r` | f64 | m | Navigation: GNSS position noise (white part) assumed by the filter, 1σ per axis |
| 4767 | `nav_sigma_b` | f64 | m | Navigation: GNSS slowly varying position error, 1σ per axis (a filter state) |
| 4775 | `nav_tau_b` | f64 | s | Navigation: time constant of that error |
| 4783 | `nav_pdop_ref` | f64 | - | Navigation: PDOP at which nav_sigma_r and nav_sigma_v hold; a fix's noise is scaled by its PDOP over this |
| 4791 | `nav_sigma_v` | f64 | m/s | Navigation: GNSS velocity noise assumed by the filter, 1σ per axis |
| 4799 | `nav_accel_noise` | f64 | m/s²/√Hz | Navigation: process noise, unmodelled acceleration (drag, higher harmonics) |
| 4807 | `nav_gate` | f64 | - | Navigation: largest NIS (6 dof) a fix may have and be used |
| 4815 | `nav_fix_timeout` | f64 | s | Navigation: no fix used for this long and the solution is reported as propagated |
| 4823 | `nav_reset_fixes` | u8 | - | Navigation: this many rejected fixes in a row and the filter restarts from the fix |

## `FswInitResult` (id 6, 1 bytes)

The flight software's answer to FswParams: whether it accepted the table.

| Offset | Field | Type | Unit | Meaning |
|---|---|---|---|---|
| 0 | `status` | InitStatus | - | OK, or the first problem found in the table |

## `SensorFrame` (id 1, 471 bytes)

Everything the flight computer reads in one step: the latest sample from each sensor, wheel tachometers, navigation.

| Offset | Field | Type | Unit | Meaning |
|---|---|---|---|---|
| 0 | `t` | f64 | s | Flight-computer time since the epoch |
| 8 | `imu_valid` | bool | - | IMU sample usable |
| 9 | `imu_fresh` | bool | - | A new IMU sample arrived since the last step |
| 10 | `imu_omega` | f64[3] | rad/s | Gyro rate, body axes (bias and noise included) |
| 34 | `imu_accel` | f64[3] | m/s² | Specific force at the IMU, body axes |
| 58 | `mag_valid` | bool | - | Magnetometer sample usable |
| 59 | `mag_fresh` | bool | - | A new magnetometer sample arrived since the last step |
| 60 | `mag_B` | f64[3] | T | Measured field, body axes |
| 84 | `sun_valid` | bool | - | Sun sensor has the Sun (false in eclipse or outside its field of view) |
| 85 | `sun_fresh` | bool | - | A new sun-sensor sample arrived since the last step |
| 86 | `sun_s` | f64[3] | - | Unit vector to the Sun, body axes |
| 110 | `star_valid` | bool | - | Star tracker has an attitude solution |
| 111 | `star_fresh` | bool | - | A new star-tracker solution arrived since the last step |
| 112 | `star_q` | f64[4] | - | Measured attitude, body to ECI, [x y z w] |
| 144 | `css_valid` | bool | - | Coarse sun sensors see the Sun (false in eclipse) |
| 145 | `css_fresh` | bool | - | A new coarse-sun-sensor sample arrived since the last step |
| 146 | `css_s` | f64[3] | - | Unit vector to the Sun from the coarse sun sensors, body axes |
| 170 | `n_wheels` | u8 | - | Wheels fitted; only the first n_wheels entries of wheel_h are meaningful |
| 171 | `wheel_h` | f64[MAX_WHEELS] | N·m·s | Momentum of each wheel from its tachometer |
| 219 | `rod_valid` | bool | - | Rod current-sense readings usable |
| 220 | `rod_m_meas` | f64[MAX_RODS] | A·m² | Dipole of each rod along its axis, from its driver's current sense (last step's output) |
| 268 | `eps_soc` | f64 | - | Battery state of charge, 0 to 1, from the power system |
| 276 | `gnss_valid` | bool | - | GNSS receiver has a fix |
| 277 | `gnss_fresh` | bool | - | A new fix arrived since the last step |
| 278 | `gnss_t` | f64 | s | Fix epoch, GNSS time since the epoch: earlier than t by the receiver's latency |
| 286 | `gnss_r` | f64[3] | m | Antenna position at the fix epoch, Earth-fixed (ECEF) |
| 310 | `gnss_v` | f64[3] | m/s | Antenna velocity at the fix epoch, Earth-fixed (relative to the rotating Earth) |
| 334 | `gnss_sats` | u8 | - | Satellites used in the fix |
| 335 | `gnss_pdop` | f64 | - | Position dilution of precision of the fix: the noise grows in proportion |
| 343 | `sim_truth_q` | f64[4] | - | SIMULATION ONLY: true attitude.  Lets 'perfect knowledge' and per-sensor feedback switches run behind this interface; flight builds never read it |
| 375 | `sim_truth_omega` | f64[3] | rad/s | SIMULATION ONLY: true body rate |
| 399 | `sim_truth_B` | f64[3] | T | SIMULATION ONLY: true field, body axes |
| 423 | `sim_truth_r` | f64[3] | m | SIMULATION ONLY: true position, ECI.  Read only with nav_kind TRUTH |
| 447 | `sim_truth_v` | f64[3] | m/s | SIMULATION ONLY: true velocity, ECI |

## `GroundCommand` (id 2, 78 bytes)

The uplink: the radio's contact state, and at most one command per step.  In direct runs (no mode manager) q_target is the attitude to hold.

| Offset | Field | Type | Unit | Meaning |
|---|---|---|---|---|
| 0 | `q_target` | f64[4] | - | Direct runs: target attitude, body to ECI, [x y z w] |
| 32 | `in_contact` | bool | - | The receiver has lock on a ground station |
| 33 | `has_command` | bool | - | This step carries a command |
| 34 | `cmd_seq` | u8 | - | Command sequence number, echoed in the acknowledgement |
| 35 | `opcode` | Opcode | - | Command type |
| 36 | `exec_time` | f64 | s | When to execute, flight time; 0 = on receipt |
| 44 | `system_mode` | SystemMode | - | SET_SYSTEM_MODE argument |
| 45 | `adcs_mode` | AdcsMode | - | SET_ADCS_MODE argument |
| 46 | `arg` | f64[4] | per opcode | Arguments, see Opcode |

## `ActuatorCommand` (id 3, 162 bytes)

What the flight software asks of the actuators this step: the body-axis requests of the control law, and their allocation to each rod and wheel.  Hardware models apply only their physical limits.

| Offset | Field | Type | Unit | Meaning |
|---|---|---|---|---|
| 0 | `dipole` | f64[3] | A·m² | Magnetic dipole requested from the magnetorquers |
| 24 | `wheel_torque` | f64[3] | N·m | Torque on the bus requested from the reaction wheels |
| 48 | `rod_dipole` | f64[MAX_RODS] | A·m² | Dipole commanded from each rod along its axis (allocation of `dipole`) |
| 96 | `wheel_motor_torque` | f64[MAX_WHEELS] | N·m | Motor torque commanded on each wheel's rotor; the bus feels the opposite (allocation of `wheel_torque`) |
| 144 | `payload_on` | bool | - | Payload power switch |
| 145 | `unit_power_off` | bool[UNITS] | - | Power switch opened by FDIR, indexed by Unit (star tracker during a reset, isolated rods) |

## `Telemetry` (id 4, 610 bytes)

What the flight software believes, and where each belief came from.

| Offset | Field | Type | Unit | Meaning |
|---|---|---|---|---|
| 0 | `q_est` | f64[4] | - | Estimated attitude, body to ECI, [x y z w] |
| 32 | `omega_est` | f64[3] | rad/s | Estimated body rate |
| 56 | `B_est` | f64[3] | T | Field the controller used, body axes |
| 80 | `q_source` | KnowledgeSource | - | Source of q_est |
| 81 | `omega_source` | KnowledgeSource | - | Source of omega_est |
| 82 | `B_source` | KnowledgeSource | - | Source of B_est |
| 83 | `bias_est` | f64[3] | rad/s | Estimated gyro bias (zero if the estimator does not estimate it) |
| 107 | `has_cov` | bool | - | cov and nis are meaningful (the estimator is a Kalman filter) |
| 108 | `cov` | f64[21] | rad², rad²/s, rad²/s² | Error-state covariance of [attitude error (3), gyro bias error (3)], upper triangle row by row |
| 276 | `nis` | f64 | - | Normalized innovation squared, summed over this step's measurement updates |
| 284 | `nis_dof` | u8 | - | Degrees of freedom of nis (0: no update this step) |
| 285 | `system_mode` | SystemMode | - | System mode |
| 286 | `adcs_mode` | AdcsMode | - | ADCS mode |
| 287 | `q_ref` | f64[4] | - | Guidance reference attitude, body to ECI, [x y z w] |
| 319 | `omega_ref` | f64[3] | rad/s | Guidance reference rate, reference axes (body axes once the reference is tracked) |
| 343 | `pointing_error` | f64 | rad | Angle between the estimated attitude and the reference |
| 351 | `tau_int` | f64[3] | N·m | Wheel pointing: integral torque this step, body axes (zero for other laws) |
| 375 | `tau_ff` | f64[3] | N·m | Wheel pointing: disturbance feedforward torque this step, body axes |
| 399 | `star_sun_margin` | f64 | rad | Predicted Sun angle from the star-tracker boresight minus its keep-out |
| 407 | `star_earth_margin` | f64 | rad | Predicted Earth-limb angle from the star-tracker boresight minus its keep-out |
| 415 | `payload_on` | bool | - | Payload powered |
| 416 | `unit_failed` | bool[UNITS] | - | Unit isolated by FDIR, indexed by Unit |
| 433 | `wheel_drag` | f64[MAX_WHEELS] | N·m | Torque each wheel fails to deliver, against its spin, low-pass filtered: bearing drag for trending |
| 481 | `r_est` | f64[3] | m | Navigation: estimated position, ECI |
| 505 | `v_est` | f64[3] | m/s | Navigation: estimated velocity, ECI |
| 529 | `nav_source` | KnowledgeSource | - | Source of r_est and v_est |
| 530 | `nav_sigma` | f64[6] | m, m/s | Navigation: 1σ of [position (3), velocity (3)] from the filter covariance, ECI axes |
| 578 | `nav_nis` | f64 | - | Navigation: NIS of this step's fix (6 dof; 0 if none) |
| 586 | `nav_fix_age` | f64 | s | Navigation: time since the last fix the filter used |
| 594 | `nav_rejected` | u8 | - | Navigation: fixes rejected in a row, saturating at 255 |
| 595 | `cmd_last_seq` | u8 | - | Sequence number of the last command handled |
| 596 | `cmd_last_status` | CommandStatus | - | What happened to it |
| 597 | `queue_depth` | u8 | - | Commands waiting in the onboard queue |
| 598 | `event_kind` | FswEvent[EVENTS] | - | Events this step |
| 602 | `event_arg` | u8[EVENTS] | - | Event argument (see FswEvent) |
| 606 | `event_detail` | u8[EVENTS] | - | Event detail (see FswEvent) |
