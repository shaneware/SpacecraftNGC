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

## Enum `EstimatorKind`

Which estimator the flight software runs.

| Value | Name | Label |
|---|---|---|
| 0 | `PERFECT` | perfect knowledge (simulation truth) |
| 1 | `RATE_FROM_GYRO` | sensor feedback, rate from gyro |
| 2 | `MEKF` | MEKF: attitude and gyro bias |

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

## Enum `InitStatus`

Result of loading a flight parameter table.

| Value | Name | Label |
|---|---|---|
| 0 | `OK` | accepted |
| 1 | `BAD_PERIOD` | control period not positive |
| 2 | `BAD_ENUM` | an enum byte outside its range |
| 3 | `TOO_MANY_WHEELS` | more wheels than MAX_WHEELS |
| 4 | `BAD_IGRF_DEGREE` | IGRF degree outside 1 to IGRF_NMAX |

## `FswParams` (id 5, 3541 bytes)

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
| 354 | `field_model` | FieldModelKind | - | Onboard reference field model |
| 355 | `igrf_nmax` | u8 | - | Degree of the onboard IGRF (at most IGRF_NMAX) |
| 356 | `igrf_g` | f64[IGRF_COEFFS] | nT | Schmidt semi-normalized g(n, m) at the epoch |
| 1924 | `igrf_h` | f64[IGRF_COEFFS] | nT | Schmidt semi-normalized h(n, m) at the epoch |
| 3492 | `control` | ControlLawKind | - | Control law to run |
| 3493 | `ctrl_kp` | f64 | N·m | Proportional gain (PD laws) |
| 3501 | `ctrl_kd` | f64 | N·m·s | Derivative gain (PD laws, calibration maneuver) |
| 3509 | `ctrl_gain` | f64 | law-specific | B-dot k (A·m²·s/T), rate-damping k (N·m·s) or momentum-dump k (1/s) |
| 3517 | `ctrl_m_max` | f64 | A·m² | Dipole limit |
| 3525 | `ctrl_rate` | f64 | rad/s | Wheel PD slew-rate limit, or calibration-maneuver rate amplitude |
| 3533 | `ctrl_period` | f64 | s | Calibration-maneuver base period |

## `FswInitResult` (id 6, 1 bytes)

The flight software's answer to FswParams: whether it accepted the table.

| Offset | Field | Type | Unit | Meaning |
|---|---|---|---|---|
| 0 | `status` | InitStatus | - | OK, or the first problem found in the table |

## `SensorFrame` (id 1, 321 bytes)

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
| 144 | `n_wheels` | u8 | - | Wheels fitted; only the first n_wheels entries of wheel_h are meaningful |
| 145 | `wheel_h` | f64[MAX_WHEELS] | N·m·s | Momentum of each wheel from its tachometer |
| 193 | `gnss_r` | f64[3] | m | Position, ECI.  No GNSS receiver model yet: the true orbit is passed (a receiver's ~10 m error is negligible here) |
| 217 | `gnss_v` | f64[3] | m/s | Velocity, ECI (true orbit, as gnss_r) |
| 241 | `sim_truth_q` | f64[4] | - | SIMULATION ONLY: true attitude.  Lets 'perfect knowledge' and per-sensor feedback switches run behind this interface; flight builds never read it |
| 273 | `sim_truth_omega` | f64[3] | rad/s | SIMULATION ONLY: true body rate |
| 297 | `sim_truth_B` | f64[3] | T | SIMULATION ONLY: true field, body axes |

## `GroundCommand` (id 2, 32 bytes)

What the ground (or onboard guidance, later) asks the flight software to do.

| Offset | Field | Type | Unit | Meaning |
|---|---|---|---|---|
| 0 | `q_target` | f64[4] | - | Target attitude, body to ECI, [x y z w] |

## `ActuatorCommand` (id 3, 48 bytes)

What the flight software asks of the actuators this step, body axes.  Hardware models allocate it to rods and wheels and apply their limits.

| Offset | Field | Type | Unit | Meaning |
|---|---|---|---|---|
| 0 | `dipole` | f64[3] | A·m² | Magnetic dipole requested from the magnetorquers |
| 24 | `wheel_torque` | f64[3] | N·m | Torque on the bus requested from the reaction wheels |

## `Telemetry` (id 4, 285 bytes)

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
