<!-- GENERATED from spacecraft_ngc/fsw/messages.toml by spacecraft_ngc/fsw/generate.py. Do not edit. -->

# Flight-software interface control document

The messages exchanged every flight-software step between the simulated spacecraft and the
flight software.  Each step the simulation sends **SensorFrame** and **GroundCommand**; the
flight software answers with **ActuatorCommand** and **Telemetry**.

Wire format: fields in the order listed, little-endian, no padding. `f64` is an 8-byte IEEE
double, `u8` and `bool` are one byte (bool is 0 or 1), and an enum is one byte holding the
value's index.

## Constants

| Name | Value | Meaning |
|---|---|---|
| `MAX_WHEELS` | 6 | Most reaction wheels the interface can carry |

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
