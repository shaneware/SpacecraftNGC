# SpacecraftNGC

SpacecraftNGC is a desktop simulator for small-satellite attitude control. It is built to teach guidance, navigation and control (GNC).

You configure a CubeSat, fly it through a realistic space environment, and watch its sensors, flight software and actuators work. A built-in Learn tab explains the theory behind each feature, and a Quiz tab tests it.

The reference vehicle is a 6U CubeSat. Presets cover 3U, 12U and a 150 kg ESPA-class microsat.

## What it can do

**Dynamics and environment**
- Rigid-body attitude dynamics on a two-body orbit, with J2 for orbit design.
- Earth's magnetic field from IGRF-14 to degree 13, rotating with the Earth. A simpler dipole is available for quick looks.
- Four disturbance torques, each switchable: gravity gradient, the bus's residual magnetic dipole, aerodynamic drag, and solar radiation pressure. Drag and solar pressure act through a center-of-mass offset.
- Sun direction and eclipse, with solar power on the faces you choose.

**Sensors**, each modeled from a real datasheet with its source shown:

| Sensor | Model |
|---|---|
| IMU (gyro + accelerometer) | Analog Devices ADIS16505-1 |
| Magnetometer | PNI RM3100 |
| Sun sensor | NewSpace Systems NFSS-411 |
| Star tracker | Blue Canyon Technologies NST |

They include noise, bias, quantization, sample rates, and availability limits such as eclipse and the star tracker's Earth and Sun keep-out cones. Each one can be turned off.

**Actuators**
- Magnetorquer rods (NewSpace NCTR-M002 class). Place them on any face.
- Reaction wheels (Blue Canyon RWP050), with torque and momentum limits and magnetic momentum dumping.

**Estimation**
- *MEKF*: a multiplicative extended Kalman filter that estimates attitude and gyro bias together. It propagates with the gyro and corrects with every star-tracker, sun-sensor and magnetometer sample, weighted by its datasheet noise. A NEES panel shows whether the filter's own covariance is honest.
- *Sensor feedback (rate from gyro)*: the raw gyro rate, the magnetometer field, and attitude from the star tracker or from Sun plus magnetometer (TRIAD or QUEST). When nothing measures attitude, the estimate dead-reckons and drifts with the gyro bias.
- *Perfect knowledge*: the controller sees the true state. This isolates control problems from estimation problems.

**Ground calibration** (from telemetry only)
- Magnetometer hard iron, soft iron and alignment, in two steps: an ellipsoid fit against IGRF, then alignment to the star tracker.
- Gyro scale factor, axis alignment and bias, fitted against star-tracker rates.
- A wheel-driven calibration maneuver provides the excitation. The Calibration page grades each fit against the simulation's truth.

**Control laws**: free tumble, B-dot detumbling, gyro rate damping, PD pointing with magnetorquers, PD pointing with reaction wheels, and a calibration maneuver.

**Analyses**
- Single runs.
- Monte Carlo campaigns with dispersed initial conditions, showing 5–95% bands and the convergence rate.

**Reference mission and requirements**
- RefSat-6, a 6U Earth-observation mission in a 500 km sun-synchronous orbit.
- 21 traceable requirements. Those that can be checked so far have an automated check; the rest name the phase that will add one.

**Flight software in Python and C++**
- The flight software talks to the simulator only through generated, fixed-size messages: a parameter table once at start, then sensor data in and commands and telemetry out each step.
- The whole flight software also exists in C++ (`fsw_cpp/`): every estimator and control law, the MEKF, the onboard IGRF model. It runs under flight rules: no heap allocation after start-up (tested), no exceptions, warnings as errors.
- In the simulator the C++ runs as a separate Linux process (inside WSL on Windows) that exchanges the same messages over pipes: software in the loop.
- A back-to-back test replays Python runs' inputs into the C++ and compares every output. They agree to 8e-14 (requirement SIM-004).

**Learning content**: 26 topics with worked examples and quizzes, from reference frames through Kalman filtering and ground calibration to C++ for flight software.

## Install and launch

You need Python 3.11 or newer. It is tested on 3.14 with numpy 2.4, scipy 1.17 and matplotlib 3.10.

```bash
python -m venv .venv
.venv\Scripts\activate            # Windows  (macOS/Linux: source .venv/bin/activate)
pip install -r requirements.txt
python main.py
```

The window opens with a working default: a 6U CubeSat tumbling at about 3.5 °/s. It has three magnetorquers, four sensors and B-dot control.

## A first run (five minutes)

1. Click **▶ Run Simulation** at the bottom of the left panel. The default 1.5-hour run takes about 30 seconds. The status bar shows progress.
2. When it reads *Simulation complete*, look at the **Attitude & Power** plots in the center. The body rate |ω| falls as B-dot removes the tumble.
3. Press **▶ Play** under the 3D view to replay the run, or drag the slider to scrub through it. Switch the frame between **ECI**, **LVLH**, **Body** and **Heliocentric** to see the same motion from different viewpoints.
4. Open **📖 Learn** on the right and read *B-dot Detumbling Algorithm*. Then try its questions in **Quiz**.

## Finding your way around

The window has three columns.

### Left: build the spacecraft and set up the run

**🛸 Spacecraft**
- **Bus and Mass Properties**: pick a **Bus preset**, or edit the mass, dimensions, center-of-mass offset and residual magnetic dipole. The latter two are entered as `x, y, z`.
- **Torque Rods**: add rods with **+ Add**, or by clicking a face of the bus drawing.
- **Solar Panels**: choose which faces carry cells.
- **Reaction Wheels**: add a wheel on any axis.
- **Sensors**: add sensors, move them, or remove them. Each row shows the product and where it is mounted.

**⚙ Sim Config**
- **Scenario** (top): pick a named scenario and click **Apply Scenario** to set up the whole run in one click. This is the fastest way to explore. See the list below.
- **Orbit**: altitude, inclination and orientation, the epoch, the duration, and the **Fidelity** preset:
  - Quick: about 7 s per orbit.
  - Standard: about 20 s per orbit.
  - High: about 2.5 min per orbit.

  It also has the **Disturbance Torques** checkboxes.
- **Control**: the control law and its gains, the **State Estimation** choice with a feedback checkbox per sensor, and **Flight Software → Runs**, which sets where the flight software executes: Python in process, Python through the byte format, or the C++ process. The first C++ run in a session checks the build; if the C++ cannot be built or started, a dialog says why.
- **Sensors**: each sensor's error model. **Datasheet…** shows every value and its source, and **Enable** turns the sensor on or off.
- **Monte Carlo**: the number of runs and the dispersions.
- **Init State**: initial attitude, body rates and wheel momentum.

At the bottom are **▶ Run Simulation**, **■ Stop** and **🎲 Monte Carlo**.

### Center: see what happened

A 3D view of the spacecraft and Earth, with playback controls, sits beside five plot pages:

- **Attitude & Power**: attitude error, body rates, magnetic field and power.
- **Sensors & Estimation**: what the flight software believed against the truth, shaded by which sensor it was relying on, plus each sensor's availability. With the MEKF it adds the estimated gyro bias and a NEES panel that says whether the filter is consistent, overconfident or underconfident.
- **Actuators**: commanded against delivered dipole and torque, and wheel momentum.
- **Disturbances**: the size of each disturbance torque, and the momentum each one would store.
- **Calibration**: the ground calibration fitted to this run's telemetry, graded against the truth. Best after the *Calibration pass* scenario.

The status bar summarizes the run: settling time, residual rate, knowledge error and average power. After a Monte Carlo campaign it adds the convergence rate.

### Right: learn

- **📖 Learn**: 26 topics, from reference frames and orbital mechanics through sensors, estimation, Kalman filtering, calibration, disturbances, requirements, the flight-software interface and C++ for flight software.
- **Quiz**: questions for the topic you're reading.

**File → Reset to Defaults** restores the starting configuration at any time.

## Scenarios

| Scenario | What it shows |
|---|---|
| Post-deployment tumble (B-dot) | Detumbling from 8 °/s with only a magnetometer |
| Gyro rate damping | The same tumble damped with the gyro; the rate settles to the gyro bias |
| Magnetometer next to the torque rods | Why rods and magnetometers must not run at the same time |
| Fine pointing with reaction wheels | A 30° slew with the star tracker in the loop |
| Star tracker outages (dead reckoning) | The estimate drifting while the Earth blinds the tracker |
| Star tracker outages with an MEKF | The same outages with gyro-bias estimation: 77° becomes 3.6° |
| Wheel saturation and momentum dumping | Magnetorquers unloading nearly full wheels |
| RefSat-6: detumble (ADCS-001) | The reference mission's detumble requirement case |
| RefSat-6: which disturbance dominates? | Inertial hold where all motion comes from disturbances |
| RefSat-6: low orbit, drag dominates | The same hold at 350 km, where drag grows tenfold |
| RefSat-6: attitude knowledge with an MEKF (ADCS-003) | The knowledge requirement case, with the filter's consistency check |
| Calibration pass: maneuver for ground calibration | Uncalibrated sensors, a calibration maneuver, and the Calibration page |
| Larger bus: ESPA-class microsat with CubeSat actuators | What undersized actuators look like |
| ConOps quick look (perfect knowledge) | A fast first answer before adding sensor realism |

Each scenario's description, shown under the selector, says what to look for.

## Tips

- **Start fast, then add realism.** Use Quick fidelity and perfect knowledge to get a first answer. Then turn on sensor feedback and Standard fidelity to see what changes.
- **Isolate one effect at a time.** Switch off disturbances or sensors one by one to see which one is causing what you see.
- **Apply a scenario first, then customize.** Applying a scenario resets the sensor suite and, for mission scenarios, the bus.
- **Keep long studies on Quick.** A 100-run Monte Carlo on Standard fidelity takes about half an hour.

## Command-line tools

Run these from the repository root with the virtual environment active.

```bash
# Check the reference mission's requirements (several minutes; --fast runs only the quick checks)
python -m spacecraft_ngc.verification
python -m spacecraft_ngc.verification --fast
python -m spacecraft_ngc.verification ADCS-001 --markdown results.md

# Regenerate the flight-software messages (Python, C++ header, ICD) after editing messages.toml
python -m spacecraft_ngc.fsw.generate
python -m spacecraft_ngc.fsw.generate --check      # fails if generated files are stale

# Build and test the C++ flight software (Linux, or WSL on Windows; the first build downloads Eigen and GoogleTest)
python -m spacecraft_ngc.fsw.cpp build
python -m spacecraft_ngc.fsw.cpp test
python -m spacecraft_ngc.fsw.cpp bench            # time one step through the pipe

# Compare the C++ flight software with the Python reference (about two minutes)
python -m spacecraft_ngc.fsw.back_to_back

# Run the test suite (a few minutes)
python -m unittest discover -s tests
```

[CPP_FLIGHT_SOFTWARE.md](CPP_FLIGHT_SOFTWARE.md) is the guide to the C++: setup, running it from the GUI, the command line and Python, changing it, and troubleshooting. The C++ needs g++ (C++20) on Linux, or inside WSL on Windows. CMake and Ninja are installed per user without root if missing (`fsw_cpp/tools/setup_wsl_tools.sh`). The build goes to `~/.cache/spacecraftngc/fsw_cpp-build` in the Linux file system. Tests that need the C++ are skipped when it can't be built.

## Project layout

```
main.py                       launch the GUI
spacecraft_ngc/
  simulation.py               the simulation loop: truth → sensors → flight software → actuators → dynamics
  physics/                    attitude dynamics, orbit, IGRF, atmosphere, disturbances, wheels, rods
  sensors/                    IMU, magnetometer, sun sensor, star tracker
  estimation.py, mekf.py      estimators that run on the flight-software side, and the MEKF math
  consistency.py              NEES and NIS: is a filter's covariance honest?
  ground/                     ground calibration tools that work from downlinked telemetry only
  control/                    control laws and attitude determination (TRIAD, QUEST)
  fsw/                        message schema and generator, ICD, parameter table (uplink), runtime targets, C++ process client, back-to-back test
  analysis/                   single run and Monte Carlo
  mission.py, verification.py reference mission, requirements and their checks
  scenarios.py, buses.py      named scenarios and bus presets
  catalog.py                  datasheet values with sources
  education/                  Learn topics and quizzes
  gui/                        the Tkinter application
CPP_FLIGHT_SOFTWARE.md        guide to building, running and changing the C++ flight software
fsw_cpp/                      the C++ flight software: CMake project, include/ngc, src, the ngc_fsw process, GoogleTest tests
tests/                        golden-file, physics, interface, environment and requirement tests
```

Most parts are registries: control laws, estimators, sensors, disturbances, field models, scenarios, analyses, bus presets and Learn topics. To add one, append an entry, and the GUI picks it up.

## Limitations

The simulator is for teaching and analysis, not flight qualification.

- The atmosphere is an exponential model with no solar-cycle variation.
- The surface model ignores self-shadowing.
- There is no GNSS receiver model: the flight software receives the true orbit.
- Calibrations are fitted but not yet uploaded to the flight software. The parameter table exists, but each run draws new constant sensor errors, so a calibration from one run would not fit the next. Persistent per-unit errors come with Phase 5.
- Two RefSat-6 requirements still fail by design, pending later phases: pointing (control design) and whole-orbit knowledge (nadir pointing).
