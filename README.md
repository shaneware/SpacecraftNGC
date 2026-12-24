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
| Coarse sun sensors | one photodiode per face (generic; values unverified) |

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

**Control laws**: free tumble, B-dot detumbling, gyro rate damping, PD pointing with magnetorquers, PD pointing with reaction wheels, a calibration maneuver, and sun-safe (a magnetic spin about the array normal, precessed to the Sun).

**Modes, guidance and fault protection** (the flight software runs the mission itself)
- Two levels of mode: a system mode (SAFE, COMMISSIONING, NOMINAL) bounds the ADCS modes (DETUMBLE, SUN_SAFE, SUN_POINT, NADIR, TARGET, CALIBRATION, INERTIAL). The allowed pairs are a table.
- Guidance builds each reference from two directions: the array to the Sun, the imager to nadir or to a ground site, the track axis along the ground track. Slews are rate- and acceleration-limited, and the wheel law tracks the moving reference with feedforward.
- Keep-out checks protect the star tracker from the Sun and Earth, and the imager from the Sun.
- Fault detection, isolation and recovery (FDIR): monitors for a silent IMU, a frozen magnetometer, a star tracker silent while it should see stars, a wheel off its command, rate or pointing limits, and low battery. Responses go from substituting a source to dropping a mode to safe mode.
- Time-tagged commands: a 16-slot queue, checked on receipt and again on execution, each acknowledged in telemetry.

**Operations and power**
- A simulated ground team works only during station contacts (Svalbard and Fairbanks): it reads the downlink, follows a procedure for each mission phase, and plans imaging windows over 24 agricultural targets.
- Five mission phases from the ConOps, from separation through the first image. Fly any range of them; each has an exit criterion and a time limit.
- A simple battery: array power on the faces with cells, against bus, ADCS, wheel, rod, payload and transmitter loads. The state of charge drives mode decisions.
- Faults to inject per run, each with a start time: gyro failure, star-tracker loss, stuck magnetometer, failed or seized wheel, external torque.

**Analyses**
- Single runs.
- Monte Carlo campaigns with dispersed initial conditions, showing 5–95% bands and the convergence rate.

**Reference mission and requirements**
- RefSat-6, a 6U Earth-observation mission in a 500 km sun-synchronous orbit, with a flight hardware layout (array on +Y, imager on −Z, star tracker canted away from the Earth).
- 22 traceable requirements. Those that can be checked so far have an automated check; the rest name the phase that will add one.

**Flight software in Python and C++**
- The flight software talks to the simulator only through generated, fixed-size messages: a parameter table once at start, then sensor data in and commands and telemetry out each step.
- The whole flight software also exists in C++ (`fsw_cpp/`): every estimator and control law, the MEKF, the onboard IGRF model, and the mode manager with guidance, the command queue, FDIR and actuator allocation. It runs under flight rules: no heap allocation after start-up (tested), no exceptions, warnings as errors.
- In the simulator the C++ runs as a separate Linux process (inside WSL on Windows) that exchanges the same messages over pipes: software in the loop.
- A back-to-back test replays Python runs' inputs into the C++ and compares every output: 16 cases, including slews, imaging, calibration, detumble to sun-safe and fault responses. Real values agree to within 1e-11, and every mode decision, event and acknowledgement is identical (requirement SIM-004).

**Learning content**: 31 topics with worked examples and quizzes, from reference frames through Kalman filtering and ground calibration to C++ for flight software, sun-safe, guidance, modes, FDIR and mission operations.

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
- **Mission**: **Fly mission phases with the mode manager** switches from one control law to the mode manager and a ground team. Choose the phases (**From phase**, **Through phase**), a **Hardware Layout** (**Apply Layout** installs the RefSat-6 flight layout on the Spacecraft tab), the ground stations and imaging targets, and the operations, mode manager and battery parameters. A mission run sets its own initial state and duration.
- **Faults**: one box per fault type. **Inject this fault** turns it on for the next run; each has a start time and its own parameters.
- **Monte Carlo**: the number of runs and the dispersions.
- **Init State**: initial attitude, body rates and wheel momentum.

At the bottom are **▶ Run Simulation**, **■ Stop** and **🎲 Monte Carlo**.

### Center: see what happened

A 3D view of the spacecraft and Earth, with playback controls, sits beside six plot pages:

- **Attitude & Power**: attitude error, body rates, magnetic field and power.
- **Sensors & Estimation**: what the flight software believed against the truth, shaded by which sensor it was relying on, plus each sensor's availability. With the MEKF it adds the estimated gyro bias and a NEES panel that says whether the filter is consistent, overconfident or underconfident.
- **Actuators**: commanded against delivered dipole and torque, and wheel momentum.
- **Disturbances**: the size of each disturbance torque, and the momentum each one would store.
- **Calibration**: the ground calibration fitted to this run's telemetry, graded against the truth. Best after the *Calibration pass* scenario.
- **Modes & Operations** (mission runs): the system and ADCS mode timeline with the mission phases, pointing error in each mode, the battery with ground contacts shaded, and the units FDIR isolated. Below it, the flight-software events and the ground's actions in one time-ordered log.

The status bar summarizes the run: settling time, residual rate, knowledge error and average power. After a Monte Carlo campaign it adds the convergence rate.

### Right: learn

- **📖 Learn**: 31 topics, from reference frames and orbital mechanics through sensors, estimation, Kalman filtering, calibration, disturbances, requirements, the flight-software interface, C++ for flight software, and Phase 4's sun-safe, guidance, modes, FDIR and operations.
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
| RefSat-6 mission: separation to first image | All five phases, flown by the mode manager and a ground team (several minutes) |
| RefSat-6 mission: one imaging pass | A planned, time-tagged image: slew, track the site, return to nadir |
| RefSat-6 mission: a wheel seizes in nadir pointing | FDIR isolates the wheel, safe mode spins the others down, the ground holds recovery |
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
  fsw/                        message schema and generator, ICD, parameter table (uplink), runtime targets, C++ process client, back-to-back test;
                              the mode manager (flight.py), guidance, commands, FDIR, allocation
  ops/                        ground stations and targets, the imaging planner, the ground team, mission phases
  faults.py, layouts.py       injectable faults; hardware layouts (RefSat-6 flight layout)
  physics/power.py            the battery and loads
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
- Two RefSat-6 requirements still fail, both for one cause: the PD wheel law leaves a steady error of about 0.1° against the residual-dipole torque. ADCS-002 (pointing) and ADCS-005 (settle within 0.1° after a 30° slew; the slew itself takes 74 s) wait for integral action or disturbance feedforward in Phase 5.
- The battery is an energy balance with assumed loads; there is no thermal model.
- Quick fidelity's dipole truth field does not match the onboard IGRF model. With the star tracker blocked, sun-pointing knowledge can reach about 20° at Quick; use Standard for pointing numbers.
