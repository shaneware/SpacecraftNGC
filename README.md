# SpacecraftNGC

SpacecraftNGC is a desktop simulator for small-satellite attitude control. It is built to teach guidance, navigation and control (GNC).

You configure a CubeSat, fly it through a realistic space environment, and watch its sensors, flight software and actuators work. A built-in Learn tab explains the theory behind each feature, and a Quiz tab tests it.

The reference vehicle is a 6U CubeSat. Presets cover 3U, 12U and a 150 kg ESPA-class microsat.

## What it can do

**Dynamics and environment**
- Rigid-body attitude dynamics on an orbit with J2, which moves the node 1° a day (the reason for a sun-synchronous orbit) and parts from a two-body orbit by 27 km in an hour.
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
| GNSS receiver | NovAtel OEM719 (space-licensed firmware) |
| Coarse sun sensors | one photodiode per face (generic; values unverified) |

They include noise, bias, quantization, sample rates, and availability limits such as eclipse and the star tracker's Earth and Sun keep-out cones. The GNSS receiver sees more satellites with its antenna toward the zenith and none facing the Earth, and has cold-start and hot-start times. Each one can be turned off.

**Actuators**
- Magnetorquer rods (NewSpace NCTR-M002 class). Place them on any face.
- Reaction wheels (Blue Canyon RWP050), with torque and momentum limits and magnetic momentum dumping.

**Estimation**
- *MEKF*: a multiplicative extended Kalman filter that estimates attitude and gyro bias together. It propagates with the gyro and corrects with every star-tracker, sun-sensor and magnetometer sample, weighted by its datasheet noise. A NEES panel shows whether the filter's own covariance is honest.
- *Sensor feedback (rate from gyro)*: the raw gyro rate, the magnetometer field, and attitude from the star tracker or from Sun plus magnetometer (TRIAD or QUEST). When nothing measures attitude, the estimate dead-reckons and drifts with the gyro bias.
- *Perfect knowledge*: the controller sees the true state. This isolates control problems from estimation problems.

**Onboard navigation and time**
- The flight software never sees the true orbit. A 9-state extended Kalman filter estimates position, velocity and the receiver's slowly varying error from GNSS fixes, weighting each fix by its PDOP and propagating with J2 between fixes. 4.1 m (3σ) with fixes; 36 m after an orbit without them, inside the filter's own 3σ.
- An innovation gate rejects bad fixes, and the filter restarts on the fixes if it keeps disagreeing with them. Every use of the orbit (guidance, keep-out checks, the field model, imaging) takes the filter's solution.
- GNSS time disciplines the on-board clock through a phase-locked loop on the receiver's pulse-per-second: 29 ns while locked, 71 µs after an orbit of holdover, against 0.28 ms from Phase 6's ground time correlation.

**Flight units and ground calibration** (from telemetry only)
- A named hardware unit keeps its fixed sensor errors (misalignment, scale factor, hard and soft iron) on every run; noise and turn-on bias change each run.
- Magnetometer hard iron, soft iron and alignment, in two steps: an ellipsoid fit against IGRF, then alignment to the star tracker.
- Gyro scale factor, axis alignment and bias, fitted against star-tracker rates, from gyro telemetry averaged over each frame as flight gyros report it.
- A calibration maneuver that tracks an onboard attitude profile provides the excitation. The Calibration page grades each fit against the simulation's truth.
- **Upload** the fit to the flight software. It corrects the readings its estimator and control laws use on every later run of that unit; fault detection keeps reading the raw data.

**Control laws**: free tumble, B-dot detumbling, gyro rate damping, PD pointing with magnetorquers, a calibration maneuver, sun-safe (a magnetic spin about the array normal, precessed to the Sun), and wheel pointing with one flight law whose gains come from the ground:
- PD;
- PID by pole placement, with anti-windup (the default);
- LQR by Bryson's rule on the discrete-time model.

Feedforward cancels the predictable gravity-gradient and residual-dipole torques. The flight-software rate is set per run (0.5–10 Hz).

**Modes, guidance and fault protection** (the flight software runs the mission itself)
- Two levels of mode: a system mode (SAFE, COMMISSIONING, NOMINAL) bounds the ADCS modes (DETUMBLE, SUN_SAFE, SUN_POINT, NADIR, TARGET, CALIBRATION, INERTIAL). The allowed pairs are a table.
- Guidance builds each reference from two directions: the array to the Sun, the imager to nadir or rolled across the track over a target's strip (a push-broom imager sweeps the ground, it does not stare), the track axis along the ground track. Slews are rate- and acceleration-limited, and the wheel law tracks the moving reference with feedforward.
- Keep-out checks protect the star tracker from the Sun and Earth, and the imager from the Sun.
- Fault detection, isolation and recovery (FDIR): monitors for a silent IMU, a frozen magnetometer, a magnetometer whose field strength disagrees with the onboard model, a star tracker silent while it should see stars, a wheel off its command, a rod whose current sense disagrees with its command, rate or pointing limits, and low battery. A silent star tracker is power-cycled before it is given up: a latch-up recovers, a dead unit stays isolated. Each wheel's drag is estimated and sent down for trending. Responses go from substituting a source to dropping a mode to safe mode.
- Time-tagged commands: a 16-slot queue, checked on receipt and again on execution, each acknowledged in telemetry.

**Operations and power**
- A simulated ground team works only during station contacts (Svalbard and Fairbanks): it reads the telemetry that has reached the ground, follows a procedure for each mission phase, and plans imaging windows over 24 agricultural targets.
- Telemetry as operators receive it: CCSDS housekeeping packets with chosen resolutions, an on-board recorder played back in contact, a UHF link budget in which range and attitude decide which packets arrive, CRC checks and gap detection on the ground, and time correlation of a drifting on-board clock.
- Five mission phases from the ConOps, from separation through the first image. Fly any range of them; each has an exit criterion and a time limit.
- A simple battery: array power on the faces with cells, against bus, ADCS, wheel, rod, payload and transmitter loads. The state of charge drives mode decisions.
- Twelve faults to inject per run, each with a start time: gyro failure, a gyro bias jump, star-tracker loss, star-tracker latch-up, stuck or saturated magnetometer, failed or seized wheel, growing wheel friction, a rod stuck on or open, a GNSS outage, a bad GNSS solution, and an external torque. Some trip FDIR at once, some only after a power cycle, and two trip nothing at all: they show only in the trends.
- A trends console from received telemetry: yellow and red limits with when each was first crossed, derived parameters such as the load residual (measured load minus the power budget for the reported switch states), per-orbit statistics, line, ramp and step fits with time to the limit, and the event log in words.
- Graded anomaly drills: three orbits of routine operations with a hidden fault and every truth page hidden. Name the unit, the fault and the onset from the telemetry, then read the score and a debrief: the signature, the timeline and the next step.

**Imaging and pointing**
- A push-broom imager from the Simera Sense MultiScape100 datasheet: 4.74 m pixels from 500 km, a 19.4 km swath, 32 TDI stages.
- Guidance rolls across the track to fly a target's strip; the flight software refuses targets beyond 12° off nadir, where the pixels pass 5 m.
- A pointing budget in ECSS terms: absolute and relative pointing error, knowledge error and smear on the line of sight, simulated terms beside stated allocations, and the geolocation and miss-distance budgets.

**Analyses**, each one button with its own tab:
- **Single run.**
- **Monte Carlo**: dispersed runs in parallel processes, a new flight unit each run, from a campaign seed that repeats exactly. It shows 5–95% bands, the convergence rate, the lowest charge, and the ensemble NEES against its χ² band.
- **Tip-off MC**: separations from random tip-off rates, attitudes and orbit positions, plus the corners of the rate box; how low the battery goes.
- **Linear Analysis**: margins, Bode, Nichols, Nyquist and sensitivity in discrete time at the flight-software rate, validated against the full simulation.
- **Pointing Budget**: the budget for a strip at the angle you choose.
- **Gain Design**: PID designs over a grid of bandwidth and damping, margins first, then flown on imaging strips; the most accurate design inside the image-quality limits wins.
- **Sizing**: wheel momentum and torque and rod dipole against GSFC-STD-1000 margins for the design phase.
- **Data Budget**: two days of contacts: the recorder's largest backlog, the wait from recording to the ground, and the link margin at each elevation.
- **Anomaly Drill**: a numbered drill with a hidden fault (any fault, or only the quiet ones), graded on the Drill page.
- **Lifetime**: three years of wear from three orbits of routine operations: battery cycle life, wheel revolutions and zero crossings, rod duty, the drag growth FDIR tolerates, and orbit decay through the solar cycle down to the altitude where the rods run out of authority.
- **Design-review report** from the command line: requirements, pointing, control, sizing and campaigns in Markdown with figures.

**Reference mission and requirements**
- RefSat-6, a 6U Earth-observation mission in a 500 km sun-synchronous orbit, with a flight hardware layout (array on +Y, imager on −Z, star tracker canted away from the Earth).
- 33 traceable requirements. Those that can be checked so far have an automated check; the rest name the phase that will add one.

**Flight software in Python and C++**
- The flight software talks to the simulator only through generated, fixed-size messages: a parameter table once at start, then sensor data in and commands and telemetry out each step.
- The whole flight software also exists in C++ (`fsw_cpp/`): every estimator and control law, the MEKF, the orbit filter, the onboard IGRF model, and the mode manager with guidance, the command queue, FDIR and actuator allocation. It runs under flight rules: no heap allocation after start-up (tested), no exceptions, warnings as errors.
- In the simulator the C++ runs as a separate Linux process (inside WSL on Windows) that exchanges the same messages over pipes: software in the loop.
- A back-to-back test replays Python runs' inputs into the C++ and compares every output: 24 cases, including PID and LQR with feedforward, an uploaded calibration, slews, imaging, calibration, detumble to sun-safe, fault responses from a seized wheel to a latch-up's power cycle and a stuck rod, and the orbit filter through a GNSS outage and a bad solution. Real values agree to within 1e-9, and every mode decision, event and acknowledgement is identical (requirement SIM-004).

**Learning content**: 58 topics with worked examples and 219 quiz questions, from reference frames through Kalman filtering and ground calibration to C++ for flight software, guidance, modes, FDIR, operations, PID and LQR, loop analysis, discrete-time control, push-broom imaging, pointing budgets, campaigns, sizing, gain design, telemetry, the data and link budgets, fault signatures, trending, anomaly resolution, lifetime, onboard orbit determination, GNSS errors, orbit propagation and GNSS time.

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

  It also has the **Disturbance Torques** checkboxes and the **Onboard Navigation** form: the orbit filter or the truth, the uploaded prior's uncertainty, the fix weighting, the process noise, the innovation gate and the restart rule.
- **Control**: the control law and its gains, the **State Estimation** choice with a feedback checkbox per sensor, the **Flight-software rate**, and **Flight Software → Runs**, which sets where the flight software executes: Python in process, Python through the byte format, or the C++ process. The first C++ run in a session checks the build; if the C++ cannot be built or started, a dialog says why.
- **Sensors**: each sensor's error model. **Datasheet…** shows every value and its source, and **Enable** turns the sensor on or off. The calibration box names the **Hardware unit** (blank: a new unit each run), shows the uploaded calibration, and has **Clear calibration**.
- **Mission**: **Fly mission phases with the mode manager** switches from one control law to the mode manager and a ground team. Choose the phases (**From phase**, **Through phase**), a **Hardware Layout** (**Apply Layout** installs the RefSat-6 flight layout on the Spacecraft tab), the ground stations and imaging targets, and the operations, mode manager and battery parameters. A mission run sets its own initial state and duration.
- **Faults**: one box per fault type. **Inject this fault** turns it on for the next run; each has a start time and its own parameters.
- **Init State**: initial attitude, body rates and wheel momentum.

These six tabs are under **Setup**. Each analysis's parameters are on its own tab in one of three groups: **Ensembles tools** (Monte Carlo, Tip-off MC), **Design tools** (Linear Analysis, Pointing Budget, Gain Design, Sizing) and **Operations tools** (Data Budget, Anomaly Drill, Lifetime).

At the bottom are **▶ Run Simulation**, **■ Stop** and one button per analysis.

### Center: see what happened

A 3D view of the spacecraft and Earth, with playback controls, sits beside the plot pages. They are in three groups: **Flight** (the first six below), **Operations** (Modes & Operations, Telemetry, Trends, Drill) and **Analysis** (Frequency Response, Pointing Budget, Design, Lifetime).

- **Attitude & Power**: attitude error, body rates, magnetic field and power.
- **Sensors & Estimation**: what the flight software believed against the truth, shaded by which sensor it was relying on, plus each sensor's availability. With the MEKF it adds the estimated gyro bias and a NEES panel that says whether the filter is consistent, overconfident or underconfident.
- **Actuators**: commanded against delivered dipole and torque, and wheel momentum.
- **Navigation**: the onboard orbit against the truth in radial, along-track and cross-track, inside the filter's ±3σ; the velocity error; the GNSS satellites in each fix and whether the filter used fixes or propagated; and the GNSS-disciplined clock's error, with holdover shaded.
- **Disturbances**: the size of each disturbance torque, and the momentum each one would store.
- **Calibration**: the ground calibration fitted to this run's telemetry, graded against the truth. Best after the *Calibration pass* scenario. After a pass on a named unit, **⇧ Upload calibration to flight software** loads the fit for later runs.
- **Modes & Operations** (mission runs): the system and ADCS mode timeline with the mission phases, pointing error in each mode, the battery with ground contacts shaded, and the units FDIR isolated. Below it, the flight-software events and the ground's actions in one time-ordered log.

- **Frequency Response** (Linear Analysis): Bode, Nichols, Nyquist and sensitivity, with margins, and the linear model against the simulation.
- **Telemetry**: what reached the ground. Any housekeeping field from the archive (real time and playback marked apart), the link margin in each contact against 3 dB, and the recorder. After Data Budget: the two-day recorder, wait, margin and contact plots.
- **Pointing Budget**: the focal plane with the strip, APE along and across the track, the geolocation budget bars, and RPE against window length.
- **Design** (Sizing, Gain Design): margin bars against the Phase A/B/C lines, or APE against bandwidth for each damping ratio, with the current and best designs marked.
- **Trends**: the operations console. A limit table for every trended parameter, the selected trend with its limits and a fit, its per-orbit minimum, mean and maximum, and the events received on the ground.
- **Drill** (Anomaly Drill): the on-call brief, the diagnosis form and, once submitted, the graded debrief. While a drill is open, only Telemetry, Trends and Drill are shown.
- **Lifetime** (Lifetime): the share of each wear allowance used by the end of the mission, and the orbit decay curves with the control floor.

The status bar summarizes the run: settling time, residual rate, knowledge error and average power. Each analysis adds its own summary.

### Right: learn

- **📖 Learn**: 58 topics, from reference frames and orbital mechanics through sensors, estimation, Kalman filtering, calibration, disturbances, requirements, the flight-software interface, C++ for flight software, Phase 4's sun-safe, guidance, modes, FDIR and operations, and Phase 5's control design, loop analysis, imaging, pointing budgets, flight units, campaigns, sizing and gain design, and Phase 6's telemetry packets and resolution, data and link budgets, time correlation, reading telemetry, fault signatures, trending, anomaly resolution and lifetime, and Phase 7's onboard navigation, GNSS errors, orbit propagation and GNSS time. Each analysis opens its topic.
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
| RefSat-6: PID pointing hold (ADCS-002) | Integral action removing the PD law's steady error |
| RefSat-6: LQR with disturbance feedforward | The same hold with LQR gains and predicted torques cancelled |
| RefSat-6: imaging strip and pointing budget (MIS-001..003) | The flight layout, ready for the Pointing Budget, Gain Design and Sizing tools |
| Calibration pass: maneuver for ground calibration | Hardware unit 7, a 10 Hz calibration maneuver, the Calibration page and the Upload button |
| RefSat-6: star-tracker outage on unit 7 (ADCS-016) | Knowledge without the star tracker, with and without unit 7's uploaded calibration |
| Larger bus: ESPA-class microsat with CubeSat actuators | What undersized actuators look like |
| RefSat-6 mission: separation to first image | All five phases, flown by the mode manager and a ground team (several minutes) |
| RefSat-6 mission: one imaging pass | A planned, time-tagged image: slew, track the site, return to nadir |
| RefSat-6 mission: a wheel seizes in nadir pointing | FDIR isolates the wheel, safe mode spins the others down, the ground holds recovery |
| RefSat-6 mission: a GNSS outage in nadir pointing | 40 minutes without fixes: the orbit filter propagates, its 3σ grows to cover the error, and the clock holds over, then re-locks |
| ConOps quick look (perfect knowledge) | A fast first answer before adding sensor realism |

Each scenario's description, shown under the selector, says what to look for.

## Tips

- **Start fast, then add realism.** Use Quick fidelity and perfect knowledge to get a first answer. Then turn on sensor feedback and Standard fidelity to see what changes.
- **Isolate one effect at a time.** Switch off disturbances or sensors one by one to see which one is causing what you see.
- **Apply a scenario first, then customize.** Applying a scenario resets the sensor suite and, for mission scenarios, the bus.
- **Campaigns use every core but one.** Set **Parallel processes** lower to keep the machine responsive. A laptop on battery runs them much slower.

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

# Compare the C++ flight software with the Python reference (24 cases, about three minutes)
python -m spacecraft_ngc.fsw.back_to_back

# Write the design-review report to docs/design-review/ (runs the whole matrix and every campaign: about half an hour)
python -m spacecraft_ngc.report --html
python -m spacecraft_ngc.report --fast             # quick checks only

# Run the test suite (214 tests, about 15 minutes, 10 of them the calibration campaign)
python -m unittest discover -s tests
```

[CPP_FLIGHT_SOFTWARE.md](CPP_FLIGHT_SOFTWARE.md) is the guide to the C++: setup, running it from the GUI, the command line and Python, changing it, and troubleshooting. The C++ needs g++ (C++20) on Linux, or inside WSL on Windows. CMake and Ninja are installed per user without root if missing (`fsw_cpp/tools/setup_wsl_tools.sh`). The build goes to `~/.cache/spacecraftngc/fsw_cpp-build` in the Linux file system. Tests that need the C++ are skipped when it can't be built.

## Project layout

```
main.py                       launch the GUI
spacecraft_ngc/
  simulation.py               the simulation loop: truth → sensors → flight software → actuators → dynamics
  physics/                    attitude dynamics, orbit, IGRF, atmosphere, disturbances, wheels, rods
  sensors/                    IMU, magnetometer, sun sensor, star tracker, GNSS receiver
  estimation.py, mekf.py      estimators that run on the flight-software side, and the MEKF math
  consistency.py              NEES and NIS: is a filter's covariance honest?
  ground/                     ground calibration tools that work from downlinked telemetry only
  control/                    control laws and attitude determination (TRIAD, QUEST)
  fsw/                        message schema and generator, ICD, parameter table (uplink), runtime targets, C++ process client, back-to-back test;
                              the mode manager (flight.py), guidance, the orbit filter (navigation.py), commands, FDIR, allocation
  ops/                        ground stations and targets, the imaging planner, the ground team, mission phases
  comms/                      C&DH: housekeeping packets, the recorder, the link budget, the ground archive, the GNSS-disciplined clock
  faults.py, layouts.py       injectable faults; hardware layouts (RefSat-6 flight layout)
  physics/power.py            the battery and loads
  analysis/                   single run, Monte Carlo and tip-off campaigns (process workers), linear analysis,
                              pointing budget, gain design, sizing
  imaging.py                  the push-broom imager and ground geometry
  report.py                   the design-review report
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
- The linear analysis treats the estimator as exact and the wheels as unsaturated. The validation overlay shows where that stops holding.
- Pointing allocations (payload alignment, thermal distortion, timing, terrain) are stated values, not models.
- The battery margin after a worst-case tip-off (ADCS-017: lowest 0.288 against a 0.25 trip) rests on an assumed 0.6 charge at separation.
- The battery is an energy balance with assumed loads; there is no thermal model.
- Quick fidelity's dipole truth field does not match the onboard IGRF model. With the star tracker blocked, sun-pointing knowledge can reach about 20° at Quick; use Standard for pointing numbers.
