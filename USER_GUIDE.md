# SpacecraftNGC user guide

SpacecraftNGC runs in your web browser. You configure a small satellite, fly it, and read what its sensors, flight software and actuators did. Everything on screen explains itself when you rest the pointer on it.

This guide covers starting the app, the guided tours, the learning layer, each settings panel, the result pages and the shortcuts. The [README](README.md) covers what the simulator models and the command-line tools.

## Contents

1. [Start the app](#1-start-the-app)
2. [The home page](#2-the-home-page)
3. [The workspace at a glance](#3-the-workspace-at-a-glance)
4. [Guided tours](#4-guided-tours)
5. [Hover to learn, lessons and quizzes](#5-hover-to-learn-lessons-and-quizzes)
6. [Configure the spacecraft and the run](#6-configure-the-spacecraft-and-the-run)
7. [Run, stop and the ten analyses](#7-run-stop-and-the-ten-analyses)
8. [Read the results](#8-read-the-results)
9. [The 3D view and the timeline](#9-the-3d-view-and-the-timeline)
10. [Operations: telemetry, trends and drills](#10-operations-telemetry-trends-and-drills)
11. [Undo, the command palette and shortcuts](#11-undo-the-command-palette-and-shortcuts)
12. [The hosted demo](#12-the-hosted-demo)
13. [Troubleshooting](#13-troubleshooting)

## 1. Start the app

```bash
pip install -r requirements.txt
python main.py
```

The browser opens at http://127.0.0.1:8080. Options:

| Command | Does |
|---|---|
| `python main.py --port 9000` | Serve on another port |
| `python main.py --no-browser` | Don't open a browser tab |
| `python main.py --hosted` | Serve as the public demo (limits below) |
| `python -m spacecraft_ngc.web record` | Record the tours' runs so the tours answer at once (about 6 minutes) |

Each browser tab is its own workspace. Two tabs can hold two configurations side by side.

## 2. The home page

The home page (`/`) is a short introduction for a first-time visitor:

- the spacecraft, RefSat-6, turning in 3D;
- three tour cards: start one with a click, or Tab to it and press Enter;
- the engineering evidence: unit tests, C++ tests, back-to-back cases, lessons and questions, counted from the source;
- the requirement table: every requirement of the reference mission with its last measured value and status, read from the latest verification run;
- the architecture: simulation, messages, Python or C++ flight software, C&DH, ground.

**Open the workspace** takes you to `/app`.

## 3. The workspace at a glance

```
header:   Scenario ▾ · ↶ ↷ · ▶ Run ▾ · ■ · progress ············ Tour · Learn · ⌕ · ☀
rail │ settings panel │ 3D view, status card, event log │ chart pages
timeline: ▶ time ━━━━━●━━━━━ eclipses, contacts, events · speed
```

- **Header.** The scenario, undo and redo, **Run** and its menu of analyses, Stop (while running), the progress bar with the time left, **Tour**, **Learn**, the command palette and the light or dark theme.
- **Rail.** Eight settings panels. Click one to open it and click it again, or ✕, to close it and give the charts the room.
- **Centre.** The 3D view; the status card (before a run, the scenario's description and anything that would stop the run; after it, the key numbers); the event log.
- **Charts.** Three groups, **Flight**, **Operations** and **Analysis**, each with its pages.
- **Timeline.** One time for every view.

## 4. Guided tours

Three tours walk through an operational scenario on the live app. Each card dims the page around one real control and explains it.

| Tour | Story | Takes |
|---|---|---|
| 1. B-dot detumble | RefSat-6 has just left the deployer, tumbling at 8 °/s. Stop the tumble with magnetorquers alone, then prove it across twenty launches. | about 8 min |
| 2. Fly an imaging pass | Image an agricultural field from 500 km: slew, track, return. Check the pointing budget and the loop margins. | about 10 min |
| 3. A wheel seizes | A wheel seizes in nadir pointing. Fault protection responds; the ground finds out at the next pass. Diagnose a quiet fault in a graded drill. | about 10 min |

Start one from the home page, from **Tour** in the header, or at `/app?tour=detumble`, `imaging` or `wheel`.

On each card:

- **Next** moves on. **Back** goes back. ✕ or Esc leaves the tour; nothing you did is lost.
- A step that asks you to do something offers to do it for you (**Load it for me**, **Run it for me**, **Open the lesson**…). Or do it yourself on the highlighted control: the tour notices and moves on.
- Runs replay from recordings made by this version of the code. The status card says "replayed from a recording" and offers **Run it live**.
- **What this demonstrates** says what the step proves: the requirement, the number measured, the engineering skill.
- The last card sums up what the tour demonstrated, quoting the numbers from the runs you just saw.

## 5. Hover to learn, lessons and quizzes

**Bubbles.** Rest the pointer on any control, chart or number for a moment (1.5 s) and a bubble explains it. Keyboard users get the same bubble when a control has focus. A bubble stays open while the pointer is on it, so its link is easy to reach. Click anywhere else, or press Esc, to close it. The ⓘ next to a panel or chart title opens its bubble at once.

On a chart, the bubble opens at the card's top-right corner, so it never covers the data under the pointer. Plotly's own tooltip, with the values, still shows at once.

**Learn more** opens the full lesson in a drawer beside the work, scrolled to the matching section. A lesson has:

- the theory, section by section, with key points;
- a worked example with real numbers;
- a quiz at the end. Pick an answer: the right one turns green, a wrong one red, and the explanation follows. **Next question** moves on, and **Start again** resets the lesson's quiz.

**The lesson index.** **Learn** in the header (or the L key) opens the index: 58 lessons in groups from foundations to operations, with a search box. The arrow at the top of a lesson returns to the index.

## 6. Configure the spacecraft and the run

The fastest start is a **scenario** from the header: it sets up the whole run in one step and describes what to look for. Then change what you want. Every change is undoable.

### Bus

- **Bus preset**: 3U, 6U or 12U CubeSat, or a 150 kg ESPA-class microsat.
- **Hardware layout**: the RefSat-6 flight layout installs its sensors and actuators where the reference design puts them.
- **Dimensions and mass**, with the inertia shown as chips.
- **Disturbance sources**: the centre-of-mass offset, the residual dipole, and a switch for each torque (gravity gradient, residual dipole, aerodynamic, solar radiation pressure).
- **Solar arrays**: a button per face. Or choose **Array** in the 3D view's toolbar and click a face.

### Actuators

- **Magnetorquer rods**: the list, with remove buttons; add one on a face or an internal axis with its maximum dipole.
- **Reaction wheels**: add one on an axis, from a catalogue product.
- **Click to place in 3D**: choose **Rod**, **Array** or **Sensor**, then click a face of the bus in the 3D view.

### Sensors

- Each sensor on board, with a switch to turn it off. Expand it for its error model; **Datasheet** shows every value and its source.
- **Add a sensor** by type, product and face.
- **Flight unit**: a named hardware unit flies the same errors every run (blank means a new unit each run). The uploaded calibration, if any, shows here.

### Control

- **Control law** and its gains: none, B-dot, rate damping, PD (rods), PD, PID or LQR (wheels), the calibration manoeuvre, sun-safe.
- **Estimator**: sensor feedback (rate from the gyro), the MEKF, or perfect knowledge; which sensors feed it; the vector method and the onboard field model.
- **Flight software**: the rate, and where it runs: Python in process, or the C++ build as a separate process (local only; it needs WSL on Windows).
- **Initial state and target**: attitude, body rate and target attitude.

### Orbit

- The orbital elements and the epoch, with the altitude and date shown.
- **Run**: the duration and the output step, and the fidelity:

  | Fidelity | Use it for | Speed |
  |---|---|---|
  | Quick | first answers, tours, checks | fastest |
  | Standard | pointing numbers, calibration | the default |
  | High | final numbers | slowest |

- **Onboard navigation**: the orbit filter or the true orbit, and its settings.

### Mission

- **Fly mission phases with the mode manager and a ground team** switches from one control law to the full mission: separation, sun-safe, commissioning, nominal, imaging.
- The first and last phase, the ground stations, the imaging targets, and the operations, mode-manager and battery parameters.

### Faults

Twelve faults, each a card with a switch: wheel failure and friction, star-tracker loss and latch-up, gyro failure and bias jump, a stuck magnetometer or rod, magnetometer saturation, an external torque, a GNSS outage or position jump. An armed fault shows its parameters, such as the onset time. A fault acts on the truth; the flight software has to find it from its sensors.

### Analyses

Each analysis is a card with its parameters and its own **Run** button. The same analyses are in the menu beside the header's Run.

## 7. Run, stop and the ten analyses

**Run** (or Ctrl+Enter) flies the configuration once. The progress bar shows the stage, the percentage and the time left. **Stop** ends the run at once; the previous result stays on screen.

| Analysis | Answers | Opens |
|---|---|---|
| Run Simulation | What does this configuration do? | Attitude & Power |
| Monte Carlo | Does it work across dispersed launches and hardware? Bands on every chart. | Attitude & Power |
| Tip-off MC | How long from separation to sun-safe, over the tip-off rate box? | Attitude & Power |
| Linear Analysis | What are the pointing loop's margins? | Frequency Response |
| Pointing Budget | Does one imaging strip meet APE, RPE and geolocation? | Pointing Budget |
| Gain Design | Which bandwidth and damping give the best pointing? | Design |
| Sizing | Are the actuators big enough, with margin? | Design |
| Data Budget | Does the data fit the contacts? | Telemetry |
| Anomaly Drill | Can you diagnose a hidden fault from telemetry? | Drill |
| Lifetime | Do the battery, wheels and orbit last the mission? | Lifetime |

Campaigns run in parallel processes. **Parallel processes** on their cards sets how many; 0 means every core but one.

## 8. Read the results

The **status card** shows the run's key numbers (settled, final rate, knowledge, power, plus each analysis's own), and each number explains itself on hover.

Every chart card has a title, a one-line subtitle saying what to look for, and a headline number. Requirement limits are drawn as dashed lines, and the status colours (green, amber, orange, red) always come with a word.

**Flight**

- **Attitude & Power**: attitude error, body rates, control torque, solar power with eclipses.
- **Estimation**: what the flight software believed against the truth, the rate error, which sensors were available; with the MEKF, the NEES consistency check.
- **Navigation**: the onboard orbit's error in radial, along-track and cross-track inside its 3σ; satellites and the solution source; the clock.
- **Actuators**: commanded against delivered dipole and torque; wheel momentum.
- **Disturbances**: each torque, and the momentum it would store.
- **Calibration**: the ground calibration fitted from the run's telemetry, graded against the truth, with **Upload to the flight software** after a calibration pass.

**Operations** and **Analysis**: see sections 10 and 7.

Hovering a time chart draws a crosshair on all of them. Zooming one (drag across it) zooms them all; double-click to reset.

## 9. The 3D view and the timeline

**The 3D view.** **Bus** shows the spacecraft in its orbit frame (x along the track, y the orbit normal, z up) with the Sun, nadir, magnetic field and velocity. **Orbit** shows the Earth to scale with the orbit flown and the spacecraft on it; the altitude is drawn four times higher so it can be seen, as the caption says. Drag to turn the view; scroll to zoom.

**The timeline.** One time drives every view: the 3D view, a cursor on every time chart, and the status card.

- Play and pause with the button or Space. Playback stops at the end.
- Drag the slider, click any time chart, or step with ← and →.
- Choose the speed: 1×, 4×, 16× or 64×.
- The track marks eclipses, ground contacts and events. Clicking an event-log row jumps to it.

## 10. Operations: telemetry, trends and drills

These pages fill after a mission run, because the ground segment makes the telemetry.

- **Modes & Operations**: the system and ADCS modes against the mission phases, pointing error in each mode, the battery with contacts shaded, the units fault protection isolated. The event log lists the flight-software events and the ground's actions; its **navigation** switch adds the navigation events.
- **Telemetry**: choose any housekeeping parameter and see it as the ground received it, with the gaps between passes; the events received on the ground. After a Data Budget: the recorder, the wait for a pass, the link margin and the contacts.
- **Trends**: the limit table for every trended parameter (worst value, limit, when it was first crossed). Click a row for its trend with its limits, a fit (none, line, ramp, step) and its per-orbit minimum, mean and maximum.
- **Drill**: an anomaly drill hides the truth the way a real ground team can't see it: the Flight and Analysis pages and the 3D attitude disappear. Diagnose from Telemetry and Trends, then submit the unit, the fault and the onset. The debrief grades the answer and brings the truth back.

## 11. Undo, the command palette and shortcuts

**Undo.** Every change is one step: the header's ↶ and ↷, or Ctrl+Z and Ctrl+Y. Loading a scenario is a step too, so Ctrl+Z puts back what you had.

**Command palette.** Ctrl+K, then type: scenarios, tours, lessons, pages, panels and analyses. Enter takes the top match.

| Key | Does |
|---|---|
| Ctrl+Enter | Run |
| Space | Play or pause |
| ← / → | Step back or forward |
| Ctrl+Z / Ctrl+Y | Undo / redo |
| Ctrl+K | Command palette |
| L | Open or close the lessons |
| ? | The shortcut list |
| Esc | Close a bubble or a dialog; leave a tour |

Keys don't fire while you type in a field. Space is left to a switch, checkbox or slider that has keyboard focus. Enter activates a focused button.

## 12. The hosted demo

`python main.py --hosted` (or the Docker image) serves the app to visitors:

- campaigns are capped at 20 runs and 2 parallel processes, and drills, lifetimes and data budgets at short lengths;
- at most two runs fly at once across all visitors;
- the C++ flight software is not offered;
- closing a tab stops its run.

Build and run the image:

```bash
docker build -t spacecraft-ngc .
docker run -p 8080:8080 spacecraft-ngc
```

The build records the tours, so a visitor's tour never waits on a simulation.

## 13. Troubleshooting

| What you see | Why, and what to do |
|---|---|
| The tours fly each run live, slowly | No recordings for this version of the code. Run `python -m spacecraft_ngc.web record` once. |
| "Run failed" with a C++ message | The C++ flight software could not be built or started. It needs g++ on Linux, or WSL on Windows. See [CPP_FLIGHT_SOFTWARE.md](CPP_FLIGHT_SOFTWARE.md). |
| A page says "Nothing flown yet" | That page needs a run, or a particular analysis or a mission run. Its message says which, and its button runs it. |
| The Calibration page says there is nothing to fit | Quick fidelity flies white sensor noise only: no bias or hard iron exists to calibrate. Fly the pass at Standard. |
| The status card lists a problem before a run | Something would stop the run, such as no actuators at all. Fix it, or press Ctrl+Z. |
| The machine is slow during a campaign | Set **Parallel processes** lower on the analysis card. |
| The port is in use | `python main.py --port 9000`. |
