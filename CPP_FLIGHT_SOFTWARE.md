# The C++ flight software: a user's guide

This guide shows how to build, run, test and change the C++ flight software in `fsw_cpp/`, and how it connects to the Python simulator. On Windows it runs inside WSL. The ICD (`spacecraft_ngc/fsw/ICD.md`) lists every message field, and the **📖 Learn** tab has four C++ topics with quizzes.

## Why it exists

The simulator models the spacecraft: orbit, environment, sensors, actuators and dynamics. The *flight software* is the code that would run on the spacecraft's computer: the estimators that work out the attitude, and the control laws that command the actuators. The two meet only at fixed-size messages.

The flight software exists twice:

- **Python** (`spacecraft_ngc/estimation.py`, `control/`): the reference. Easy to read, change and plot.
- **C++** (`fsw_cpp/`): the same algorithms written the way flight code is written. It is the version that will run on a Raspberry Pi as the flight computer (processor in the loop, Phase 7).

The C++ has three purposes:

1. **Show flight-software practice in working code**: fixed memory, no exceptions, every input checked at the boundary, the same output for the same input.
2. **Run inside the simulator** in place of the Python (*software in the loop*, SIL). Plots, scenarios, Monte Carlo and requirement checks then run on the C++ with no other change.
3. **Prove the port is right.** A back-to-back test feeds the C++ exactly the inputs a Python run saw and compares every output. The two agree to within 1e-11, and every mode decision and event is identical.

Every C++ file explains its math, physics and control theory, and the C++ traps at the line where they occur. Reading the source is meant to teach both.

## What it can do

| Area | Implemented in C++ |
|---|---|
| Estimators | Perfect knowledge (truth, for control studies); rate from gyro with TRIAD or QUEST attitude; the multiplicative extended Kalman filter (MEKF) with star-tracker, Sun-sensor and magnetometer updates and gyro-bias estimation |
| Control laws | Free tumble, B-dot detumbling, gyro rate damping, PD pointing with magnetorquers, PD pointing with reaction wheels, calibration maneuver, sun-safe |
| Mode manager | System and ADCS modes as constexpr tables; guidance (two-vector targets, rate- and acceleration-limited slews, keep-out checks); a 16-slot time-tagged command queue; FDIR monitors, isolation and responses; allocation to each rod and wheel |
| Onboard models | IGRF geomagnetic field up to degree 13, or a fixed dipole; Sun direction; Greenwich sidereal time |
| Attitude math | Quaternions, TRIAD, QUEST, attitude covariance from vector measurements |
| Configuration | One parameter table (`FswParams`, 4,220 bytes), sent once at start, as a ground station would uplink it |

**Flight rules it follows**

- **No heap allocation after start-up.** A test replaces `operator new` with a counting version, runs every estimator with every control law, and requires zero allocations.
- **No exceptions, no RTTI.** It is compiled with `-fno-exceptions -fno-rtti`. Errors are returned as values: `Fsw::init` returns an `InitStatus`.
- **Every input checked at the boundary.** A table with a bad period, an unknown enum value, too many wheels or an IGRF degree out of range is rejected whole. The status names the reason, and nothing is half loaded.
- **Deterministic.** No clock, no randomness, no global state in the library.
- **Strict compiler.** C++20, no compiler extensions, `-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Wdouble-promotion -Werror`.
- **The same floating point on x86 and ARM.** `-ffp-contract=off` stops the compiler fusing multiply-adds, which ARM does by default and x86-64 does not.

**Measured performance** (x86-64 laptop, g++ 13, `-O2`)

| | Per step |
|---|---|
| One C++ step: MEKF with all three updates, IGRF degree 8, wheel PD | 4.0 µs |
| One step through the pipe to the WSL process | 0.42 ms |
| One Python flight-software step | 0.59 ms |
| One whole simulation step (dynamics, sensors, logging) | about 5.4 ms |

The pipe costs almost all of the 0.42 ms, and a whole simulation step takes far longer than either. A run on the C++ therefore takes about as long as a run on the Python.

## How it connects

```
 Windows                                           WSL (Linux)
 ┌──────────────────────────────┐                  ┌───────────────────────────────┐
 │ Python simulator             │  stdin (pipe)    │ ngc_fsw process               │
 │  truth, sensors, actuators   │ ───────────────► │  Fsw::init(FswParams)         │
 │                              │  FswParams once, │  Fsw::step(frame, command)    │
 │  fsw/cpp.py  CppProcess      │  then SensorFrame│                               │
 │   .step(frame, command)      │  + GroundCommand │  estimator → control law      │
 │                              │ ◄─────────────── │                               │
 │                              │  stdout (pipe)   │                               │
 │                              │  FswInitResult,  │                               │
 │                              │  then ActuatorCmd│                               │
 │                              │  + Telemetry     │                               │
 └──────────────────────────────┘                  └───────────────────────────────┘
```

- The C++ is compiled for Linux, so it runs natively on Linux and the Raspberry Pi, and inside WSL on Windows. Python starts it as a separate program (`wsl.exe -e .../ngc_fsw`) and talks to it over standard input and output.
- **Framing:** each message is preceded by its id as a little-endian 16-bit integer. Every message has a fixed size, so the id also gives the length.
- **Per step:** 437 bytes go in (SensorFrame 2 + 355, GroundCommand 2 + 78) and 543 come out (ActuatorCommand 2 + 145, Telemetry 2 + 394).
- **The C++ reads only bytes.** It never sees the Python configuration. `spacecraft_ngc/fsw/uplink.py` turns a run's configuration into the `FswParams` table, as a ground system would. That covers filter noise from datasheets, IGRF coefficients for the epoch's date, and gains in SI units.
- **Process exit codes:** 0 at the end of input, 2 for a malformed stream, 3 for a rejected parameter table. Messages for people go to stderr only.

Processor in the loop on the Raspberry Pi will use the same framing over a serial line or UDP. Only the transport changes.

## One-time setup

**On Windows**

1. Install WSL with Ubuntu, from an administrator PowerShell: `wsl --install`. Restart when asked.
2. Inside WSL, check for a C++ compiler: `g++ --version`. It needs C++20 support (g++ 10 or newer; tested with 13.3). If it is missing: `sudo apt-get install g++ python3-venv`.
3. That is all. The first build does the rest:
   - It installs CMake and Ninja for your user only, without `sudo`, into `~/.local/share/spacecraftngc/cpp-tools` (WSL paths). This uses `fsw_cpp/tools/setup_wsl_tools.sh`, and is skipped if `cmake` and `ninja` are already on the path.
   - It downloads Eigen 3.4.0 (linear algebra) and GoogleTest 1.15.2. Both are pinned by SHA-256, so a changed download fails the build. This step needs internet access once.
   - It compiles into `~/.cache/spacecraftngc/fsw_cpp-build`, in the Linux file system. Compiling across the Windows drive mount (`/mnt/c`) is several times slower, so the build files stay out of the repository.

**On Linux or a Raspberry Pi**: install `g++` (and `cmake` and `ninja` if you have root). The same commands work without WSL.

Check the setup from the repository root, in Windows:

```bash
python -m spacecraft_ngc.fsw.cpp test
```

The first run takes a few minutes. It ends with `100% tests passed out of 31`.

## Using it

### From the GUI

1. Launch the app (`python main.py`).
2. Open the **Control** tab. Under **Flight Software → Runs**, choose **C++, separate process over pipes (WSL on Windows)**.
3. Run a simulation or a Monte Carlo campaign as usual.

Every plot is drawn from the C++ flight software's commands and telemetry. The first C++ run in a session checks that the build is current (about 26 ms when nothing changed) and rebuilds if any file under `fsw_cpp/` changed. If the C++ cannot be built or started, a dialog says why, and the controls stay usable.

### From the command line

Run these from the repository root with the virtual environment active.

```bash
python -m spacecraft_ngc.fsw.cpp build     # compile only what changed; prints the process's Linux path
python -m spacecraft_ngc.fsw.cpp test      # compile, then run the 44 GoogleTest tests
python -m spacecraft_ngc.fsw.cpp bench     # time 2,000 steps through the pipe

python -m spacecraft_ngc.fsw.back_to_back  # compare C++ with Python: 9 estimator/law pairings, about 2 minutes
python -m spacecraft_ngc.verification SIM-004   # the same comparison as a requirement check
python -m unittest tests.test_cpp_fsw       # Python-side tests of the C++ target
```

The back-to-back output has one line per pairing, plus the knowledge sources that the run exercised:

```
PASS  PD wheels, MEKF: 2400 steps: worst relative difference 2.1e-14 (attitude ...); enums and counts identical
      attitude from: MEKF: magnetometer only, MEKF: star tracker update, MEKF: sun sensor update
```

To run the build script directly inside WSL, or to choose another build folder:

```bash
wsl.exe -e sh fsw_cpp/tools/build.sh --test                  # from the repo root, on Windows
NGC_FSW_BUILD=/tmp/ngc-build sh fsw_cpp/tools/build.sh       # on Linux, another build folder
```

To run part of the C++ tests (in WSL; the suites are Quaternion, Skew, ClipNorm, Ephemeris, Triad, Quest, VectorCovariance, OnboardField, Mekf, Bdot, RateDamping, PdMagnetic, PdWheels, Fsw and AllocationCounter):

```bash
~/.cache/spacecraftngc/fsw_cpp-build/ngc_fsw_tests --gtest_filter='Mekf*'
```

### From Python

Any simulation runs on the C++ when `fsw_target='cpp'`:

```python
import numpy as np
from spacecraft_ngc.control.laws import PDWheels
from spacecraft_ngc.estimation import MekfEstimator
from spacecraft_ngc.physics.reaction_wheel import WheelAssembly, default_wheels
from spacecraft_ngc.simulation import run_simulation
from spacecraft_ngc.verification import reference_config

cfg = reference_config(control=PDWheels(), estimator=MekfEstimator(),
                       wheels=WheelAssembly(default_wheels()), omega0=np.zeros(3),
                       duration_s=600.0, fsw_target='cpp')
result = run_simulation(cfg, rng=np.random.default_rng(0))
print(f'final pointing error {result.angle_error_hist[-1]:.3f} deg, '
      f'knowledge error {result.knowledge_error_deg[-1]:.4f} deg')
# final pointing error 0.068 deg, knowledge error 0.0410 deg
```

Drive the process one step at a time with your own sensor data. In this example, B-dot sees the field turn in the body frame and commands a dipole against the rotation:

```python
import numpy as np
from spacecraft_ngc.fsw.cpp import CppProcess
from spacecraft_ngc.fsw.messages import GroundCommand, SensorFrame
from spacecraft_ngc.verification import reference_config

fsw = CppProcess(reference_config())          # reference defaults: B-dot, rate from gyro
command = GroundCommand(q_target=np.array([0.0, 0.0, 0.0, 1.0]))
for k in range(4):
    angle = 0.05 * k                           # the field turns in the body frame as the craft spins
    frame = SensorFrame(t=float(k), gnss_r=np.array([6.9e6, 0.0, 0.0]),
                        imu_valid=True, imu_fresh=True, imu_omega=np.array([0.0, 0.0, 0.05]),
                        mag_valid=True, mag_fresh=True,
                        mag_B=3e-5 * np.array([np.cos(angle), -np.sin(angle), 0.5]))
    actuators, telemetry = fsw.step(frame, command)
    print(f't={k}  dipole {np.round(actuators.dipole, 4)} A·m²  rate estimate {telemetry.omega_est}')
fsw.close()                                    # closes stdin; the process exits with code 0
# t=0  dipole [0. 0. 0.] A·m²  rate estimate [0.   0.   0.05]      (no earlier field to difference yet)
# t=1  dipole [ 0.0019  0.075  -0.    ] A·m²  rate estimate [0.   0.   0.05]
```

Compare one configuration of your own with the Python reference:

```python
from spacecraft_ngc.control.laws import GyroRateDamping
from spacecraft_ngc.fsw.back_to_back import back_to_back
from spacecraft_ngc.verification import reference_config

c = back_to_back(reference_config(control=GyroRateDamping(), duration_s=300.0))
print('PASS' if c.passed else 'FAIL', c.summary())
# PASS 300 steps: worst relative difference 4.4e-15 (attitude 4.4e-15 rad); enums and counts identical
```

A rejected parameter table raises `ValueError` with the reason:

```
ValueError: The C++ flight software rejected the parameter table: IGRF degree outside 1 to IGRF_NMAX.
```

### Directly, without Python

The process is an ordinary Linux program. Record a run's input stream to a file, then feed the file to the process in WSL. This is the way to run the C++ under a debugger, or alone on another machine.

```python
# On Windows, from the repo root: write the stream of a 60-step Python run
import struct
from spacecraft_ngc.control.laws import GyroRateDamping
from spacecraft_ngc.fsw.back_to_back import record_python
from spacecraft_ngc.fsw.uplink import fsw_params
from spacecraft_ngc.verification import reference_config

cfg = reference_config(control=GyroRateDamping(), duration_s=60.0)
_, rec = record_python(cfg)                       # a Python run, with every message it saw
framed = lambda m: struct.pack('<H', m.MSG_ID) + m.pack()
with open('verify-artifacts/stream.bin', 'wb') as f:
    f.write(framed(fsw_params(cfg)))
    for frame, command in rec.inputs:
        f.write(framed(frame) + framed(command))
```

```bash
# In WSL, from the repo root (/mnt/c/...)
~/.cache/spacecraftngc/fsw_cpp-build/ngc_fsw < verify-artifacts/stream.bin > verify-artifacts/replies.bin
echo $?                                            # 0
wc -c verify-artifacts/stream.bin verify-artifacts/replies.bin
#  26442 = 2 + 4220 + 60 × 437       32583 = 2 + 1 + 60 × 543
```

`verify-artifacts/` is ignored by git. The build keeps debug symbols (`-O2 -g`), so `gdb --args ~/.cache/spacecraftngc/fsw_cpp-build/ngc_fsw` can step through a step with `run < verify-artifacts/stream.bin`. Install gdb first with `sudo apt-get install gdb`.

## Changing the C++

1. Edit any file under `fsw_cpp/`.
2. Run `python -m spacecraft_ngc.fsw.cpp test`. It compiles only what changed; warnings are errors.
3. Run `python -m spacecraft_ngc.fsw.back_to_back`. Every pairing must still pass.

You do not need to rebuild before a GUI or Python run. The simulator keeps a fingerprint of `fsw_cpp/` (each file's path, size and modification time) from the last build, and rebuilds when it differs.

**What the back-to-back test can and cannot tell you.** It compares the C++ with the Python, step by step, on identical inputs, so any difference in arithmetic shows up. A gain wrong by one part in a million fails it at 1.6e-7. It cannot tell you whether the algorithm is right: if you change an algorithm, change both languages and check the Python against physics first (the Python tests and requirement checks).

**Adding an estimator or control law to both languages**

1. Write it in Python and register it (`estimation.py` or `control/laws.py`).
2. Add its kind and any new parameters to `spacecraft_ngc/fsw/messages.toml`. Then run `python -m spacecraft_ngc.fsw.generate`, which rewrites `messages.py`, `fsw_cpp/include/ngc/messages.hpp` and `ICD.md`.
3. Map it in `spacecraft_ngc/fsw/uplink.py`. Until you do, choosing it with the C++ target raises `ValueError: The C++ flight software has no X ... yet.`
4. Write the C++ in `fsw_cpp/src/`, add a `case` to the `switch` in `fsw.cpp` or `control_laws.cpp`, and add unit tests in `fsw_cpp/tests/`.
5. Add a pairing to `cases()` in `spacecraft_ngc/fsw/back_to_back.py`, and check that the printed knowledge sources show the new code paths ran.
6. Add the new kind to the loop in `Fsw.AllocatesNothingAfterInit`, and to `Modes.AllocateNothingAfterInit` if the mode manager can select it (`fsw_cpp/tests/test_fsw.cpp`).

The C++ uses a `switch` on the kind instead of virtual classes. The `Fsw` object then has a fixed size (10,944 bytes, measured) known at compile time, and needs no heap.

## Reading the code

Start with the files at the top of this table. Each builds on the ones above it.

| File | What it teaches |
|---|---|
| `include/ngc/math.hpp` | Quaternion algebra on Eigen fixed-size types; why fixed sizes never touch the heap |
| `include/ngc/messages.hpp` | Generated message structs and byte packing, little-endian on any host (`fsw.hpp` explains why a wire byte must be range-checked before it becomes an `enum class`) |
| `src/ephemeris.cpp` | Sun direction and sidereal time; `fmod` and negative numbers |
| `src/geomagnetic.cpp` | IGRF spherical harmonics, the Legendre recursion; unsigned wrap-around in loop indices |
| `src/attitude_determination.cpp` | TRIAD and QUEST (Wahba's problem through an eigenvalue problem) |
| `src/mekf.cpp` | The MEKF: propagation, Joseph-form update, the aliasing error in `P = 0.5 * (P + P.transpose())`, why `auto` with an Eigen expression is a trap |
| `src/estimators.cpp` | How sensors become attitude knowledge, and the order of fallbacks |
| `src/control_laws.cpp` | B-dot, rate damping, PD pointing, the calibration maneuver, sun-safe |
| `src/modes.cpp`, `include/ngc/modes.hpp` | The mode manager: constexpr allowed-mode tables checked by `static_assert`, the step order (commands, FDIR, transitions, guidance, control), why mode state is plain enums and not a class hierarchy |
| `src/guidance.cpp` | Two-vector attitudes, the slew limiter, orbit prediction for keep-out checks |
| `src/commands.cpp` | A fixed-capacity queue sorted by execution time; checks on receipt and on execution |
| `src/fdir.cpp` | Monitors with persistence counters; isolation masks a unit before the estimator sees it |
| `src/allocation.cpp` | Wheel torques by pseudo-inverse of the healthy wheels' axes, rod dipoles by projection |
| `src/fsw.cpp`, `include/ngc/fsw.hpp` | Validation at the boundary, errors as values, deleted copy operations, no heap after init |
| `app/fsw_process.cpp` | Framing, static storage, stdout buffering (why every reply is flushed) |
| `tests/test_fsw.cpp` | How to prove "no allocation" with a counting `operator new`, and a test that proves the counter works |
| `CMakeLists.txt` | Targets, pinned dependencies, flight compiler flags |

## Troubleshooting

| What you see | Cause and fix |
|---|---|
| `The C++ flight software runs under Linux; on Windows it needs WSL` | WSL is not installed. Run `wsl --install` in an administrator PowerShell. |
| `build.sh: 12: set: Illegal option -` | The shell scripts have Windows (CRLF) line endings, so `sh` reads `-eu\r`. `.gitattributes` keeps `*.sh` as LF in new checkouts; to fix an older checkout, delete `fsw_cpp/tools/*.sh` and run `git checkout -- fsw_cpp/tools`. |
| `g++: not found`, or C++20 errors | Install or update the compiler in WSL: `sudo apt-get install g++`. |
| `No module named venv` or `ensurepip is not available` | `setup_wsl_tools.sh` needs it: `sudo apt-get install python3-venv`. |
| The first build fails while downloading | It needs internet access once, for Eigen and GoogleTest. Later builds work offline. |
| `The C++ flight software did not start; the next run rebuilds it` | The saved build is missing or broken. The next run rebuilds; or run `python -m spacecraft_ngc.fsw.cpp build`. |
| `rejected the parameter table: ...` | The table failed a check in `Fsw::init`. The message names which one. |
| `has no X estimator/control law yet` | That choice is not mapped in `uplink.py`. Use the Python target, or port it (see above). |
| A clean rebuild is needed | `wsl.exe -e sh -c 'rm -rf ~/.cache/spacecraftngc/fsw_cpp-build'`, then build again. |
| Tests that need the C++ are skipped | `tests/test_cpp_fsw.py` skips when the C++ cannot be built. Run `python -m spacecraft_ngc.fsw.cpp build` to see why. |

## Not done yet

- **Uploading ground calibrations.** `FswParams` has room for them. Applying them needs constant sensor errors that persist from run to run (Phase 5).
- **A delta-angle IMU interface** (rotation accumulated between samples, instead of a rate).
- **On the flight computer**: the Raspberry Pi, a CRC on each message, and resynchronization after a lost byte (Phase 7).
- **Static analysis** (clang-tidy) to enforce the rules that are now written in comments.
