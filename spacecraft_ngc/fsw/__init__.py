"""
Flight software (FSW) behind a message interface.

The simulation is the spacecraft: truth, environment, sensor hardware,
actuator hardware.  The flight software is the code that would run on the
flight computer.  They meet only at four fixed-size messages, defined once in
messages.toml (see ICD.md for the field tables):

    simulation ──SensorFrame, GroundCommand──► FSW.step ──ActuatorCommand, Telemetry──► simulation

Rules the flight software follows, so the same design can be ported to C++
and run on a Raspberry Pi:
  • state lives inside the FSW object and changes only in step();
  • no wall clock: time comes from SensorFrame.t;
  • the same inputs always produce the same outputs.

A *target* is where the FSW runs and how messages reach it.  Every target
gives the same `step(frame, command) -> (ActuatorCommand, Telemetry)`, so
scenarios, plots and Monte Carlo never know which one ran:
  • python       — the Python FSW, messages passed as objects;
  • python_wire  — the Python FSW, every message packed to bytes and unpacked,
                   exactly as it would cross a serial or UDP link.  Results must
                   be identical to `python`; that proves the wire format.
Targets live in runtime.py.  Later targets: the C++ FSW through pybind11 (software in the loop) and the C++
FSW on a Raspberry Pi over UDP or serial (processor in the loop).
"""
