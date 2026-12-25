"""
Education topics for the reference mission and its requirements, the space
environment (IGRF, disturbance torques) and the flight-software interface.
Same shape as content.TOPICS (merged into it there).

Numbers here were measured on the models (physics/disturbances.py,
physics/geomagnetic.py, fsw/messages.toml, verification.py), so what a student
reads is what the simulation does.  The requirement table is generated from
mission.py, so it cannot drift from the code.
"""

from ..fsw import messages as _msg
from ..mission import REFERENCE_MISSION, REQUIREMENTS


def _requirement_table() -> str:
    lines = []
    for r in REQUIREMENTS:
        parent = f'  (from {r.parent})' if r.parent else ''
        lines.append(f'{r.id}{parent}  [{r.method}, phase {r.phase}]\n    {r.text}\n    Why: {r.rationale}')
    return '\n\n'.join(lines)


def _conops() -> str:
    return '\n'.join(f'  {i}. {p.name}: {p.adcs_mode}.\n     Starts: {p.entry}.  Ends: {p.exit}.'
                     for i, p in enumerate(REFERENCE_MISSION.conops, start=1))


_M = REFERENCE_MISSION

MISSION_TOPICS = {
    "mission_requirements": {
        "title": "Requirements: From a Mission Need to an ADCS Number",
        "icon": "📋",
        "sections": [
            {
                "heading": f"The reference mission: {_M.name}",
                "body": (
                    f"{_M.summary}\n\n"
                    f"Orbit: {_M.orbit.sma_km - 6378.137:.0f} km altitude, {_M.orbit.inc_deg:.2f}° inclination "
                    f"(sun-synchronous), RAAN {_M.orbit.raan_deg:.1f}° at the 2027-01-01 epoch.  The "
                    "inclination is not chosen freely: Earth's equatorial bulge (J2) makes the orbit "
                    "plane precess, and at 97.4° it precesses exactly once a year, so the orbit keeps "
                    "the same angle to the Sun all year.\n\n"
                    f"Concept of operations (ConOps):\n{_conops()}\n\n"
                    "Every analysis in this simulator can be judged against this mission.  'Is 0.15° "
                    "of pointing error good?' has no answer; 'does it meet ADCS-002?' does."
                ),
                "key_points": [
                    "A reference mission turns 'is this good?' into 'does this meet the requirement?'.",
                    "The ConOps names the ADCS modes; each mode brings its own requirements.",
                    "Sun-synchronous inclination follows from altitude through J2 precession.",
                ],
            },
            {
                "heading": "How requirements flow down",
                "body": (
                    "A mission requirement says what the user needs, in the user's terms: "
                    "'geolocate images to 150 m'.  The ADCS cannot be tested against that directly, "
                    "so the need is turned into the attitude system's share of it:\n\n"
                    "  150 m on the ground, seen from 500 km, is an angle of 150 / 500,000 = 3.0e-4 rad "
                    "= 0.017°.\n\n"
                    "Attitude knowledge is not the only error in geolocation: timing, orbit knowledge and "
                    "the camera's alignment to the star tracker also contribute.  So the ADCS is "
                    "allocated a little less, 0.015° (ADCS-003), and the remainder is held for the "
                    "others.  This split is an allocation, and writing it down is what lets each team "
                    "work independently.\n\n"
                    "Each derived requirement records its parent.  When the mission need changes, the "
                    "parent links show which ADCS numbers must change with it."
                ),
                "key_points": [
                    "Mission need (user terms) → allocation → subsystem requirement (engineering terms).",
                    "Small-angle rule: angle ≈ ground distance / altitude.",
                    "Keep margin for the error sources you have not allocated yet.",
                ],
            },
            {
                "heading": "What makes a requirement verifiable",
                "body": (
                    "A requirement is only useful if someone can prove it is met.  Compare:\n\n"
                    "  Weak: 'The ADCS shall detumble the spacecraft quickly.'\n"
                    "  Verifiable: 'The ADCS shall reduce body rate from up to 5 °/s per axis to below "
                    "0.5 °/s within 3 orbits, using only the magnetometer and magnetorquers.' (ADCS-001)\n\n"
                    "The second names the starting condition, the end condition, the time allowed and the "
                    "hardware allowed.  Each requirement also carries a rationale (why 3 orbits?  so the "
                    "battery stays positive while the panels are not Sun-pointed) and a verification "
                    "method:\n\n"
                    "  • Analysis: simulation or calculation (most ADCS performance requirements).\n"
                    "  • Test: run the real thing and measure it (the flight software interface).\n"
                    "  • Inspection: examine the design, drawings or code.\n"
                    "  • Demonstration: operate it and observe that it works."
                ),
                "key_points": [
                    "Verifiable = start condition + end condition + number + constraints.",
                    "The rationale lets a later engineer judge whether the number can change.",
                    "Pick the verification method when you write the requirement, not afterwards.",
                ],
            },
            {
                "heading": "The verification matrix, and what it found",
                "body": (
                    "Run the checks with:  python -m spacecraft_ngc.verification\n\n"
                    "Each check simulates the reference mission and compares the result with the "
                    "requirement.  A failure is a finding, which is the point of verifying.  "
                    "Two fail today:\n\n"
                    "  • ADCS-002 (pointing 0.1°): the wheel PD controller holds the attitude to about "
                    "0.12° (3σ) even with perfect knowledge.  A proportional-derivative law balances a "
                    "constant disturbance torque τ with a constant error: Kp·θ/2 = τ, so θ ≈ 2τ/Kp.  "
                    "The fix is control design: integral action or disturbance feedforward.\n"
                    "  • ADCS-003 (knowledge 0.015°): in an inertial hold the star tracker sees the Earth "
                    "limb for half the orbit.  With the first estimator (raw gyro, no bias estimate) the "
                    "error reached 178°.  The Phase 2 MEKF estimates the gyro bias and blends the sun "
                    "sensor and magnetometer: 0.013° while the tracker sees stars, which meets the "
                    "budget, but about 0.17° through the outages.  The remaining fix is guidance: "
                    "nadir pointing keeps the tracker toward space.\n\n"
                    "A verification matrix that shows failures, with the reason and the planned fix, is "
                    "worth more in a design review than one that shows only passes."
                ),
                "key_points": [
                    "Run the matrix after every design change: it is the regression test for the mission.",
                    "A failed check with a diagnosed cause is progress, not a setback.",
                    "Single nominal runs first; Monte Carlo dispersions before signing off.",
                ],
            },
            {
                "heading": "The requirements",
                "body": _requirement_table(),
                "key_points": [
                    "MIS-* are user needs; ADCS-* are the attitude system's share; SIM-* say why the "
                    "simulation can be trusted.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Allocating the pointing requirement\n"
            "───────────────────────────────────────────────────\n"
            "MIS-003: the target must pass within 2 km of the strip's centre line, so a 15 km\n"
            "  parcel fits in the 19.4 km swath: (19.4 − 15) / 2 = 2.2 km, rounded down to 2 km.\n"
            "  As an angle from 500 km: 2 / 500 = 4.0e-3 rad = 0.23°.\n"
            "Allocation (3σ):\n"
            "  ADCS pointing (ADCS-002)          0.10°\n"
            "  Payload-to-bus alignment          0.05°\n"
            "  Thermal distortion, orbit, timing 0.05°\n"
            "  Root-sum-square: √(0.10² + 0.05² + 0.05²) = 0.12°, inside 0.23° with ~2× margin.\n"
            "The Pointing Budget analysis replaces these placeholders with what the flown strip measured\n"
            "(see the 'Pointing Budgets' topic)."
        ),
    },

    "disturbance_torques": {
        "title": "Disturbance Torques: What the Environment Does to the Bus",
        "icon": "🌬",
        "sections": [
            {
                "heading": "Four torques, their causes and sizes",
                "body": (
                    "Measured on the reference 6U holding an inertial attitude at 500 km (RMS over one "
                    "orbit):\n\n"
                    "  • Residual magnetic dipole, ~2e-6 N·m.  τ = m_res × B.  Cause: the bus's own "
                    "magnetism (current loops in harnesses and solar arrays, magnetized parts).  The "
                    "default bus has |m_res| ≈ 0.054 A·m², inside the 23–137 mA·m² measured on real "
                    "CubeSats.  The largest torque here.\n"
                    "  • Gravity gradient, ~1e-7 N·m.  τ = (3μ/r³) r̂ × I r̂.  Cause: the end of the bus "
                    "nearer Earth is pulled slightly harder.  It pulls the long (minimum-inertia) axis "
                    "toward vertical and scales with the inertia difference.\n"
                    "  • Aerodynamic, ~7e-8 N·m at 500 km and ~4e-7 N·m at 400 km.  τ = (c_p − c_m) × F_drag.  "
                    "Cause: drag acts at the centre of pressure, offset from the centre of mass.  The "
                    "density changes ~10× per 100 km and ~10× over the solar cycle.\n"
                    "  • Solar radiation pressure, ~1e-8 N·m.  Sunlight carries momentum, 4.56 µN/m² at "
                    "1 AU.  Zero in eclipse.  Negligible in LEO, but the largest torque in GEO."
                ),
                "key_points": [
                    "For a small LEO CubeSat the bus's own magnetism is often the biggest torque.",
                    "Drag dominates low orbits, solar pressure high ones, gravity gradient in between.",
                    "A centred symmetric box feels no drag or solar torque: the CG offset creates it.",
                ],
            },
            {
                "heading": "Cyclic vs secular: what the wheels must store",
                "body": (
                    "A torque that reverses over an orbit only makes the wheels oscillate.  A torque with "
                    "a constant part in inertial space accumulates momentum until the wheels saturate.  "
                    "In the 'which disturbance dominates?' scenario the residual dipole is the largest "
                    "torque, but the field it pushes against rotates around the orbit, so most of its "
                    "push cancels.  The momentum stored in one orbit (ADCS-006) is about 7% of an "
                    "RWP050's 0.05 N·m·s.\n\n"
                    "Open the Disturbances plots: the top panel shows each torque's size, and the bottom "
                    "shows |∫τ dt| in inertial axes, the momentum each one has handed to the wheels.  "
                    "A curve that oscillates is cyclic.  A curve that climbs is secular, and that part "
                    "sets how often momentum must be dumped.  Without dumping, the secular part of this "
                    "6U fills a wheel in roughly a day."
                ),
                "key_points": [
                    "Size the wheels on the stored momentum, not on the peak torque.",
                    "Momentum dumping (magnetorquers here) must remove the secular part.",
                    "Peak torque sizes the wheel's torque rating; stored momentum sizes its capacity.",
                ],
            },
            {
                "heading": "How a disturbance becomes a pointing error",
                "body": (
                    "A PD controller produces torque only when there is an error.  Against a steady "
                    "disturbance τ it settles where its proportional torque cancels τ:\n\n"
                    "    Kp · θ/2 = τ   →   θ ≈ 2τ/Kp\n\n"
                    "With Kp = 2e-3 N·m and τ ≈ 1.7e-6 N·m the error is 1.7e-3 rad = 0.10°, which is "
                    "the whole ADCS-002 budget.  The verification check measures 0.12° (3σ).  Raising Kp "
                    "shrinks the error but costs stability margin and slews harder.  Integral action "
                    "removes a constant error entirely.  Disturbance feedforward cancels what can be "
                    "predicted, such as the residual dipole torque once m_res is calibrated."
                ),
                "key_points": [
                    "Steady error of a PD loop = 2τ/Kp.",
                    "Integral action removes constant disturbances; feedforward removes known ones.",
                    "Characterize m_res on the ground to cut both the torque and the error.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Residual dipole torque and its pointing error\n"
            "────────────────────────────────────────────────────────────\n"
            "Bus residual dipole |m| = 0.054 A·m², field at 500 km B ≈ 30 µT.\n"
            "  τ ≤ |m||B| = 0.054 × 30e-6 = 1.6e-6 N·m  (the measured RMS is 1.7e-6 N·m)\n"
            "Wheel PD with Kp = 2e-3 N·m:\n"
            "  θ ≈ 2τ/Kp = 2 × 1.6e-6 / 2e-3 = 1.6e-3 rad = 0.09°\n"
            "Halve m_res with better harness routing: the error halves too.\n"
            "Try it: on the Spacecraft tab set Residual dipole to 0, 0, 0 and rerun the hold."
        ),
    },

    "geomagnetic_field": {
        "title": "Earth's Magnetic Field: IGRF and Why the Model Matters",
        "icon": "🧲",
        "sections": [
            {
                "heading": "What IGRF is",
                "body": (
                    "The International Geomagnetic Reference Field describes Earth's main field as a "
                    "sum of spherical harmonics, a set of coefficients g_n^m, h_n^m fitted to "
                    "observatory and satellite data and published every 5 years by IAGA.  The "
                    "simulator uses IGRF-14 to degree 13:\n\n"
                    "  • Degree 1 is a tilted dipole, about 99% of the field at LEO.  In 2027 its axis is "
                    "9.1° from the spin axis (the legacy model's 11.5° is decades out of date).\n"
                    "  • Degrees 2–8 add large-scale structure, such as the South Atlantic Anomaly, "
                    "where the field is weakest.\n"
                    "  • Degrees 9–13 add smaller features: tens of nT at 500 km.\n\n"
                    "Strength at 500 km: about 23,600 nT over the magnetic equator and 47,200 nT over the "
                    "poles.  The higher-degree terms fall off faster with altitude (as (a/r)^(n+2)), so "
                    "orbit altitude itself filters out the small-scale field."
                ),
                "key_points": [
                    "Dipole ≈ 99%; the rest is structure the dipole misses.",
                    "Field strength falls as 1/r³: higher orbits make magnetorquers weaker.",
                    "IGRF is updated every 5 years; the field drifts (secular variation).",
                ],
            },
            {
                "heading": "The field turns with the Earth",
                "body": (
                    "The field is fixed to the rotating Earth, so in inertial space it turns once per "
                    "sidereal day (23 h 56 min).  The simulator rotates positions into the Earth-fixed "
                    "frame using Greenwich mean sidereal time.  The legacy model froze a dipole in "
                    "inertial space.  That is fine for one orbit of B-dot, but over a day it puts the "
                    "magnetic poles in the wrong place, which matters for momentum dumping and for any "
                    "attitude computed from the field."
                ),
                "key_points": [
                    "ECI → ECEF is a rotation by GMST (precession and nutation ignored: < 0.5°).",
                    "A field model frozen in ECI is wrong by up to the full dipole tilt over a day.",
                ],
            },
            {
                "heading": "Truth model vs onboard model",
                "body": (
                    "The simulation's truth uses the full degree-13 model.  The flight software carries "
                    "its own model, degree 8 by default (Control tab → Onboard field model), because "
                    "flight computers trade accuracy for memory and time.  The difference, tens of nT "
                    "out of ~30,000, is a real error source.  When the sun sensor and magnetometer "
                    "compute attitude (TRIAD/QUEST), the onboard model supplies the reference "
                    "direction, and its error becomes attitude error.\n\n"
                    "Fidelity presets: Quick uses only the dipole term (degree 1) to keep ConOps runs "
                    "fast; Standard and High use the full model.  IGRF costs ~0.2 ms per evaluation and "
                    "the integrator needs the field ~20 times per step, so the dynamics use a linear fit "
                    "across each control step (error ~1e-6 of the field)."
                ),
                "key_points": [
                    "Truth and flight software should never share a model: their difference is an error source.",
                    "Onboard model error turns into vector-attitude error.",
                    "Expensive environment models are evaluated per step and interpolated, not per derivative.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: How much does the field weaken with altitude?\n"
            "────────────────────────────────────────────────────────────\n"
            "Dipole strength at the surface (2027): B0 = √(g10² + g11² + h11²) ≈ 29,700 nT.\n"
            "At 500 km: (6371 / 6878)³ = 0.795, so 23,600 nT at the magnetic equator, twice that at the poles.\n"
            "At 800 km: (6371 / 7178)³ = 0.699, so 20,800 nT: 12% weaker than at 500 km.\n"
            "The same 0.2 A·m² rod gives 12% less torque, so detumbling takes ~12% longer."
        ),
    },

    "flight_software_interface": {
        "title": "The Flight Software Interface: ICD, SIL and PIL",
        "icon": "🔌",
        "sections": [
            {
                "heading": "Two worlds, one interface",
                "body": (
                    "The simulation is the spacecraft: truth, environment, sensor hardware, actuator "
                    "hardware.  The flight software (FSW) is the code that would run on the flight "
                    "computer.  They meet only at fixed-size messages, written down in an "
                    "interface control document (spacecraft_ngc/fsw/ICD.md).  Once, at start:\n\n"
                    f"  FswParams ({_msg.FswParams.WIRE_SIZE:,} bytes): the flight parameter table: estimator, filter tuning, "
                    "onboard IGRF coefficients, control law and gains, the hardware layout, and the mode "
                    "manager's thresholds.  The FSW answers with "
                    f"FswInitResult ({_msg.FswInitResult.WIRE_SIZE} byte): accepted, or the first problem found.\n\n"
                    "Then every step:\n\n"
                    f"  SensorFrame ({_msg.SensorFrame.WIRE_SIZE} bytes): the latest reading of each sensor, wheel tachometers, "
                    "navigation, battery charge.\n"
                    f"  GroundCommand ({_msg.GroundCommand.WIRE_SIZE} bytes): receiver lock, at most one uplinked command, and a "
                    "target attitude for single-law runs.\n"
                    f"  ActuatorCommand ({_msg.ActuatorCommand.WIRE_SIZE} bytes): the command for each rod and wheel, the payload "
                    "switch.\n"
                    f"  Telemetry ({_msg.Telemetry.WIRE_SIZE} bytes): what the FSW believes, where each belief came from, its "
                    "covariance, the modes, the guidance reference, unit health, command "
                    "acknowledgements and events.\n\n"
                    "The messages are defined once, in messages.toml.  A generator writes the Python "
                    "classes, the C++ header and the ICD from that file, so the three cannot disagree."
                ),
                "key_points": [
                    "The FSW never sees truth, only the SensorFrame.",
                    "One schema → Python, C++ and documentation; change it in one place.",
                    "The ICD is the contract between teams (and between simulation and flight code).",
                ],
            },
            {
                "heading": "Why fixed sizes, no clock, no surprises",
                "body": (
                    "Flight software rules exist so the code behaves the same on a desktop, in a test "
                    "rig and in orbit:\n\n"
                    "  • Fixed-size messages: no allocation, a known worst case, the same bytes over a "
                    "function call or a serial cable.  Wheels go in a 6-slot array (MAX_WHEELS) with a "
                    "count, rather than a list that can grow.\n"
                    "  • Time comes from the frame, never from the computer's clock, so a run can be "
                    "replayed exactly.\n"
                    "  • All state lives inside the FSW and changes only in step(), so the same inputs "
                    "give the same outputs.\n\n"
                    "The frame also carries simulation-only truth fields (sim_truth_*).  These let "
                    "'perfect knowledge' and the per-sensor feedback switches run behind the same "
                    "interface.  A flight build never reads them, and their names say so."
                ),
                "key_points": [
                    "Deterministic FSW: identical inputs → identical outputs, every time.",
                    "No heap after start-up, no wall clock, no hidden globals.",
                    "Simulation-only fields must be impossible to mistake for flight data.",
                ],
            },
            {
                "heading": "Software-, processor- and hardware-in-the-loop",
                "body": (
                    "The same FSW can run in several places (Control tab → Flight Software):\n\n"
                    "  • Python, in process: fastest; for developing algorithms.\n"
                    "  • Python, through the wire format: every message is packed to bytes and unpacked, "
                    "exactly as it would cross a cable.  Results are bit-identical to in-process, which "
                    "proves the wire format (ADCS-009).\n"
                    "  • Software in the loop (SIL): the C++ FSW as its own Linux process (inside WSL on "
                    "Windows), messages over pipes.  It catches porting bugs: a back-to-back test replays "
                    "the same inputs into both and compares every output (SIM-004).\n"
                    "  • Processor in the loop (PIL), later: the C++ FSW on a Raspberry Pi, messages over "
                    "UDP or serial.  It catches timing, compiler and endianness problems.\n"
                    "  • Hardware in the loop (HIL): real sensors or the real flight computer driven by "
                    "the simulation.  It catches electrical and driver problems.\n\n"
                    "Each step closer to flight is slower and costlier, and finds a class of bug the "
                    "previous step cannot."
                ),
                "key_points": [
                    "SIL finds logic and porting bugs; PIL finds timing and platform bugs; HIL finds hardware bugs.",
                    "A back-to-back test (Python vs C++ on the same inputs) is the gate for every port.",
                    "Keep the interface identical across all targets so results stay comparable.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Will the messages fit on a serial link?\n"
            "───────────────────────────────────────────────────────\n"
            "Per step: 355 + 78 + 145 + 442 = 1,020 bytes, plus a 2-byte id per message = 1,028 bytes.\n"
            "At 10 Hz: 10,280 bytes/s.\n"
            "A 115,200 baud UART with 8N1 framing moves 115,200 / 10 = 11,520 bytes/s.\n"
            "Utilization: 10,280 / 11,520 = 89%: too close; a checksum and resends would not fit.\n"
            "At 921,600 baud it would be 11%.  Telemetry grew from 83 to 285 bytes when the MEKF "
            "added its covariance, to 394 with modes and FDIR, then to 442 when Phase 5 reported "
            "the integral and feedforward torques: budget the link before choosing the PIL "
            "transport."
        ),
    },
}
