"""Quiz questions for the mission, environment and flight-software topics (merged into QUIZZES)."""

MISSION_QUIZZES: dict[str, list[dict]] = {
    "mission_requirements": [
        {
            "text": ("Images must be geolocated to 300 m from a 600 km orbit.  Ignoring every other error "
                     "source, how well must the attitude be known?"),
            "options": ["A) 0.5°", "B) 0.029°", "C) 0.0029°", "D) 0.29°"],
            "answer": 1,
            "explanation": ("300 m / 600,000 m = 5e-4 rad = 0.029°.  In practice the ADCS is allocated less "
                            "than this, to leave room for timing, orbit and alignment errors."),
            "difficulty": "beginner",
        },
        {
            "text": "Which requirement is verifiable as written?",
            "options": [
                "A) The ADCS shall point accurately.",
                "B) The ADCS shall detumble as fast as possible.",
                "C) The ADCS shall reduce body rate from 5 °/s per axis to below 0.5 °/s within 3 orbits.",
                "D) The ADCS shall use good sensors.",
            ],
            "answer": 2,
            "explanation": ("Only C states a start condition, an end condition and a time limit that a test "
                            "or analysis can check.  'Accurately' and 'as fast as possible' have no pass/fail line."),
            "difficulty": "beginner",
        },
        {
            "text": ("The verification matrix shows ADCS-002 (0.1° pointing) failing at 0.12° with perfect "
                     "knowledge.  What is the right response?"),
            "options": [
                "A) Relax the requirement to 0.15° so it passes",
                "B) Record the finding and its cause (PD steady-state error against disturbances) and plan a "
                "control-design fix",
                "C) Disable the disturbance torques in the check",
                "D) Report only the passing requirements",
            ],
            "answer": 1,
            "explanation": ("A requirement comes from the mission need, so it changes only if that need "
                            "changes.  The failure is diagnosed, since 2τ/Kp ≈ 0.10°, and fixed by design "
                            "through integral action or feedforward.  Hiding it would defeat verification."),
            "difficulty": "intermediate",
        },
    ],
    "disturbance_torques": [
        {
            "text": ("A 6U CubeSat's centre of mass sits exactly at its geometric centre.  Which disturbance "
                     "torques remain?"),
            "options": [
                "A) None",
                "B) Gravity gradient and residual dipole only",
                "C) Aerodynamic and solar radiation only",
                "D) All four",
            ],
            "answer": 1,
            "explanation": ("For a symmetric box the drag and solar forces act through the geometric centre, "
                            "so with no CG offset they produce no torque.  Gravity gradient depends on the "
                            "inertia and the residual dipole on the bus's own magnetism, neither of which "
                            "the CG offset changes."),
            "difficulty": "intermediate",
        },
        {
            "text": ("The residual-dipole torque is 20× the gravity-gradient torque, yet it stores less "
                     "momentum in the wheels over an orbit.  Why?"),
            "options": [
                "A) The wheels ignore magnetic torques",
                "B) The field it pushes against rotates around the orbit, so its torque mostly averages out",
                "C) Gravity gradient is measured in different units",
                "D) The residual dipole switches off in eclipse",
            ],
            "answer": 1,
            "explanation": ("Stored momentum is ∫τ dt in inertial space.  A torque that reverses direction "
                            "around the orbit cancels itself, while a torque with a constant inertial "
                            "component accumulates.  Wheels are sized on the accumulated (secular) part."),
            "difficulty": "advanced",
        },
        {
            "text": ("A wheel PD loop has Kp = 4e-3 N·m and a steady disturbance of 2e-6 N·m.  What steady "
                     "pointing error remains?"),
            "options": ["A) 0.057°", "B) 0.0005°", "C) 0.57°", "D) Zero: the derivative term removes it"],
            "answer": 0,
            "explanation": ("θ ≈ 2τ/Kp = 2 × 2e-6 / 4e-3 = 1e-3 rad = 0.057°.  The derivative term acts only "
                            "on rate, so it cannot remove a constant error.  Integral action can."),
            "difficulty": "intermediate",
        },
    ],
    "geomagnetic_field": [
        {
            "text": "Why does the flight software use a lower-degree field model than the simulation's truth?",
            "options": [
                "A) Higher degrees are wrong",
                "B) Flight computers trade accuracy for memory and time, and the difference is a real error source",
                "C) The simulation needs it to run faster",
                "D) There is no reason: they should be identical",
            ],
            "answer": 1,
            "explanation": ("A truncated onboard model, degree 8 here, differs from the truth by tens of nT.  "
                            "Using different models for truth and for the flight software exposes that "
                            "error in the attitude solution instead of hiding it."),
            "difficulty": "intermediate",
        },
        {
            "text": ("A magnetic dipole model is frozen in inertial space.  What does it get wrong over a "
                     "12-hour simulation?"),
            "options": [
                "A) Nothing: Earth's field is fixed in space",
                "B) The field strength drops by half",
                "C) The magnetic poles stay put while the real ones turn with the Earth, so the field "
                "direction drifts by up to the dipole tilt",
                "D) It reverses the field direction",
            ],
            "answer": 2,
            "explanation": ("The main field is tied to the rotating Earth.  Over half a sidereal day the "
                            "magnetic pole swings to the other side of the spin axis, which matters for "
                            "momentum dumping and magnetic attitude determination."),
            "difficulty": "intermediate",
        },
    ],
    "flight_software_interface": [
        {
            "text": "Running the flight software 'through the wire format' gives bit-identical results.  What does that prove?",
            "options": [
                "A) The C++ port is correct",
                "B) Packing and unpacking every message loses nothing, so the same bytes can cross a serial or UDP link",
                "C) The simulation is physically accurate",
                "D) The Raspberry Pi is fast enough",
            ],
            "answer": 1,
            "explanation": ("It proves the message encoding is lossless and complete, which a PIL link relies "
                            "on.  The C++ port is checked by a separate back-to-back test, and timing on the "
                            "Pi by PIL."),
            "difficulty": "intermediate",
        },
        {
            "text": "Which problem would processor-in-the-loop (PIL) catch that software-in-the-loop (SIL) would not?",
            "options": [
                "A) A sign error in the control law",
                "B) A control step that takes longer than its 100 ms budget on the flight processor",
                "C) A wrong requirement",
                "D) An incorrect IGRF coefficient",
            ],
            "answer": 1,
            "explanation": ("SIL runs the flight code on a desktop, where timing says nothing about the target.  "
                            "PIL runs it on the real class of processor, so execution time, compiler and "
                            "platform issues show up."),
            "difficulty": "intermediate",
        },
    ],
}
