"""Quiz questions for the sensor, estimation, wheel and fidelity topics (merged into QUIZZES)."""

SENSOR_QUIZZES: dict[str, list[dict]] = {
    "gyroscopes_imu": [
        {
            "text": ("A gyro has 0.13 °/√hr ARW and an uncalibrated 0.1 °/s bias.  The star "
                     "tracker drops out for 10 minutes.  Which error dominates the attitude "
                     "propagated from the gyro?"),
            "options": [
                "A) ARW: about 0.05°",
                "B) Bias: about 60°",
                "C) They are about equal",
                "D) Neither: integration removes noise",
            ],
            "answer": 1,
            "explanation": ("Bias error grows linearly: 0.1 °/s × 600 s = 60°.  ARW grows as √t: "
                            "0.13 × √(1/6 hr) ≈ 0.05°.  This is why bias estimation (MEKF) matters."),
            "difficulty": "intermediate",
        },
        {
            "text": ("Gyro rate damping drives the gyro reading to zero.  The gyro has a 0.1 °/s "
                     "bias.  What is the spacecraft's true final rate?"),
            "options": [
                "A) Zero: the controller removed all rotation",
                "B) About 0.1 °/s: equal and opposite to the bias",
                "C) It keeps growing without bound",
                "D) 0.13 °/√hr",
            ],
            "answer": 1,
            "explanation": ("The controller zeroes what it measures: ω_true + bias = 0, so "
                            "ω_true = −bias.  A controller cannot remove an error it cannot see."),
            "difficulty": "basic",
        },
    ],
    "accelerometers": [
        {
            "text": "Why does an accelerometer on an orbiting spacecraft not read 8.7 m/s² of gravity?",
            "options": [
                "A) Gravity is zero in orbit",
                "B) The spacecraft and the proof mass free-fall together, so gravity is not sensed",
                "C) The sensor is calibrated to subtract it",
                "D) Drag cancels gravity",
            ],
            "answer": 1,
            "explanation": ("Gravity at 400 km is still ~8.7 m/s², but it accelerates the case and "
                            "the proof mass identically.  Accelerometers measure only "
                            "non-gravitational forces and rotation of their mount point."),
            "difficulty": "basic",
        },
        {
            "text": ("A MEMS accelerometer with 26.5 µg bias stability is 13 cm from the center of "
                     "mass.  Which can it actually detect?"),
            "options": [
                "A) Drag at 400 km (~0.2 µg)",
                "B) A reaction wheel spinning the bus up (~1 mg at the mount)",
                "C) Both equally well",
                "D) Neither",
            ],
            "answer": 1,
            "explanation": ("Wheel spin-up gives ω̇ × p ≈ 0.09 rad/s² × 0.13 m ≈ 1 mg, far above "
                            "the bias.  Drag is ~100× below the bias and invisible."),
            "difficulty": "intermediate",
        },
    ],
    "magnetometers": [
        {
            "text": ("A 0.2 A·m² torque rod is 10 cm from the magnetometer, on the rod's axis.  "
                     "How large is its field at the sensor compared with Earth's ~30 µT?"),
            "options": [
                "A) Negligible: about 4 nT",
                "B) About 40 µT, as large as Earth's field",
                "C) About 400 µT",
                "D) Zero, because rods are shielded",
            ],
            "answer": 1,
            "explanation": ("On-axis dipole field: μ0/4π · 2m/r³ = 1e-7 × 0.4 / 0.001 = 40 µT.  "
                            "That is why sensors go on booms or rods are turned off while sampling."),
            "difficulty": "intermediate",
        },
        {
            "text": ("A constant hard-iron bias is added to every magnetometer reading.  Which "
                     "algorithm suffers more?"),
            "options": [
                "A) B-dot detumbling",
                "B) TRIAD/QUEST attitude determination",
                "C) Both equally",
                "D) Neither",
            ],
            "answer": 1,
            "explanation": ("B-dot uses the CHANGE in B, and a constant has zero derivative.  "
                            "TRIAD/QUEST use B as a direction, so a bias tilts the attitude solution."),
            "difficulty": "intermediate",
        },
    ],
    "star_trackers": [
        {
            "text": "Why is a single star tracker's roll accuracy worse than its cross-boresight accuracy?",
            "options": [
                "A) Roll is not measured at all",
                "B) Rotating about the line of sight barely moves stars near the image center",
                "C) The detector is rectangular",
                "D) Roll is limited by the update rate",
            ],
            "answer": 1,
            "explanation": ("Cross-boresight rotation shifts every star across the image; roll "
                            "moves stars only in proportion to their distance from center.  "
                            "NST: 3 arcsec vs 20 arcsec."),
            "difficulty": "basic",
        },
        {
            "text": ("A freshly deployed CubeSat tumbles at 8 °/s.  Its star tracker tolerates "
                     "~1 °/s.  What attitude source is available for detumbling?"),
            "options": [
                "A) The star tracker, at reduced accuracy",
                "B) None from the tracker: use B-dot (magnetometer only) or gyro damping",
                "C) The star tracker after a 4 s lost-in-space solve",
                "D) GPS",
            ],
            "answer": 1,
            "explanation": ("Stars smear into streaks above the rate limit, so the tracker cannot "
                            "solve.  Detumbling must work without attitude, which is why "
                            "B-dot needs only the magnetometer."),
            "difficulty": "basic",
        },
    ],
    "reaction_wheels": [
        {
            "text": "Reaction wheels hold attitude against a steady disturbance torque.  What happens over time?",
            "options": [
                "A) Nothing: wheels can do this forever",
                "B) Wheel momentum grows until it saturates; then the axis loses control",
                "C) The disturbance is cancelled and momentum stays zero",
                "D) The wheels heat up and stop",
            ],
            "answer": 1,
            "explanation": ("Wheels only exchange momentum with the bus.  An external disturbance "
                            "adds momentum that the wheels store until they reach h_max.  An "
                            "external-torque actuator (magnetorquers) must dump it."),
            "difficulty": "basic",
        },
        {
            "text": ("The dump law m = k(h×B)/|B|² is active.  The wheel momentum h is parallel "
                     "to B right now.  How fast is momentum being dumped?"),
            "options": [
                "A) As fast as possible",
                "B) Not at all at this instant: m×B cannot produce torque along B",
                "C) At half speed",
                "D) The wheels speed up",
            ],
            "answer": 1,
            "explanation": ("h×B = 0 when h ∥ B, and no dipole can make torque along B anyway.  "
                            "The field direction rotates around the orbit, so dumping resumes."),
            "difficulty": "advanced",
        },
    ],
    "state_estimation": [
        {
            "text": ("A pointing run shows 0.9° pointing error but only 0.005° attitude knowledge "
                     "error.  Where should you look first?"),
            "options": [
                "A) Better attitude sensors",
                "B) The controller and what it acts on (e.g. gyro bias in the rate)",
                "C) A better magnetic field model",
                "D) Higher simulation fidelity",
            ],
            "answer": 1,
            "explanation": ("The estimate is 200× better than the pointing, so knowledge is not the "
                            "limit.  Here the PD damping term acts on the gyro bias, leaving a "
                            "standing offset ≈ 2·Kd·bias/Kp."),
            "difficulty": "intermediate",
        },
        {
            "text": "In eclipse, the sun sensor is blind and the star tracker is in its Earth keep-out.  What does the rate-from-gyro estimator use for attitude?",
            "options": [
                "A) TRIAD with the magnetometer alone",
                "B) Dead reckoning: integrate the gyro from the last fix",
                "C) The last fix, frozen",
                "D) Truth",
            ],
            "answer": 1,
            "explanation": ("TRIAD needs two directions.  With no fix, the estimator propagates "
                            "the last attitude with the measured rate, and its error grows with "
                            "the gyro bias."),
            "difficulty": "basic",
        },
    ],
    "simulation_fidelity": [
        {
            "text": ("A wheel pointing loop is stable at Standard fidelity (1 s step) but diverges "
                     "with a 5 s step.  Why?"),
            "options": [
                "A) The integrator is less accurate",
                "B) The command is held for 5 s, a delay that destabilizes a fast loop",
                "C) Sensors are noisier at 5 s",
                "D) Drag is off",
            ],
            "answer": 1,
            "explanation": ("Flight software acts once per step and holds the command.  When "
                            "Kd·dt/I approaches 1, each correction overshoots and the loop "
                            "oscillates and diverges."),
            "difficulty": "advanced",
        },
        {
            "text": "When is Quick fidelity the right choice?",
            "options": [
                "A) Final verification before flight",
                "B) Early ConOps trades, before committing to a design",
                "C) Never: always use High",
                "D) Only for Monte Carlo",
            ],
            "answer": 1,
            "explanation": ("Quick answers 'roughly how long / does it work at all' fast.  "
                            "Confirm the chosen design at Standard and sign off at High."),
            "difficulty": "basic",
        },
    ],
}
