"""
Education topics for sensors, estimation, reaction wheels and simulation
fidelity.  Same shape as content.TOPICS (merged into it there).

Every number here matches a model default (sensors/, catalog.py,
physics/reaction_wheel.py, physics/atmosphere.py), so what a student reads is
what the simulation does.
"""

SENSOR_TOPICS = {
    "gyroscopes_imu": {
        "title": "Gyroscopes and IMUs: Measuring Rotation",
        "icon": "🌀",
        "sections": [
            {
                "heading": "What the gyro measures, and where its errors come from",
                "body": (
                    "A MEMS gyroscope measures body angular rate with a vibrating proof mass: "
                    "rotation produces a Coriolis force on the mass, which the electronics "
                    "sense.  The simulator's default IMU is the Analog Devices ADIS16505-1, a "
                    "6-axis unit (3 gyros + 3 accelerometers sharing one package and one clock).\n\n"
                    "Each error term has a physical cause and a distinct effect on control:\n\n"
                    "  • Angle random walk (ARW, 0.13 °/√hr on the ADIS16505-1).  Cause: "
                    "thermo-mechanical and electronic noise.  Effect: white noise on every rate "
                    "sample; when you integrate rate to get attitude, the angle wanders like a "
                    "random walk, growing as ARW·√t: about 0.13° after an hour.\n\n"
                    "  • Turn-on bias (0.1 °/s 1σ, a class-typical value, flagged unverified).  "
                    "Cause: stress, temperature and electronics offsets that settle differently "
                    "each power-up.  Effect: a constant false rate.  A controller trusting the "
                    "gyro 'corrects' rotation that isn't there.\n\n"
                    "  • Bias instability (2.3 °/hr).  Cause: slow temperature and aging drift.  "
                    "Effect: even a calibrated bias wanders, so it must be re-estimated "
                    "continuously.  Modeled as a Gauss-Markov process around the turn-on value.\n\n"
                    "  • Range (±125 °/s).  Readings clip; irrelevant except in violent tumbles."
                ),
                "key_points": [
                    "ARW → attitude random walk ∝ √t.  Bias → attitude error ∝ t.",
                    "Bias dominates for any integration longer than a few seconds.",
                    "That is why flight software estimates gyro bias (an MEKF does this).",
                ],
            },
            {
                "heading": "Gyro feedback in the control loop",
                "body": (
                    "With 'Rate from gyro' checked, the controller's ω is the gyro reading, "
                    "bias included.  Two consequences you can see in the simulator:\n\n"
                    "  • Gyro Rate Damping (m = k ω×B/|B|²) drives the MEASURED rate to zero, so "
                    "the TRUE rate settles to minus the bias.  The spacecraft keeps spinning at "
                    "about 0.1 °/s, and the controller believes it is stopped.\n\n"
                    "  • PD pointing's damping term −Kd·ω pushes against the bias, and the "
                    "proportional term balances it with a standing attitude error of about "
                    "2·Kd·b/Kp.  With the wheel-PD defaults that is ~1°.\n\n"
                    "Open the Estimation page after a run: its rate-error chart shows the rate error "
                    "flight software lived with, next to the true bias (dashed)."
                ),
                "key_points": [
                    "A controller cannot remove an error it cannot observe.",
                    "Residual rate after gyro damping ≈ gyro bias.",
                    "Pointing offset from bias ≈ 2·Kd·bias / Kp.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Dead reckoning on a MEMS gyro\n"
            "─────────────────────────────────────────────\n"
            "The star tracker drops out for 10 minutes (600 s).  Attitude is propagated\n"
            "by integrating the gyro.\n\n"
            "  ARW contribution:  0.13 °/√hr × √(600/3600 hr)  = 0.05°\n"
            "  Bias (uncalibrated, 0.1 °/s): 0.1 × 600         = 60°\n"
            "  Bias (calibrated, 2.3 °/hr instability):\n"
            "                    2.3 °/hr × 600/3600 hr        = 0.4°\n\n"
            "Lesson: the turn-on bias, not the noise, decides how long you can coast.\n"
            "Estimating it (MEKF) turns a 60° error into a 0.4° error."
        ),
    },

    "accelerometers": {
        "title": "Accelerometers in Orbit: What They Can and Cannot Feel",
        "icon": "📈",
        "sections": [
            {
                "heading": "Free fall cancels gravity",
                "body": (
                    "An accelerometer measures specific force: the acceleration of its case "
                    "minus gravity.  In orbit the spacecraft and the proof mass free-fall "
                    "together, so gravity, the largest force by far, reads ZERO.  What remains:\n\n"
                    "  • Non-gravitational forces on the whole bus: atmospheric drag, solar "
                    "pressure, thrusters.  At 400 km, drag on an 8 kg 6U CubeSat is about "
                    "2×10⁻⁶ m/s² (0.2 µg) [Vallado exponential atmosphere, Cd = 2.2].\n\n"
                    "  • The motion of the sensor's mount point relative to the center of mass: "
                    "ω̇ × p (tangential, from angular acceleration, e.g. a reaction wheel "
                    "spinning the bus) and ω × (ω × p) (centripetal, from tumbling).  These are "
                    "zero only if the IMU sits exactly at the center of mass."
                ),
                "key_points": [
                    "Gravity is not sensed in orbit; only non-gravitational forces are.",
                    "Drag in LEO is micro-g: real but tiny.",
                    "Off-center IMUs feel rotation: the 'lever arm' effect.",
                ],
            },
            {
                "heading": "Signal versus noise",
                "body": (
                    "The ADIS16505-1's accelerometer has 26.5 µg in-run bias stability, and its "
                    "velocity random walk (0.04 m/s/√hr, a class-typical value flagged unverified) "
                    "gives about 200 µg of noise per 10 Hz sample.  Compare:\n\n"
                    "  • Drag at 400 km: ~0.2 µg.  About 100× below the bias; invisible.  "
                    "Missions that measure drag fly electrostatic accelerometers (GRACE, GOCE).\n"
                    "  • Tumbling at 8 °/s with the IMU 13 cm off-center: ω²·r ≈ 260 µg.  "
                    "Visible above the noise.\n"
                    "  • A 7 mN·m wheel torque on a 0.08 kg·m² axis: ω̇ ≈ 0.09 rad/s², "
                    "×13 cm ≈ 1.1 mg.  Clearly visible: the accelerometer 'hears' the actuators.\n\n"
                    "So on a CubeSat the accelerometer is a diagnostic of rotation and actuator "
                    "activity, and only becomes a drag sensor at very low altitude."
                ),
                "key_points": [
                    "Compare every signal to the bias and noise floor before trusting it.",
                    "Actuator activity and tumbling are visible; LEO drag usually is not.",
                    "Mount location changes what an accelerometer sees.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Lever-arm acceleration\n"
            "──────────────────────────────────────\n"
            "IMU at p = (0.1, 0, 0) m, bus spinning ω = (0, 0, 0.2) rad/s,\n"
            "spinning up at ω̇ = (0, 0, 0.01) rad/s²:\n\n"
            "  ω × (ω × p) = (−0.004, 0, 0) m/s²   (centripetal, toward the spin axis)\n"
            "  ω̇ × p      = (0, 0.001, 0) m/s²     (tangential)\n"
            "  reading     = (−0.004, 0.001, 0) m/s² ≈ (−410, 100, 0) µg\n\n"
            "tests/test_sensor_physics.py checks exactly this case."
        ),
    },

    "magnetometers": {
        "title": "Magnetometers: Errors, Calibration and Interference",
        "icon": "🧲",
        "sections": [
            {
                "heading": "What limits a magnetometer",
                "body": (
                    "The default magnetometer is the PNI RM3100 (magneto-inductive): 15 nT "
                    "noise at 200 cycle counts, against a LEO field of roughly 20-50 µT.  Noise "
                    "is rarely the problem.  The spacecraft itself is:\n\n"
                    "  • Hard-iron bias.  Cause: magnetized parts (motors, batteries, "
                    "fasteners) near the sensor add a constant field.  Effect: B-dot is barely "
                    "affected (a constant has zero derivative), but TRIAD/QUEST use B as a "
                    "direction, so the attitude solution tilts.  Fixed by on-orbit calibration.\n\n"
                    "  • Misalignment.  Cause: mounting tolerance.  Effect: a fixed rotation of "
                    "every reading; again it is the attitude solution that suffers.\n\n"
                    "  • Magnetorquer interference.  Cause: an energized rod IS a magnet.  Its "
                    "field at distance r is B = μ0/4π · (3(m·r̂)r̂ − m)/r³: a 0.2 A·m² rod "
                    "10 cm away produces 40 µT on its axis, as large as Earth's field.  "
                    "Effect: B-dot sees its own command, and the loop can stall."
                ),
                "key_points": [
                    "The spacecraft's own magnetism is a bigger error than sensor noise.",
                    "Rod fields fall as 1/r³: distance is the cheapest fix.",
                    "Real designs use booms or turn rods off while sampling (duty cycling).",
                ],
            },
            {
                "heading": "Seeing it in the simulator",
                "body": (
                    "Run the scenario 'Magnetometer next to the torque rods'.  It enables "
                    "'Sampled while rods are on', so each reading includes every rod's dipole "
                    "field at the magnetometer's mount.  Detumbling stalls.  Turn the option "
                    "off (Sensors panel → the magnetometer's error model) to model duty cycling, or move the "
                    "magnetometer away from the rods (Sensors panel, or click a face in the 3D view) "
                    "and compare."
                ),
                "key_points": [
                    "Placement is a design decision with control consequences.",
                    "Duty cycling trades control authority for clean measurements.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Is the rod too close?\n"
            "─────────────────────────────────────\n"
            "Rod dipole m = 0.2 A·m² along +X, magnetometer 12 cm away on the rod axis:\n"
            "  B = 1e-7 × 2 × 0.2 / 0.12³ = 23 µT\n"
            "Earth's field ≈ 30 µT, so the reading is ~80% wrong while the rod is on.\n"
            "At 30 cm (a short boom): 1e-7 × 2 × 0.2 / 0.3³ = 1.5 µT, a 5% error."
        ),
    },

    "star_trackers": {
        "title": "Star Trackers: Precise, but Not Always Available",
        "icon": "✨",
        "sections": [
            {
                "heading": "How they work and how accurate they are",
                "body": (
                    "A star tracker photographs the sky, matches the star pattern to a catalog "
                    "and outputs full attitude: the most accurate attitude sensor a CubeSat "
                    "carries.  The default is the Blue Canyon Technologies NST: 3 arcsec (1σ) "
                    "across the boresight, 20 arcsec about it, 5 Hz.\n\n"
                    "Why is roll worse?  Rotating about the line of sight moves the stars near "
                    "the image center very little, so the roll angle is poorly observed.  Two "
                    "trackers at an angle fix this."
                ),
                "key_points": [
                    "Arcsecond-level accuracy, 1000× better than a magnetometer-based solution.",
                    "Roll about the boresight is ~7× less accurate than cross-boresight.",
                ],
            },
            {
                "heading": "Why it goes blind",
                "body": (
                    "  • Sun keep-out (45° half-cone on the NST's standard baffle).  Cause: "
                    "stray sunlight floods the detector.  \n"
                    "  • Earth-limb keep-out (25°, a placeholder flagged unverified).  Cause: "
                    "the bright limb.  At 400 km Earth itself subtends a 70° half-angle, so the "
                    "boresight must be at least ~95° from nadir: above the horizon.\n"
                    "  • Rate limit (~1 °/s, class-typical, flagged unverified).  Cause: stars "
                    "smear into streaks during the exposure.  A tumbling spacecraft has no "
                    "star tracker until it is detumbled.\n\n"
                    "With an inertially fixed attitude, the Earth sweeps past the boresight "
                    "every orbit: in the default orbit a +Y tracker is usable about half of "
                    "each orbit.  The Estimation page shows the gaps and what the "
                    "estimator did during them (dead reckoning on the gyro)."
                ),
                "key_points": [
                    "Availability, not accuracy, is the design driver.",
                    "Mount the tracker away from the Sun and toward zenith if the attitude allows.",
                    "During outages, attitude comes from the gyro, so gyro bias matters.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Will the tracker see stars?\n"
            "───────────────────────────────────────────\n"
            "Altitude 400 km: Earth angular radius = asin(6378/6778) = 70.3°.\n"
            "Earth keep-out 25° → boresight must be > 95.3° from nadir.\n"
            "Pointing at orbit normal: always 90° from nadir → never available!\n"
            "Pointing in the orbit plane: nadir angle sweeps 0-180° each orbit →\n"
            "available roughly (180 − 95.3)/180 ≈ 47% of the time.\n"
            "The 'Star tracker outages' scenario shows what happens in the other 53%."
        ),
    },

    "reaction_wheels": {
        "title": "Reaction Wheels and Momentum Management",
        "icon": "⚙",
        "sections": [
            {
                "heading": "Torque by momentum exchange",
                "body": (
                    "A reaction wheel's motor applies torque u to its rotor; the rotor pushes "
                    "back on the bus with −u.  Total angular momentum (bus + wheels) is "
                    "unchanged; it is just moved between them.  The equations the simulator "
                    "integrates:\n\n"
                    "    I·ω̇ = τ_external − Σ aᵢuᵢ − ω × (I·ω + Σ aᵢhᵢ)\n"
                    "    ḣᵢ = uᵢ\n\n"
                    "The default wheel is the Blue Canyon Technologies RWP050: 0.050 N·m·s and "
                    "7 mN·m (from third-party catalogs, flagged unverified).  That is about "
                    "1000× the torque a 0.2 A·m² magnetorquer can make, and on any axis, which "
                    "is why precise pointing uses wheels."
                ),
                "key_points": [
                    "Wheels move momentum around; they never remove it.",
                    "Fast, precise, any-axis torque.",
                    "Commanded ≠ delivered when the torque or momentum limit is hit.",
                ],
            },
            {
                "heading": "Saturation and dumping",
                "body": (
                    "External disturbances (gravity gradient, drag, residual dipole) add "
                    "momentum that the wheels absorb to hold attitude.  A wheel at its "
                    "momentum limit (maximum speed) can no longer accelerate that way, so "
                    "the axis is out of control.\n\n"
                    "Magnetorquers provide an EXTERNAL torque, so they can remove momentum: "
                    "m = k (h × B)/|B|² makes τ = −k·h⊥.  The wheels hold attitude while the "
                    "rods slowly bleed momentum.  Only the part of h perpendicular to B can be "
                    "dumped at any instant; the field direction changes around the orbit, so "
                    "every axis gets its turn.\n\n"
                    "Watch it in 'Wheel saturation and momentum dumping': Actuators → wheel "
                    "momentum falls over the orbit while pointing holds."
                ),
                "key_points": [
                    "Wheels need an external-torque actuator to unload them.",
                    "Dump rate is limited by the rods: m_max·|B| ≈ 6 µN·m.",
                    "Momentum along B cannot be dumped at that instant.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: How long to dump?\n"
            "─────────────────────────────────\n"
            "Wheel at 0.045 N·m·s, rods 0.2 A·m², field 30 µT:\n"
            "  max dump torque = 0.2 × 30e-6 = 6 µN·m\n"
            "  time ≥ 0.045 / 6e-6 = 7500 s ≈ 1.4 orbits (best case)\n"
            "In practice it takes longer, because only h⊥B can be dumped at any instant.\n"
            "Compare the wheel's own torque: 7 mN·m, 1000× more."
        ),
    },

    "state_estimation": {
        "title": "State Estimation: Feeding Sensors to the Controller",
        "icon": "🧭",
        "sections": [
            {
                "heading": "Truth versus knowledge",
                "body": (
                    "The simulator keeps two worlds apart: TRUTH (the integrated state) and "
                    "KNOWLEDGE (what flight software believes, built only from sensor "
                    "readings).  Control laws only ever see knowledge.\n\n"
                    "  • Perfect knowledge: the controller is told the truth.  Use it to "
                    "separate 'is my control law good?' from 'are my sensors good enough?'.\n"
                    "  • Sensor feedback (rate from gyro): rate comes from the gyro, the field "
                    "from the magnetometer, and attitude from the best source available that "
                    "step: star tracker, else sun sensor + magnetometer (TRIAD/QUEST), else "
                    "dead reckoning (integrate the gyro from the last fix).\n\n"
                    "Each feedback path has its own checkbox.  Unchecked means 'use truth for "
                    "this quantity', so you can add sensors to the loop one at a time and see "
                    "what each one costs."
                ),
                "key_points": [
                    "Pointing error = control error + knowledge error.",
                    "Compare a run with perfect knowledge against one with sensors.",
                    "Check which source fed attitude, and when, on the Estimation page.",
                ],
            },
            {
                "heading": "Sun sensors and the limits of simple estimators",
                "body": (
                    "The default sun sensor (NewSpace Systems NFSS-411, 0.1° RMS, 140° field "
                    "of view) works only when the Sun is in view and the spacecraft is not in "
                    "eclipse.  TRIAD/QUEST need two directions (Sun + field), so in eclipse "
                    "they have nothing to work with.\n\n"
                    "Rate-from-gyro uses the raw gyro: it never learns the bias.  The MEKF "
                    "estimator (Control panel) estimates attitude AND gyro bias together, "
                    "weighting each sensor by its noise.  Run 'Star tracker outages (dead "
                    "reckoning)' and then 'Star tracker outages with an MEKF': same sensors, "
                    "3σ knowledge error 77° against 3.6°.  See the topic 'Kalman Filtering on "
                    "Rotations'."
                ),
                "key_points": [
                    "Vector methods need two non-parallel directions at once.",
                    "Without bias estimation, every outage costs bias × duration.",
                    "MEKF: estimate the bias, blend sensors by their accuracy.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Reading the knowledge plot\n"
            "──────────────────────────────────────────\n"
            "'Fine pointing with reaction wheels', Standard fidelity:\n"
            "  knowledge error with star tracker fixes:   ~0.005°\n"
            "  pointing error at the end:                 ~0.9°\n"
            "The estimate is 200× better than the pointing, so the pointing error is\n"
            "NOT a knowledge problem: it is the controller acting on gyro bias\n"
            "(see Gyroscopes and IMUs: offset ≈ 2·Kd·bias/Kp)."
        ),
    },

    "simulation_fidelity": {
        "title": "Simulation Fidelity: Quick Looks vs the Operational Picture",
        "icon": "🎚",
        "sections": [
            {
                "heading": "What the fidelity setting changes",
                "body": (
                    "  • Quick: 2 s flight-software step, loose integrator, white sensor noise "
                    "only (no biases, drift or misalignment), no drag on the orbit, IGRF dipole "
                    "term only.  For ConOps questions like 'roughly how long does detumbling take?'.\n"
                    "  • Standard: 1 Hz flight software, full sensor error models, drag, full IGRF.  "
                    "The realistic default.\n"
                    "  Disturbance torques are chosen separately (Bus panel) at every fidelity.\n"
                    "  • High: 10 Hz flight software, tight integrator.  For the operational "
                    "picture; several times slower.\n\n"
                    "The control step matters most.  The controller acts once per step and "
                    "holds its command, which is a delay.  Fast loops (wheels, high gains) "
                    "go unstable if the step is too long: wheel PD pointing is stable at 2 s "
                    "but diverges at 5 s, because Kd·dt/I approaches 1."
                ),
                "key_points": [
                    "Start Quick to explore, confirm at Standard, sign off at High.",
                    "If Quick and Standard disagree, the difference IS the finding.",
                    "A too-coarse step can turn a stable design unstable.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Choosing a fidelity\n"
            "───────────────────────────────────\n"
            "One orbit, B-dot detumble from 8 °/s, every disturbance torque on, this machine:\n"
            "  Quick     ~ 7 s    (2 s step, ideal-ish sensors, dipole field)\n"
            "  Standard  ~ 20 s   (1 s step, full sensor errors, drag, full IGRF)\n"
            "  High      ~ 140 s  (0.1 s step, ~7× Standard)\n"
            "100-run Monte Carlo at Standard ≈ 35 min; at Quick ≈ 12 min.\n"
            "Run the trade study at Quick, then re-run the chosen design at Standard."
        ),
    },
}
