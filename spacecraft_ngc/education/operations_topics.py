"""
Education topics for Phase 4: sun-safe mode, guidance, the mode manager, fault
detection (FDIR) and mission operations.  Same shape as content.TOPICS (merged into it
there).

Numbers come from the defaults in fsw/modes.py, physics/power.py and ops/, or were
measured on the RefSat-6 flight layout (verification.flight_config), so what a student
reads is what the simulation does.
"""

OPERATIONS_TOPICS = {
    "sun_safe": {
        "title": "Sun-Safe Mode: Pointing the Array with Magnets Alone",
        "icon": "🛟",
        "sections": [
            {
                "heading": "Why safe mode uses the simplest hardware",
                "body": (
                    "Safe mode is where the spacecraft goes when something is wrong and nobody is "
                    "listening.  It must work after almost any single failure, and it must keep the "
                    "battery charging until the ground answers, which can take days.\n\n"
                    "So it uses the fewest, most robust parts: coarse sun sensors (photodiodes on "
                    "every face), the magnetometer and the magnetorquers.  No reaction wheels (a "
                    "failed wheel is a common reason to be in safe mode), no star tracker, and no "
                    "need for an attitude estimate.  The law needs only two directions in the body "
                    "frame: where the Sun is and where the field is.\n\n"
                    "In this simulator safe mode has two ADCS modes.  DETUMBLE (B-dot) removes rate "
                    "after separation or a fault.  SUN_SAFE then turns the solar array to the Sun "
                    "and holds it there."
                ),
                "key_points": [
                    "Safe mode must survive the failure that caused it: no wheels, no star tracker.",
                    "Its first job is power: the array to the Sun, then wait for the ground.",
                    "The law needs only the Sun and field directions, not an attitude.",
                ],
            },
            {
                "heading": "A spin about the array normal",
                "body": (
                    "A magnetorquer can only push perpendicular to the field, so it cannot hold an "
                    "attitude the way wheels do.  The trick is to spin.  A body spinning about one "
                    "axis resists being tipped (gyroscopic stiffness): a disturbance torque makes "
                    "the spin axis drift slowly instead of tumbling it.\n\n"
                    "The law is B-dot with a bias.  For a field that is nearly fixed in inertial "
                    "space, the body sees Ḃ = −ω × B.  Plain B-dot, m = −k·Ḃ, drives every rate "
                    "to zero.  Here the spin we want is subtracted first:\n\n"
                    "  m = −k (Ḃ − B × (ω*·A))  =  k (ω − ω*·A) × B\n\n"
                    "A is the array normal and ω* the target spin, 3 °/s.  The torque m × B damps "
                    "the difference between the rate and ω*·A, so the spacecraft settles into a "
                    "spin about the array normal.  Only the part of that difference perpendicular "
                    "to B is damped at any moment.  The field direction turns twice per polar orbit, "
                    "so over an orbit every axis is reached."
                ),
                "key_points": [
                    "Spinning gives gyroscopic stiffness: torques make the axis drift, not tumble.",
                    "Subtracting the wanted spin from Ḃ turns B-dot into a spin controller.",
                    "Magnetorquers act only perpendicular to B; the orbit supplies the other axes.",
                ],
            },
            {
                "heading": "Precessing toward the Sun",
                "body": (
                    "Once spinning, the angular momentum H ≈ I_A·ω*·A points along the array normal, "
                    "and dH/dt = τ.  To move A toward the Sun, apply the torque toward the Sun, not "
                    "across it.  This is the counter-intuitive part of gyroscopes: a spinning body "
                    "moves in the direction you push its momentum, not in the direction you twist "
                    "it.\n\n"
                    "  τ_p = k_p (ŝ − (ŝ·A) A)\n\n"
                    "is the part of the Sun direction ŝ perpendicular to A, so it changes only the "
                    "direction of H, not its size.  The rods deliver it through m = B × τ_p / |B|², "
                    "whose torque m × B is τ_p minus its part along B.\n\n"
                    "Coarse sun sensors give ŝ: each face's photodiode current is proportional to "
                    "the cosine of its Sun angle, and opposite faces give one component each.  They "
                    "see the Sun from any attitude and are accurate to a few degrees, which is "
                    "enough here.  In eclipse they are blind; τ_p is then zero and the spin "
                    "carries the attitude until the Sun returns."
                ),
                "key_points": [
                    "Push the momentum where you want the spin axis to go: τ along ŝ⊥, not A × ŝ.",
                    "m = B × τ / |B|² is the smallest dipole that gives τ's part perpendicular to B.",
                    "Coarse sun sensors see the whole sky; eclipse leaves the spin to hold the attitude.",
                ],
            },
            {
                "heading": "What the runs show",
                "body": (
                    "On the RefSat-6 layout (Standard fidelity), from rest after detumble, the array "
                    "reaches the Sun to within 1–5° in about 4,000 s, and the battery charges from "
                    "there.\n\n"
                    "Two lessons from building it:\n\n"
                    "  • Wheel momentum ruins it.  A wheel still spinning after a fault makes the bus "
                    "a gyrostat: the total momentum is no longer along A, and the spin never settles.  "
                    "So safe mode first spins the wheels down, u = −h/100 s, with the torque limited "
                    "to what the rods can remove (0.5·m_max·|B|), and DETUMBLE ends only when every "
                    "wheel holds less than 1e-3 N·m·s.\n"
                    "  • Rate from the magnetometer aliases.  Above about 40 °/s, at the 2 s Quick "
                    "step, successive field samples are too far apart, B-dot sees a slow rotation, "
                    "and 'rate low' can be declared while tumbling.  The criteria use the gyro when "
                    "it is healthy and the magnetometer rate only when it is not."
                ),
                "key_points": [
                    "Stored wheel momentum must be removed before a magnetic spin can settle.",
                    "Sampled-data B-dot aliases at high rate; check the rate source, not just the law.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: How long to precess the array 90° to the Sun?\n"
            "──────────────────────────────────────────────────────────────\n"
            "RefSat-6 inertia about the array normal (+Y): I_A = 0.1155 kg·m².\n"
            "Spin ω* = 3 °/s = 0.0524 rad/s → H = 0.1155 × 0.0524 = 6.05e-3 N·m·s.\n"
            "Precession torque, Sun perpendicular to A: k_p = 1e-5 N·m.\n"
            "Precession rate = τ / H = 1e-5 / 6.05e-3 = 1.65e-3 rad/s = 0.095 °/s.\n"
            "90° at that rate: 90 / 0.095 ≈ 950 s.\n\n"
            "The runs take about 4,000 s.  Why longer: only the torque perpendicular to B is "
            "available, the torque shrinks as A nears ŝ (|ŝ⊥| = sin of the angle), eclipse "
            "stops it, and the spin itself must first settle.  A first estimate within a factor "
            "of four is normal; it says the gain is in the right range."
        ),
    },

    "guidance": {
        "title": "Guidance: Where Should the Spacecraft Point?",
        "icon": "🧭",
        "sections": [
            {
                "heading": "Two directions fix an attitude",
                "body": (
                    "Guidance turns a mission goal ('image this field', 'charge the battery') into "
                    "a reference attitude q_ref and a reference rate ω_ref for the controller to "
                    "follow.\n\n"
                    "Every pointing mode here is built the same way: one body axis must point "
                    "exactly at one target (the primary), and a second body axis gets as close as "
                    "it can to a second target (the secondary).  This is the same construction as "
                    "TRIAD, used backwards: TRIAD finds the attitude from two measured directions; "
                    "guidance finds the attitude that puts two body axes on two wanted "
                    "directions.\n\n"
                    "  SUN_POINT: array normal → Sun (primary), imager → nadir (secondary).\n"
                    "  NADIR: imager → nadir (primary), array → Sun (secondary).\n"
                    "  TARGET: imager → a fixed roll from nadir across the track, over the target's\n"
                    "          strip (primary), +X along the ground track (secondary).  A push-broom\n"
                    "          imager must sweep the ground, not stare at it (topic: Push-Broom Imaging).\n"
                    "  INERTIAL: a fixed q_ref sent by the ground."
                ),
                "key_points": [
                    "Guidance outputs q_ref and ω_ref; control makes the bus follow them.",
                    "Primary axis exact, secondary as close as geometry allows.",
                    "The secondary choice is where power, thermal and imaging needs are traded.",
                ],
            },
            {
                "heading": "Tracking a moving target",
                "body": (
                    "Nadir and imaging strips move: the reference turns about once per orbit, "
                    "0.063 °/s, to keep following local nadir.  A controller that "
                    "sees only the attitude error lags behind, by roughly ω_ref·(Kd/Kp).\n\n"
                    "So guidance also gives the rate, found by evaluating the attitude one second "
                    "ahead and differencing.  The tracking law then reads\n\n"
                    "  τ = −Kp·q_e − Kd (ω − ω_ref) + I·ω̇_ref + ω × (Iω + h)\n\n"
                    "The rate error replaces the rate, so a bus that turns exactly with the "
                    "reference feels no damping torque.  The I·ω̇_ref term supplies the "
                    "acceleration the reference needs, and ω × (Iω + h) cancels the gyroscopic "
                    "coupling with the wheels' stored momentum.\n\n"
                    "Measured on RefSat-6 (the Pointing Budget's 12° strip: PID, MEKF, 1 Hz): while "
                    "the imager is on, the line-of-sight error is 0.047° (3σ), inside ADCS-002's 0.1°."
                ),
                "key_points": [
                    "A PD on attitude error alone lags a moving reference; feed the reference rate.",
                    "Feedforward of I·ω̇_ref and the gyroscopic term removes predictable torques.",
                    "Finite-differencing the guidance is simple and accurate enough at 1 s.",
                ],
            },
            {
                "heading": "Slews: rate and acceleration limits",
                "body": (
                    "Jumping q_ref straight to a new target would ask for torques the wheels cannot "
                    "give, and spin the bus past the star tracker's tracking limit.  A slew moves "
                    "the reference toward the target at a limited speed:\n\n"
                    "  speed = min(ω_max, √(2·α·θ), θ / 4 s)\n\n"
                    "ω_max = 0.5 °/s keeps the star tracker locked.  √(2αθ) is the fastest speed "
                    "from which the slew can still stop within the remaining angle θ at α = "
                    "0.05 °/s².  θ / 4 s makes the final approach linear, so the reference settles "
                    "on the target without chattering.  The change in speed per step is also "
                    "limited to α·dt, which shapes the start of the slew.\n\n"
                    "The result is the familiar trapezoid: accelerate, cruise, brake.  Its "
                    "duration is θ/ω_max + ω_max/α, and the ground planner uses exactly that to "
                    "check each imaging window.\n\n"
                    "Braking is the hardest part to follow.  The bus lags the reference during the "
                    "deceleration and needs about 20 s afterwards to settle within 0.1°.  A slew that "
                    "ends just as the imager turns on spoils the first seconds of the image."
                ),
                "key_points": [
                    "Slew limits come from hardware: wheel torque (α) and star-tracker rate (ω_max).",
                    "√(2αθ) is the braking curve: the fastest speed that can still stop in time.",
                    "Plan the slew and the settling before the window, not just the slew.",
                ],
            },
            {
                "heading": "Keep-out zones",
                "body": (
                    "Some directions must be avoided while pointing.  A star tracker blinded by the "
                    "Sun (45° exclusion here) or by Earth's limb (25°) gives no attitude.  An imager "
                    "pointed within 30° of the Sun can be damaged.\n\n"
                    "Guidance checks the predicted attitude at the middle of each imaging window "
                    "against these cones before it accepts the command.  A target whose geometry "
                    "violates one is refused (SKIPPED_KEEP_OUT), and the planner on the ground runs "
                    "the same check first, so the refusal should never happen in a good plan.  For "
                    "ground targets, the yaw about the boresight has two choices (+X forward or "
                    "backward along the track).  Guidance takes the one that keeps the array more "
                    "sunward."
                ),
                "key_points": [
                    "Keep-out checks protect the sensors and keep the star tracker useful.",
                    "Check onboard and on the ground: the onboard check is the safety net.",
                    "Yaw about the boresight is a free choice; use it for power.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Does the slew fit before the window?\n"
            "─────────────────────────────────────────────────────\n"
            "ω_max = 0.5 °/s, α = 0.05 °/s².\n"
            "Time to reach ω_max: 0.5 / 0.05 = 10 s, covering ½·0.05·10² = 2.5°.  Braking: the same.\n"
            "A 30° slew: 10 + (30 − 5)/0.5 + 10 = 70 s.  With 20–30 s to settle, that fits the 120 s "
            "of ADCS-005.\n\n"
            "But in Phase 4, with a 30° limit, a target 28° off nadir needed a 48° slew: the yaw also changes, from "
            "'array toward the Sun' (nadir) to 'track axis along the ground track' (target).  "
            "48° takes 10 + 86 + 10 = 106 s.  With a 120 s lead, the braking ended 12 s before "
            "the imager turned on, and the image started at 0.175° error, failing ADCS-002.\n"
            "The fix was in planning, not control: the lead is now 180 s, and the planner keeps a "
            "window only if slew time + 30 s of settling fits inside it.  The same window then "
            "imaged at 0.082° (Phase 4's PD law).  The 12° limit of Phase 5 (5 m GSD) keeps slews shorter."
        ),
    },

    "modes": {
        "title": "Modes: The Spacecraft's State Machine",
        "icon": "🔀",
        "sections": [
            {
                "heading": "System modes and ADCS modes",
                "body": (
                    "A spacecraft runs as a state machine.  Each mode says which sensors, actuators "
                    "and laws are active, and the transitions say when to change.  Real spacecraft "
                    "use two levels: a system mode for the whole vehicle, and subsystem modes under "
                    "it.  The system mode limits which ADCS modes are allowed:\n\n"
                    "  SAFE: DETUMBLE, SUN_SAFE (magnetorquers only).\n"
                    "  COMMISSIONING: SUN_SAFE, SUN_POINT, NADIR, CALIBRATION, INERTIAL.\n"
                    "  NOMINAL: SUN_POINT, NADIR, TARGET, INERTIAL.\n\n"
                    "Each system mode also has an entry ADCS mode: COMMISSIONING starts in "
                    "SUN_POINT, NOMINAL in NADIR.  The tables are data, not code: in the C++ they "
                    "are constexpr arrays, so the compiler checks them and a reviewer reads them in "
                    "one place."
                ),
                "key_points": [
                    "Two levels: the system mode bounds the subsystem modes.",
                    "Allowed-mode tables make illegal states impossible to command.",
                    "Keep transition rules in tables, not scattered if-statements.",
                ],
            },
            {
                "heading": "Who changes the mode",
                "body": (
                    "Transitions come from three places:\n\n"
                    "  • Autonomy, for things that cannot wait: DETUMBLE → SUN_SAFE when the rate "
                    "stays below 0.5 °/s for 60 s; SUN_SAFE → DETUMBLE above 6 °/s; NADIR → "
                    "SUN_POINT when the battery drops below 40% (back above 60%); TARGET → NADIR "
                    "when the imaging window ends.\n"
                    "  • Fault protection, for things that are wrong: any monitor that trips can "
                    "isolate a unit, change the ADCS mode, or put the whole vehicle in SAFE.\n"
                    "  • The ground, for everything else: commissioning, imaging, calibration, and "
                    "leaving SAFE.\n\n"
                    "Leaving SAFE is a ground decision on purpose.  If the spacecraft could recover "
                    "by itself, a persistent fault would cycle it in and out of safe mode, and each "
                    "cycle risks the vehicle.  Operators first find out why it went safe."
                ),
                "key_points": [
                    "Autonomy handles time-critical transitions; the ground handles the rest.",
                    "Entering SAFE is autonomous; leaving SAFE is commanded.",
                    "Hysteresis (40% / 60%) stops a threshold from toggling a mode every step.",
                ],
            },
            {
                "heading": "Entering safe mode",
                "body": (
                    "Entering SAFE does three things at once.  It flushes the command queue, because "
                    "commands planned for a healthy spacecraft may be wrong now.  It chooses "
                    "DETUMBLE if the rate is above the exit rate or any wheel still stores momentum, "
                    "else SUN_SAFE.  And it starts spinning the wheels down, because a magnetic "
                    "safe mode cannot control a bus with stored momentum.\n\n"
                    "Every transition is logged as an event with its reason (RATE_LOW, "
                    "GROUND_COMMAND, FAULT, LOW_POWER, ...).  On the next contact the operator "
                    "reads the event log first; it is the record of what the spacecraft decided and "
                    "why."
                ),
                "key_points": [
                    "Safe-mode entry flushes queued commands.",
                    "Events with reasons let the ground reconstruct what happened.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Why hysteresis?\n"
            "────────────────────────────────\n"
            "Suppose nadir pointing drains the battery at 1.5 W net and sun pointing charges it at "
            "+12 W, with a 77 Wh battery.\n"
            "With a single threshold at 40%: below 40% → sun point; above 40% → nadir.  1% of 77 Wh "
            "is 0.77 Wh; at +12 W that is 0.77 / 12 h ≈ 4 minutes.  The mode would switch every few "
            "minutes, each switch a slew, each slew spending momentum and time on target.\n"
            "With 40% / 60%: charging 20% (15.4 Wh) at 12 W takes about 77 minutes, close to a full "
            "orbit in sun point, then many orbits of imaging before the next charge.  The band "
            "width sets how often the mode changes."
        ),
    },

    "fdir": {
        "title": "FDIR: Fault Detection, Isolation and Recovery",
        "icon": "🚨",
        "sections": [
            {
                "heading": "Detect, isolate, recover",
                "body": (
                    "FDIR is the onboard logic that notices a failure and responds before the "
                    "ground can.  A LEO spacecraft is in contact for perhaps 10 minutes per pass, a "
                    "few passes a day; a tumble or a dead battery cannot wait for the next one.\n\n"
                    "Each monitor answers one question, with a persistence so that a single bad "
                    "sample does not trip it:\n\n"
                    "  IMU no data for 5 s → mark the IMU failed → SAFE.\n"
                    "  Magnetometer frozen for 10 samples → mark it failed → use the onboard field "
                    "model instead.\n"
                    "  Star tracker silent for 120 s while predicted clear → mark it failed → TARGET "
                    "falls back to NADIR.\n"
                    "  Wheel off its command by 5e-5 N·m for 10 s → mark it failed → SAFE if the "
                    "remaining wheels cannot control three axes.\n"
                    "  Rate above 2 °/s or pointing error above 10° for 30 s in a pointing mode → "
                    "SAFE.\n"
                    "  Battery below 25% → SAFE.\n\n"
                    "Responses go from small to large: use another source, drop a mode, go SAFE.  "
                    "The smallest response that keeps the spacecraft safe is the right one."
                ),
                "key_points": [
                    "Persistence (a count or a time) trades detection speed against false alarms.",
                    "Isolate the failed unit so the estimator never sees its data again.",
                    "Respond at the lowest level that works: substitute, degrade, then SAFE.",
                ],
            },
            {
                "heading": "Setting thresholds: false alarms against missed faults",
                "body": (
                    "Every threshold has two ways to be wrong.  Too tight, and noise trips it: a "
                    "false safe mode costs a day of operations.  Too loose, and a real fault is "
                    "missed.\n\n"
                    "The wheel monitor here is a measured example.  It compares the torque each "
                    "wheel delivered (from its momentum change) with what was commanded.  The first "
                    "tolerance, 5e-4 N·m, never tripped on a seized wheel.  In nadir a wheel holds "
                    "only about 4e-4 N·m·s and is commanded around 1e-6 N·m, so even a wheel that "
                    "stops dead in 5 s is off its command by under 1e-4 N·m.  The tolerance had to "
                    "be sized from the torques the mode actually uses, not from the wheel's 7e-3 N·m "
                    "maximum; it is now 5e-5 N·m, and the fault trips 10 s after seizure.\n\n"
                    "The star-tracker monitor shows the other trap.  The tracker is often silent for "
                    "good reasons: Sun or Earth in its field of view, or a slew too fast to track.  "
                    "The monitor counts silence only while guidance predicts a clear view with 5° "
                    "of margin and the rate is below the slew limit.  Otherwise every eclipse exit "
                    "or slew would 'fail' the tracker."
                ),
                "key_points": [
                    "Size a threshold from the signal the mode actually produces, not the hardware maximum.",
                    "Only count a sensor's silence when it should be producing data.",
                    "Test each monitor with the fault injected: a monitor never seen to trip is untested.",
                ],
            },
            {
                "heading": "Fault injection in this simulator",
                "body": (
                    "Faults are switched on per run (Faults panel).  Each has a start time and its own "
                    "parameters: gyro failure, star-tracker loss, stuck magnetometer, failed or "
                    "seized wheel, and an external torque.  They act on the truth side, so the FSW "
                    "sees only what a real spacecraft would: bad readings, a wheel that does not "
                    "respond, an unexplained rate.\n\n"
                    "Measured responses (start of phase 4, Standard fidelity): a seized wheel trips "
                    "WHEEL_MISMATCH 10 s after seizure and the vehicle goes SAFE and stays power "
                    "positive; a failed gyro trips IMU_NO_DATA in 4 s; a stuck magnetometer is "
                    "isolated in 20 s and nadir pointing continues on the field model; a lost star "
                    "tracker is isolated after 118 s.  A strong external torque trips RATE_LIMIT "
                    "after 30 s, and DETUMBLE then removes the wheel momentum magnetically over "
                    "several orbits, at about 3.6 µN·m."
                ),
                "key_points": [
                    "Inject faults in the truth model; let the FSW discover them.",
                    "Each fault needs a test that shows the detection time and the response.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Choosing a persistence time\n"
            "────────────────────────────────────────────\n"
            "The pointing-error monitor trips at 10° for 30 s.  Why not 1 s?\n"
            "A 30° slew at 0.5 °/s takes 70 s; during it the error to the final target is large "
            "by design.  The monitor compares against q_ref (the moving slew reference), so a "
            "normal slew stays within a degree or two, but a momentary 10° excursion (a wheel "
            "saturating for a few seconds) should not end the mission day.\n"
            "Why not 300 s?  At 2 °/s of uncontrolled rate the bus turns 600° in 300 s: the "
            "array could spend half that time away from the Sun.  30 s bounds the excursion to "
            "60° at the rate limit, which the battery can absorb."
        ),
    },

    "operations": {
        "title": "Mission Operations: Contacts, Commands and Phases",
        "icon": "📡",
        "sections": [
            {
                "heading": "Ground contacts",
                "body": (
                    "A LEO spacecraft talks to the ground only when a station can see it, above a "
                    "minimum elevation (5° here, to stay clear of terrain and atmosphere).  A "
                    "sun-synchronous orbit passes near both poles every orbit, so high-latitude "
                    "stations (Svalbard at 78° N, Fairbanks at 65° N) see it on most orbits.  A "
                    "station near the equator sees it a few times a day.\n\n"
                    "A pass lasts up to about 10 minutes at 500 km.  In that time the operators "
                    "receive the stored telemetry and event log, check health, and uplink the "
                    "next command load.  Everything between passes happens without them."
                ),
                "key_points": [
                    "Contacts are short and scheduled; most of the orbit is unattended.",
                    "Polar stations see a sun-synchronous orbit on most revolutions.",
                    "A pass is: downlink, assess, uplink, confirm.",
                ],
            },
            {
                "heading": "Time-tagged commands",
                "body": (
                    "An image over Kansas may be needed when no station is in view.  So commands "
                    "carry an execution time: the spacecraft stores them in a queue (16 slots, "
                    "ordered by time) and runs each when its time comes.  exec_time = 0 means now.\n\n"
                    "Each command is checked twice.  At receipt: is the time in the past, are the "
                    "arguments in range, is the queue full?  A failure is reported at once, while "
                    "the station can still see the spacecraft.  At execution: is the mode right, is "
                    "the battery above 50%, is the star tracker working, is the target within 12° of "
                    "nadir (the 5 m GSD limit) and outside the keep-out cones at mid-window?  The state may have "
                    "changed since receipt, so the second check is the one that protects the "
                    "spacecraft.\n\n"
                    "Every command has a sequence number, and telemetry reports the last command's "
                    "number and status (ACCEPTED, EXECUTED, SKIPPED_LOW_POWER, ...).  The ground "
                    "knows what ran by reading the acknowledgement, never by assuming."
                ),
                "key_points": [
                    "Time tags let the spacecraft act where the ground cannot see it.",
                    "Check at receipt (format) and at execution (state): conditions change.",
                    "Sequence numbers and acknowledgements close the loop with the ground.",
                ],
            },
            {
                "heading": "Planning imaging windows",
                "body": (
                    "The ground planner searches the next 3 hours in 10 s steps for each target's "
                    "closest approach.  A window is kept if the off-nadir angle there is at most 10° "
                    "(2° inside the onboard 12° limit, to absorb prediction error), the Sun is at "
                    "least 15° above the target's horizon (a picture needs light), and the keep-out "
                    "check passes.  The slew from nadir to the target, plus 30 s to settle, must fit "
                    "in the 180 s imaging lead.  Windows closer than 300 s are not both kept: the "
                    "spacecraft needs time to return to nadir.  At most two are uplinked per "
                    "contact.\n\n"
                    "The margins are deliberate.  The planner and the spacecraft predict the orbit "
                    "with different models, and a plan that is legal only by 0.1° will be refused "
                    "onboard some of the time."
                ),
                "key_points": [
                    "Plan with margin inside every onboard limit.",
                    "Lighting, reach, keep-out and slew time all constrain a window.",
                ],
            },
            {
                "heading": "Mission phases",
                "body": (
                    "A mission is run as a sequence of phases, each with an exit criterion and a "
                    "time limit:\n\n"
                    "  1. Detumble after separation (up to 4 orbits).\n"
                    "  2. Sun-safe, then commissioning once the battery is above 60% (6 orbits).\n"
                    "  3. Calibrate the gyros for 1,200 s, then go NOMINAL (4 orbits).\n"
                    "  4. Hold nadir for one orbit (2 orbits).\n"
                    "  5. Take one image (8 orbits).\n\n"
                    "A phase that runs past its limit is an anomaly: the run stops so it can be "
                    "investigated, just as an operations team would stop and review before "
                    "continuing.  You can start at any phase (the spacecraft is placed in that "
                    "phase's starting state) and stop after any later one.\n\n"
                    "Measured, Standard fidelity, phases 1–5: all complete by 24,216 s (4.3 orbits); "
                    "the battery's lowest state of charge is 39%."
                ),
                "key_points": [
                    "Each phase has an exit criterion and a time limit.",
                    "An overrun is an anomaly to investigate, not something to wait out.",
                ],
            },
            {
                "heading": "The power budget",
                "body": (
                    "The battery model is simple on purpose: energy in from the array, energy out "
                    "to the loads, clipped between empty and full.\n\n"
                    "  In: 28 W × cos(Sun angle on the array), zero in eclipse.\n"
                    "  Out: 5 W bus + 2.5 W ADCS + 0.5 W per active wheel + up to 0.4 W per rod "
                    "+ 8 W payload while imaging + 6 W transmitter in contact.\n\n"
                    "The battery is 77 Wh.  Sun pointing is strongly power positive; nadir pointing "
                    "turns the array away from the Sun for part of the orbit; imaging and contacts "
                    "are the large loads.  This is why the modes are power-aware: low charge moves "
                    "the spacecraft to sun-point, and very low charge to SAFE."
                ),
                "key_points": [
                    "Energy balance over an orbit decides which modes are sustainable.",
                    "Imaging and downlink are the big loads; plan them where power allows.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: An orbit's energy balance in sun point\n"
            "──────────────────────────────────────────────────────\n"
            "Orbit period at 500 km: 94.6 min.  Assume 35 min of eclipse, 59.6 min of Sun.\n"
            "In: 28 W × 59.6 / 60 h = 27.8 Wh (array square to the Sun).\n"
            "Out: (5 + 2.5 + 3 × 0.5) W = 9.0 W × 94.6 / 60 h = 14.2 Wh, plus a 10 min contact: "
            "6 W × 10 / 60 = 1.0 Wh.\n"
            "Net: 27.8 − 15.2 = +12.6 Wh per orbit, 16% of the 77 Wh battery.\n"
            "One 60 s image costs 8 W × 1 min = 0.13 Wh, but the slew and the time off the Sun "
            "around it cost far more than the payload itself."
        ),
    },
}
