"""Quiz questions for sun-safe, guidance, modes, FDIR and operations (merged into QUIZZES)."""

OPERATIONS_QUIZZES: dict[str, list[dict]] = {
    "sun_safe": [
        {
            "text": "Why does sun-safe mode avoid the reaction wheels and the star tracker?",
            "options": [
                "A) They use too much power",
                "B) Safe mode must work after the failure that caused it, and a failed wheel or "
                "tracker is a common cause",
                "C) Magnetorquers are more accurate",
                "D) The star tracker cannot see the Sun",
            ],
            "answer": 1,
            "explanation": ("Safe mode is the fallback for almost any fault.  It uses the fewest, most robust "
                            "parts (coarse sun sensors, magnetometer, magnetorquers) so it still works when a "
                            "wheel or the star tracker is the problem."),
            "difficulty": "beginner",
        },
        {
            "text": ("A spacecraft spins about its array normal A.  To turn A toward the Sun direction ŝ, which "
                     "torque should be applied?"),
            "options": ["A) Along A × ŝ", "B) Along ŝ − (ŝ·A)A", "C) Along −A", "D) Along ŝ × A"],
            "answer": 1,
            "explanation": ("dH/dt = τ, and H points along A.  To move H toward ŝ, push it toward ŝ: the part of ŝ "
                            "perpendicular to A.  A torque along A × ŝ would make the spin axis precess sideways, "
                            "at right angles to the Sun."),
            "difficulty": "intermediate",
        },
        {
            "text": "The sun-safe law is m = −k(Ḃ − B × (ω*·A)).  What does subtracting B × (ω*·A) do?",
            "options": [
                "A) Removes magnetometer bias",
                "B) Makes the law damp the rate toward a spin ω* about A, instead of toward zero",
                "C) Points A along B",
                "D) Limits the dipole",
            ],
            "answer": 1,
            "explanation": ("In the body frame Ḃ ≈ −ω × B.  So Ḃ − B × (ω*·A) = −(ω − ω*·A) × B, and the law "
                            "damps ω − ω*·A: plain B-dot with a target spin.  The spin gives gyroscopic "
                            "stiffness."),
            "difficulty": "intermediate",
        },
        {
            "text": ("After a fault a wheel still holds 0.01 N·m·s.  Why must it be spun down before sun-safe "
                     "can settle?"),
            "options": [
                "A) The wheel draws too much power",
                "B) The stored momentum makes the bus a gyrostat: the total momentum is no longer along A, "
                "so the spin about A never settles",
                "C) The magnetometer reads the wheel's field",
                "D) It need not be: sun-safe ignores the wheels",
            ],
            "answer": 1,
            "explanation": ("The magnetic law controls the total angular momentum, bus plus wheels.  With h ≠ 0 "
                            "the bus nutates about a direction that is not A.  Safe mode spins the wheels down, "
                            "within what the rods can remove, before it declares the rate low."),
            "difficulty": "advanced",
        },
    ],
    "guidance": [
        {
            "text": "In NADIR mode, which is the primary axis and which the secondary?",
            "options": [
                "A) Primary: array → Sun; secondary: imager → nadir",
                "B) Primary: imager → nadir; secondary: array → Sun",
                "C) Primary: star tracker → zenith; secondary: imager → nadir",
                "D) Both exact",
            ],
            "answer": 1,
            "explanation": ("The primary is met exactly and the secondary as closely as geometry allows.  Nadir "
                            "mode exists to point the imager, so the imager is primary; the array takes what "
                            "Sun it can."),
            "difficulty": "beginner",
        },
        {
            "text": ("A PD controller on attitude error alone tracks a reference turning at ω_ref.  What happens, "
                     "and what fixes it?"),
            "options": [
                "A) Nothing: PD tracks any reference",
                "B) It lags by about ω_ref·Kd/Kp; feed ω_ref into the rate term (ω − ω_ref)",
                "C) It overshoots; reduce Kp",
                "D) It saturates the wheels; add a momentum dump",
            ],
            "answer": 1,
            "explanation": ("With −Kd·ω, a bus turning with the reference feels a braking torque Kd·ω_ref, which "
                            "the proportional term must balance with an error of Kd·ω_ref/Kp.  Damping the rate "
                            "error ω − ω_ref removes it."),
            "difficulty": "intermediate",
        },
        {
            "text": ("With ω_max = 0.5 °/s and α = 0.05 °/s², how long does a 40° rest-to-rest slew take, "
                     "ignoring settling?"),
            "options": ["A) 80 s", "B) 90 s", "C) 100 s", "D) 40 s"],
            "answer": 1,
            "explanation": ("Accelerating to 0.5 °/s takes 10 s and covers 2.5°; braking the same.  Cruise "
                            "35° at 0.5 °/s = 70 s.  Total 10 + 70 + 10 = 90 s, which is θ/ω_max + ω_max/α."),
            "difficulty": "intermediate",
        },
        {
            "text": ("In Phase 4, targets were within 28° of nadir, yet a slew to one was 48°.  Why can the slew exceed the "
                     "off-nadir angle?"),
            "options": [
                "A) Orbit prediction error",
                "B) The yaw changes too: nadir mode turns the array toward the Sun, target mode turns the "
                "track axis along the ground track",
                "C) The star tracker keep-out forces a detour",
                "D) The slew overshoots",
            ],
            "answer": 1,
            "explanation": ("Both attitudes are two-vector attitudes with different secondaries.  The rotation "
                            "between them combines the boresight tilt and a yaw about it.  The planner checks "
                            "the full rotation, not just the off-nadir angle."),
            "difficulty": "advanced",
        },
    ],
    "modes": [
        {
            "text": "Which ADCS modes does the SAFE system mode allow here?",
            "options": [
                "A) All of them",
                "B) DETUMBLE and SUN_SAFE",
                "C) SUN_POINT and NADIR",
                "D) Only DETUMBLE",
            ],
            "answer": 1,
            "explanation": ("SAFE allows only the magnetorquer modes.  The allowed-mode table makes a wheel mode "
                            "in SAFE impossible to command."),
            "difficulty": "beginner",
        },
        {
            "text": "Why does the spacecraft enter SAFE by itself but leave it only on a ground command?",
            "options": [
                "A) Leaving SAFE needs more power",
                "B) An autonomous exit could cycle in and out of SAFE on a persistent fault; operators first "
                "find the cause",
                "C) The flight software cannot leave SAFE",
                "D) Regulations require it",
            ],
            "answer": 1,
            "explanation": ("Entry protects the vehicle and cannot wait for a contact.  Exit can wait, and should: "
                            "each re-entry into a faulty state risks the spacecraft."),
            "difficulty": "beginner",
        },
        {
            "text": ("NADIR switches to SUN_POINT below 40% charge and back above 60%.  What would one threshold "
                     "at 40% for both cause?"),
            "options": [
                "A) Nothing different",
                "B) The mode would toggle every few minutes as the charge crossed 40%, each switch a slew",
                "C) The battery would overcharge",
                "D) The spacecraft would go SAFE",
            ],
            "answer": 1,
            "explanation": ("Without hysteresis, noise and small charge changes cross the threshold repeatedly.  "
                            "The 20% band makes each charge cycle last about an orbit."),
            "difficulty": "intermediate",
        },
        {
            "text": "Entering SAFE flushes the command queue.  Why?",
            "options": [
                "A) To save memory",
                "B) Queued commands were planned for a healthy spacecraft and may be wrong or unsafe now",
                "C) The queue is not allowed in SAFE",
                "D) To reset the sequence numbers",
            ],
            "answer": 1,
            "explanation": ("An imaging command planned yesterday assumed working wheels and a working star "
                            "tracker.  After a fault the ground replans from the new state."),
            "difficulty": "beginner",
        },
    ],
    "fdir": [
        {
            "text": "What does a persistence (a count or a time) on a fault monitor trade?",
            "options": [
                "A) Power against accuracy",
                "B) Detection speed against false alarms",
                "C) Memory against CPU",
                "D) Nothing: shorter is always better",
            ],
            "answer": 1,
            "explanation": ("A single bad sample should not trip a monitor.  Waiting longer avoids false alarms "
                            "but lets a real fault act for longer before the response."),
            "difficulty": "beginner",
        },
        {
            "text": ("A wheel monitor with a 5e-4 N·m tolerance never trips on a seized wheel in nadir mode.  What "
                     "is the likely cause?"),
            "options": [
                "A) The wheel did not really seize",
                "B) The torques nadir mode uses (around 1e-6 N·m, under 1e-4 N·m even while the wheel stops) "
                "are below the tolerance",
                "C) The monitor is disabled in nadir",
                "D) The tolerance should be larger",
            ],
            "answer": 1,
            "explanation": ("A threshold must be sized from the signal the mode produces, not the hardware "
                            "maximum.  Here it is 5e-5 N·m, and the fault is found 10 s after seizure."),
            "difficulty": "intermediate",
        },
        {
            "text": "The star tracker has returned nothing for 120 s.  When should FDIR declare it failed?",
            "options": [
                "A) Always: 120 s is long",
                "B) Only if, during that time, guidance predicted a clear view (Sun and Earth outside their "
                "keep-outs with margin) and the rate was within the tracking limit",
                "C) Only in eclipse",
                "D) Never: star trackers do not fail",
            ],
            "answer": 1,
            "explanation": ("Star trackers are often silent for good reasons: blinded by the Sun or Earth, or "
                            "turning too fast.  Counting silence only when the tracker should be producing data "
                            "avoids failing a healthy unit at every eclipse exit or slew."),
            "difficulty": "intermediate",
        },
        {
            "text": "The magnetometer freezes.  What is the smallest response that keeps nadir pointing?",
            "options": [
                "A) Go SAFE",
                "B) Mark it failed and use the onboard field model at the GNSS position instead",
                "C) Turn off the magnetorquers",
                "D) Ignore it",
            ],
            "answer": 1,
            "explanation": ("The field model predicts B from position, well enough for momentum dumping and as a "
                            "reference vector.  Respond at the lowest level that works: substitute, degrade, "
                            "then SAFE."),
            "difficulty": "beginner",
        },
    ],
    "operations": [
        {
            "text": "Why are commands time-tagged instead of executed on receipt?",
            "options": [
                "A) To save power",
                "B) The ground is in contact only minutes per orbit; most actions are needed when no station "
                "can see the spacecraft",
                "C) Radios are slow",
                "D) To encrypt them",
            ],
            "answer": 1,
            "explanation": ("An image over a farm field happens where the spacecraft is, not where the station "
                            "is.  The command is sent in contact and runs later from the queue."),
            "difficulty": "beginner",
        },
        {
            "text": "A command was accepted at receipt.  Why check it again at execution?",
            "options": [
                "A) In case the uplink corrupted it",
                "B) The state may have changed: a fault, low battery, or a lost star tracker since the "
                "contact",
                "C) The queue might reorder it",
                "D) It is not checked again",
            ],
            "answer": 1,
            "explanation": ("Receipt checks catch format and range errors while the ground can still see the "
                            "reply.  Execution checks protect the spacecraft in the state it is actually in."),
            "difficulty": "beginner",
        },
        {
            "text": ("The onboard off-nadir limit is 12°, but the planner accepts targets only within 10°.  "
                     "Why?"),
            "options": [
                "A) A planning margin: ground and spacecraft predict the orbit differently, and a plan legal "
                "by 0.1° would sometimes be refused",
                "B) The imager is only 10° wide",
                "C) The slew rate limit",
                "D) It is a bug",
            ],
            "answer": 0,
            "explanation": ("Every planning limit sits inside the onboard limit, so prediction error cannot turn a "
                            "good plan into a refused command."),
            "difficulty": "intermediate",
        },
        {
            "text": ("Sun pointing: 28 W in for 59.6 min of a 94.6 min orbit; loads 9 W all orbit.  What is the "
                     "net energy per orbit?"),
            "options": ["A) −14 Wh", "B) +13.6 Wh", "C) +27.8 Wh", "D) +3 Wh"],
            "answer": 1,
            "explanation": ("In: 28 × 59.6/60 = 27.8 Wh.  Out: 9 × 94.6/60 = 14.2 Wh.  Net: +13.6 Wh, about 18% "
                            "of a 77 Wh battery."),
            "difficulty": "intermediate",
        },
    ],
}
