"""Quiz questions for push-broom imaging, pointing budgets and geolocation (merged into QUIZZES)."""

IMAGING_QUIZZES: dict[str, list[dict]] = {
    "pushbroom_imaging": [
        {
            "text": "A camera has 5.5 µm pixels and a 580 mm focal length.  What is its GSD from 500 km at nadir?",
            "options": ["A) 0.47 m", "B) 4.74 m", "C) 47 m", "D) 9.48 m"],
            "answer": 1,
            "explanation": "IFOV = 5.5e-6 / 0.58 = 9.48 µrad; GSD = 500e3 × 9.48e-6 = 4.74 m.",
            "difficulty": "beginner",
        },
        {
            "text": "Why does a push-broom imager need TDI (time delay integration)?",
            "options": [
                "A) To widen the swath",
                "B) One line time (under 1 ms) collects too little light; TDI adds the same ground line "
                "from several detector rows",
                "C) To correct the Earth's rotation",
                "D) To compress the data",
            ],
            "answer": 1,
            "explanation": ("Each row sees the ground line for only 0.67 ms.  N stages add N exposures of the "
                            "same line, for N times the signal."),
            "difficulty": "beginner",
        },
        {
            "text": "With 32 TDI stages of 0.67 ms and a 9.48 µrad pixel, what line-of-sight rate error gives "
                    "1/3 pixel of smear?",
            "options": ["A) 0.08 °/s", "B) 0.0084 °/s", "C) 0.00084 °/s", "D) 0.5 °/s"],
            "answer": 1,
            "explanation": ("Integration 21.5 ms; 9.48e-6 / 3 / 0.0215 = 1.47e-4 rad/s = 0.0084 °/s.  This is "
                            "ADCS-015."),
            "difficulty": "intermediate",
        },
        {
            "text": "Off nadir, why does the GSD grow faster across the track than along it?",
            "options": [
                "A) The detector is longer across the track",
                "B) Both grow with slant range, but across the track the ground is also tilted away from "
                "the line of sight, adding 1/cos(incidence)",
                "C) The orbit speed changes",
                "D) It does not; they grow equally",
            ],
            "answer": 1,
            "explanation": ("A roll tilts the ground across the track only.  GSD_along = slant × IFOV; "
                            "GSD_across = slant × IFOV / cos(incidence)."),
            "difficulty": "intermediate",
        },
        {
            "text": "Lowering the off-nadir limit from 30° to 12° (to keep GSD ≤ 5 m) mainly costs what?",
            "options": ["A) Pointing accuracy", "B) Imaging opportunities: 74 windows in two days fall to 33",
                        "C) Battery charge", "D) Nothing"],
            "answer": 1,
            "explanation": "Fewer targets are within reach on each pass: resolution is bought with revisit time.",
            "difficulty": "beginner",
        },
        {
            "text": "Why does TARGET guidance hold a fixed roll from nadir instead of keeping the boresight on "
                    "the target?",
            "options": [
                "A) It uses less power",
                "B) A push-broom image is built by the ground moving across the detector; staring at the "
                "site would image the same line repeatedly",
                "C) The star tracker requires it",
                "D) To avoid the Sun",
            ],
            "answer": 1,
            "explanation": ("The orbit must sweep the detector line over the ground.  The roll puts the strip "
                            "over the site; the site crosses the line near mid-window."),
            "difficulty": "intermediate",
        },
    ],
    "pointing_budget": [
        {
            "text": "In ECSS-E-ST-60-10C terms, what is the relative performance error (RPE)?",
            "options": [
                "A) Estimated attitude minus true attitude",
                "B) The pointing error minus its mean over the window containing it",
                "C) The error between two spacecraft",
                "D) The largest error in an orbit",
            ],
            "answer": 1,
            "explanation": "RPE is how much the pointing wanders within a window; the mean (MPE) is removed.",
            "difficulty": "beginner",
        },
        {
            "text": "APE = control error − knowledge error.  Which part can the controller remove?",
            "options": ["A) Both", "B) The control error only", "C) The knowledge error only", "D) Neither"],
            "answer": 1,
            "explanation": ("The controller drives the estimated attitude to the command.  The difference between "
                            "estimate and truth is invisible to it."),
            "difficulty": "intermediate",
        },
        {
            "text": "Four independent random errors are 0.046°, 0.008°, 0.005° and 0.003° (3σ).  What is the "
                    "total?",
            "options": ["A) 0.062°", "B) 0.047°", "C) 0.046°", "D) 0.016°"],
            "answer": 1,
            "explanation": ("Root sum of squares: √(0.046² + 0.008² + 0.005² + 0.003²) = 0.047°.  The largest "
                            "term dominates; adding them linearly (0.062°) overstates independent errors."),
            "difficulty": "intermediate",
        },
        {
            "text": "When should two errors be added linearly instead of by root sum of squares?",
            "options": [
                "A) Always",
                "B) When they are biases or correlated: they do not average out",
                "C) When they are small",
                "D) Never",
            ],
            "answer": 1,
            "explanation": "RSS assumes independent random terms whose variances add.  Biases add as they are.",
            "difficulty": "intermediate",
        },
        {
            "text": "The flown strip's RPE grows steadily from 2 s to 45 s windows.  What does that say?",
            "options": [
                "A) The error is high-frequency noise",
                "B) The error is slow, here at the loop's ~60 s natural period, so long windows see more of it",
                "C) The estimator diverged",
                "D) The windows are wrongly computed",
            ],
            "answer": 1,
            "explanation": ("Short windows see only fast jitter.  An error that keeps growing with the window has "
                            "a long time scale: 2π/ωn = 63 s for ωn = 0.1 rad/s."),
            "difficulty": "advanced",
        },
        {
            "text": "What is an 'allocation' in a pointing budget?",
            "options": [
                "A) A simulated value",
                "B) A value the design sets aside for an unmodelled error, which another team must meet",
                "C) Spare margin",
                "D) The requirement",
            ],
            "answer": 1,
            "explanation": ("Alignment and thermal distortion are not simulated here, but they are in the budget, "
                            "each a requirement on the team that owns it."),
            "difficulty": "beginner",
        },
    ],
    "geolocation": [
        {
            "text": "Which attitude error matters for geolocation: control or knowledge?",
            "options": ["A) Control", "B) Knowledge", "C) Both equally", "D) Neither"],
            "answer": 1,
            "explanation": ("Each pixel is mapped with the attitude the spacecraft knew it had.  A pointing error "
                            "it knows about moves the image but not its map coordinates."),
            "difficulty": "beginner",
        },
        {
            "text": "An attitude knowledge error of 0.0076° at 509 km slant range moves the ground point by "
                    "about how much?",
            "options": ["A) 6.7 m", "B) 67 m", "C) 670 m", "D) 3.9 km"],
            "answer": 1,
            "explanation": "0.0076° = 1.33e-4 rad; × 509e3 m = 67 m.",
            "difficulty": "beginner",
        },
        {
            "text": "Why does a terrain height error matter more for an off-nadir image?",
            "options": [
                "A) It does not",
                "B) A height error moves the line-of-sight intercept by height × tan(incidence)",
                "C) Off-nadir images have more terrain",
                "D) The GNSS is worse",
            ],
            "answer": 1,
            "explanation": "At nadir the ray is vertical and a wrong height barely moves the intercept.",
            "difficulty": "intermediate",
        },
        {
            "text": "Non-attitude terms total 54 m against a 150 m requirement at 509 km slant range.  What "
                    "knowledge error is left?",
            "options": ["A) 0.0108°", "B) 0.016°", "C) 0.017°", "D) 0.096°"],
            "answer": 1,
            "explanation": ("√(150² − 54²) = 140 m; 140 / 509e3 = 2.75e-4 rad = 0.016°.  ADCS-003 rounds this "
                            "down to 0.015°."),
            "difficulty": "advanced",
        },
    ],
}
