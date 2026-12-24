"""Quiz questions for flight units and calibration upload, campaigns, ensemble NEES and the tip-off MC."""

CAMPAIGN_QUIZZES: dict[str, list[dict]] = {
    "flight_units": [
        {
            "text": "Which of these errors should be calibrated on the ground and uploaded, rather than estimated on board?",
            "options": ["A) Gyro turn-on bias", "B) Magnetometer hard iron", "C) Gyro angle random walk",
                        "D) Star-tracker noise"],
            "answer": 1,
            "explanation": ("Hard iron is fixed by the spacecraft's magnetic materials and stays for years: fit it once, "
                            "upload it.  The turn-on bias changes every power cycle, so the MEKF estimates it; noise "
                            "cannot be calibrated at all."),
            "difficulty": "beginner",
        },
        {
            "text": "Why does the parameter table carry T − I instead of the correction matrix T itself?",
            "options": [
                "A) It takes fewer bytes",
                "B) Every field defaults to zero; with T − I a table without a calibration means 'no correction' "
                "instead of multiplying every reading by zero",
                "C) The flight code cannot store an identity matrix",
                "D) It makes the matrix easier to invert",
            ],
            "answer": 1,
            "explanation": ("A parameter table is safe when its all-zero default is harmless.  Zero T would zero the "
                            "magnetometer; zero (T − I) leaves it untouched."),
            "difficulty": "intermediate",
        },
        {
            "text": "The gyro reads K ω.  Who should compute C = K⁻¹, and why?",
            "options": [
                "A) The flight software, so the table stays small",
                "B) The ground: inversion can fail and costs time, and on the ground a person can check it before upload",
                "C) Either; it makes no difference",
                "D) Nobody: the MEKF estimates C",
            ],
            "answer": 1,
            "explanation": ("Keep hard or fallible math on the ground.  The flight code does one multiply per reading "
                            "and checks at init that the table is finite and invertible."),
            "difficulty": "intermediate",
        },
        {
            "text": "Why does FDIR check the raw sensor readings rather than the calibrated ones?",
            "options": [
                "A) Raw readings are less noisy",
                "B) So that a wrong calibration table cannot hide a sensor fault or create a false one",
                "C) Calibration is too slow to apply before FDIR",
                "D) FDIR does not use sensor data",
            ],
            "answer": 1,
            "explanation": ("Fault detection should depend on as little uploaded state as possible.  A bad table is a "
                            "ground error; it must not disable the protection that would catch a hardware failure."),
            "difficulty": "advanced",
        },
        {
            "text": ("Unit 7's calibration is uploaded, then the spare (unit 8) flies instead.  With the star tracker lost, "
                     "what happens to attitude knowledge?"),
            "options": [
                "A) It is as good as on unit 7",
                "B) It is as good as with no calibration",
                "C) It is worse than with no calibration: the table corrects errors unit 8 does not have",
                "D) The MEKF removes the difference",
            ],
            "answer": 2,
            "explanation": ("A calibration describes one unit.  On another unit it removes errors that are not there and "
                            "leaves the real ones: ADCS-016's check measures this case."),
            "difficulty": "intermediate",
        },
        {
            "text": ("A gyro calibration uses the average of the two gyro samples at the ends of each 2 s telemetry frame. "
                     "The bus rate is a sinusoid with a 120 s period.  What does the fit see?"),
            "options": [
                "A) Nothing; the end-point average is exact",
                "B) A scale factor low by about (ωΔt)²/12 ≈ 0.09%, because the chord of a curve is not its mean",
                "C) A larger bias",
                "D) A misalignment of 1°",
            ],
            "answer": 1,
            "explanation": ("For ω = a sin(Ωt), the end-point mean over Δt is lower than the interval mean by (ΩΔt)²/12: "
                            "(2π·2/120)²/12 = 0.091%.  The fit cannot tell this from a scale-factor error, so ADCS-012 "
                            "(0.1%) failed until telemetry carried the gyro averaged over each frame."),
            "difficulty": "advanced",
        },
    ],
    "campaigns": [
        {
            "text": "Why does a Monte Carlo of a pure-Python simulation use processes rather than threads?",
            "options": [
                "A) Threads cannot share numpy arrays",
                "B) The global interpreter lock lets only one thread run Python code at a time",
                "C) Processes start faster",
                "D) Threads are not available on Windows",
            ],
            "answer": 1,
            "explanation": ("With the GIL, threads interleave rather than run Python in parallel.  Each process has its "
                            "own interpreter, so N processes do N runs at once."),
            "difficulty": "beginner",
        },
        {
            "text": "A campaign's worker returns a compact record instead of the full SimResult.  Why?",
            "options": [
                "A) SimResult cannot be pickled",
                "B) Everything a worker returns is pickled and copied between processes; a few series cost far less",
                "C) The full result would change the answer",
                "D) To hide data from the user",
            ],
            "answer": 1,
            "explanation": "Process boundaries cost a serialize-copy-deserialize.  Send only what the campaign uses.",
            "difficulty": "intermediate",
        },
        {
            "text": "How does SeedSequence.spawn make a campaign repeatable?",
            "options": [
                "A) Each child seed depends only on the campaign seed and its index, not on which worker runs it or when",
                "B) It runs every simulation in the same process",
                "C) It saves every random number to disk",
                "D) It uses the system clock",
            ],
            "answer": 0,
            "explanation": ("Run i always gets child i.  The order of completion and the number of workers cannot change "
                            "any run, and adding runs keeps the earlier ones."),
            "difficulty": "intermediate",
        },
        {
            "text": ("Each of 19 worker processes starts numpy, whose BLAS library starts 20 threads.  The matrices are 6×6. "
                     "What is the fix?"),
            "options": [
                "A) Use more workers",
                "B) Start the workers with OPENBLAS_NUM_THREADS=1: threads cannot help 6×6 matrices, and 380 threads "
                "compete for 20 cores",
                "C) Use threads instead of processes",
                "D) Use larger matrices",
            ],
            "answer": 1,
            "explanation": ("Oversubscription costs switching and cache misses.  The setting must be in the environment "
                            "before numpy loads in the worker."),
            "difficulty": "advanced",
        },
        {
            "text": ("Twenty independent runs of a consistent filter.  Across them, what is the distribution of "
                     "20 × (the mean attitude NEES at one instant)?"),
            "options": ["A) χ²(3)", "B) χ²(20)", "C) χ²(60)", "D) Gaussian with variance 3"],
            "answer": 2,
            "explanation": ("The sum of 20 independent χ²(3) variables is χ²(60).  Divided by 20, its 95% band is "
                            "2.02 to 4.16, much tighter than one run's 0.22 to 9.35."),
            "difficulty": "advanced",
        },
    ],
    "tipoff_monte_carlo": [
        {
            "text": "Why fly a tip-off Monte Carlo when the 5 °/s-per-axis case already passed?",
            "options": [
                "A) To make the plots smoother",
                "B) The lowest charge depends on rate direction, attitude and eclipse timing together; one case "
                "cannot show the margin",
                "C) Requirements must always be checked twice",
                "D) Monte Carlo is faster than one run",
            ],
            "answer": 1,
            "explanation": ("The worst case is not obviously the largest tip-off.  A distribution over every "
                            "uncontrolled input gives the margin, and its worst run shows where it is thinnest."),
            "difficulty": "beginner",
        },
        {
            "text": "Which statistic of the tip-off campaign speaks to the battery margin?",
            "options": [
                "A) The mean final charge",
                "B) The lowest charge in each run, and the worst and 5th percentile of those",
                "C) The median detumble time",
                "D) The number of mode changes",
            ],
            "answer": 1,
            "explanation": "Margin is about the bad tail: the worst run and a low percentile of the per-run minimum.",
            "difficulty": "intermediate",
        },
        {
            "text": ("Each tip-off rate axis is drawn uniformly in ±5 °/s.  How often does a random draw land within "
                     "0.5 °/s of the limit on all three axes at once?"),
            "options": [
                "A) About 1 run in 10",
                "B) About 1 run in 30",
                "C) About 1 run in 1,000",
                "D) Never: uniform draws cannot reach the limit",
            ],
            "answer": 2,
            "explanation": ("Within 0.5 °/s of ±5 is 2 × 0.5 = 1 °/s of the 10 °/s range, so 0.1 per axis and "
                            "0.1³ = 0.001 for all three.  Random runs almost never test the corners of the box, "
                            "so the campaign flies the 8 corners as well.  On RefSat-6 a corner gave the lowest "
                            "charge, 0.288, below every one of the 19 random runs (lowest 0.342)."),
            "difficulty": "intermediate",
        },
        {
            "text": ("The tip-off campaign's lowest charge is 0.288 against a 0.25 safe-mode trip.  What does that "
                     "0.04 margin rest on most?"),
            "options": [
                "A) The star tracker's accuracy",
                "B) The assumed 0.6 charge at separation",
                "C) The number of Monte Carlo runs",
                "D) The flight-software rate",
            ],
            "answer": 1,
            "explanation": ("Every run starts at the assumed 0.6 charge and then spends most of an orbit detumbling "
                            "and acquiring the Sun.  A pack delivered at 0.5 would trip safe mode in the worst "
                            "case.  A design review would ask for that assumption to become a launch "
                            "requirement: the minimum charge at separation."),
            "difficulty": "advanced",
        },
    ],
}
