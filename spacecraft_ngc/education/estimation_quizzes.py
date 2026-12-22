"""Quiz questions for the Phase 2 topics: the MEKF, observability, ground calibration (merged into QUIZZES)."""

ESTIMATION_QUIZZES: dict[str, list[dict]] = {
    "kalman_filtering": [
        {
            "text": "Why does the MEKF estimate a 3-number rotation error instead of the 4 quaternion numbers?",
            "options": [
                "A) Three numbers are faster to compute",
                "B) A quaternion has only 3 degrees of freedom; adding corrections to all 4 breaks its unit "
                "norm and makes the covariance singular",
                "C) The star tracker outputs only 3 numbers",
                "D) Euler angles are more accurate",
            ],
            "answer": 1,
            "explanation": ("The unit-norm constraint leaves 3 degrees of freedom.  The MEKF estimates δθ, folds "
                            "it into q̂ by multiplication and resets it, so the quaternion stays a unit "
                            "quaternion and the 6×6 covariance stays full rank."),
            "difficulty": "intermediate",
        },
        {
            "text": ("A filter's mean attitude NEES over a run is 99 for 3 degrees of freedom.  What does that "
                     "mean?"),
            "options": [
                "A) The filter is 33× more accurate than it claims",
                "B) The filter is overconfident: its covariance is far smaller than its real error",
                "C) The filter is consistent",
                "D) The star tracker is broken",
            ],
            "answer": 1,
            "explanation": ("NEES = eᵀP⁻¹e averages the degrees of freedom when P is right.  99 ≫ 3 means P is "
                            "too small.  In this simulator it is caused by scaling the process noise by 0.1: "
                            "the filter trusts its gyro propagation and under-weights corrections."),
            "difficulty": "intermediate",
        },
        {
            "text": ("The onboard field model's error is 0.08° per axis, yet the MEKF does best with the "
                     "magnetometer tuned at 0.5°.  Why?"),
            "options": [
                "A) The magnetometer datasheet is wrong",
                "B) The model error is correlated over minutes; at 1 Hz a white-noise filter would count "
                "it thousands of times and over-trust it",
                "C) Larger noise always improves Kalman filters",
                "D) The sun sensor needs a larger share",
            ],
            "answer": 1,
            "explanation": ("A Kalman filter assumes each measurement's error is independent.  A slowly varying "
                            "error repeated every second is not, so its variance must be inflated, or the "
                            "error modeled as a state.  Measured: 0.2° gave 0.24° knowledge, 0.5° gave 0.16°."),
            "difficulty": "advanced",
        },
    ],
    "observability": [
        {
            "text": "The MEKF gets only sun-sensor updates for a while.  Which attitude error can it NOT correct?",
            "options": [
                "A) Rotation about the Sun direction",
                "B) Rotation perpendicular to the Sun direction",
                "C) None: the sun sensor gives full attitude",
                "D) The gyro bias only",
            ],
            "answer": 0,
            "explanation": ("H = [b̂×] has no component along b̂.  Rotating about the Sun line leaves the measured "
                            "Sun direction unchanged, so that axis is unobservable to it."),
            "difficulty": "beginner",
        },
        {
            "text": "Why can't dead reckoning on a gyro ever learn the gyro's bias?",
            "options": [
                "A) The gyro is too noisy",
                "B) Without an independent attitude measurement, a bias looks exactly like a real rotation",
                "C) The bias changes too fast",
                "D) Dead reckoning uses the wrong integration method",
            ],
            "answer": 1,
            "explanation": ("To the gyro, 0.1 °/s of bias and 0.1 °/s of rotation are identical.  Only an attitude "
                            "sensor shows that the bus did not actually turn, making the bias observable."),
            "difficulty": "beginner",
        },
        {
            "text": ("A gyro calibration from a slow free tumble gives scale factors wrong by 0.9%.  What fixes "
                     "it?"),
            "options": [
                "A) More digits in the least-squares solver",
                "B) A maneuver that varies the rates about every axis faster than the bias drifts",
                "C) Fitting a separate bias every 30 s",
                "D) Turning off the star tracker",
            ],
            "answer": 1,
            "explanation": ("Scale factor and bias are separable only if the rate varies while the bias does "
                            "not.  Shorter bias windows made it worse here, because the rate was nearly "
                            "constant inside each window.  The sinusoidal maneuver reached 0.09%."),
            "difficulty": "intermediate",
        },
    ],
    "ground_calibration": [
        {
            "text": "Which error should be estimated onboard rather than calibrated on the ground?",
            "options": [
                "A) Magnetometer hard iron",
                "B) Gyro scale factor",
                "C) Gyro turn-on bias",
                "D) Star tracker to IMU alignment",
            ],
            "answer": 2,
            "explanation": ("The turn-on bias changes every power cycle, so a ground value is stale after the next "
                            "reboot.  The others are stable for months: calibrate them once and upload."),
            "difficulty": "beginner",
        },
        {
            "text": "What can the attitude-independent ellipsoid fit (step 1) NOT determine?",
            "options": [
                "A) The hard-iron offset",
                "B) The soft-iron distortion",
                "C) A rotation of the sensor axes",
                "D) The gain of each axis",
            ],
            "answer": 2,
            "explanation": ("Step 1 matches only |B| to IGRF, and rotating a vector does not change its length.  "
                            "Step 2 uses the star tracker's attitude to find the rotation."),
            "difficulty": "intermediate",
        },
        {
            "text": "Why keep the magnetorquer rods off during a magnetometer calibration pass?",
            "options": [
                "A) To save power",
                "B) The rods' own field would be fitted as if it were part of the sensor error",
                "C) The star tracker needs it",
                "D) Rods cannot be used with wheels",
            ],
            "answer": 1,
            "explanation": ("An energized rod 10 cm away adds tens of µT, varying with the command.  The fit "
                            "assumes the only error is fixed (A, b), so the rod field would corrupt it."),
            "difficulty": "beginner",
        },
    ],
}
