"""
Education topics for Phase 2: the MEKF, observability and ground calibration.
Same shape as content.TOPICS (merged into it there).

The numbers were measured on this simulator (seed 0, Standard fidelity): the
outage scenarios, the RefSat-6 hold (verification.py ADCS-003, SIM-003) and the
calibration pass (ADCS-011, ADCS-012).
"""

ESTIMATION_TOPICS = {
    "kalman_filtering": {
        "title": "Kalman Filtering on Rotations: the MEKF",
        "icon": "🧮",
        "sections": [
            {
                "heading": "Predict, then correct",
                "body": (
                    "A Kalman filter keeps two things: a best estimate and how uncertain it is (the "
                    "covariance P).  Every step it predicts: it moves the estimate forward with a model "
                    "(here, the gyro says how far the bus turned) and grows P by the model's noise.  "
                    "When a measurement arrives it corrects: it moves the estimate toward the "
                    "measurement by the gain K, and shrinks P.\n\n"
                    "In one dimension the gain is K = P / (P + R), with R the measurement's variance.  "
                    "An uncertain estimate (large P) listens to the measurement; a noisy measurement "
                    "(large R) is mostly ignored.  The filter is therefore only as good as its P, Q and "
                    "R: they decide how each sensor is weighted."
                ),
                "key_points": [
                    "Predict with the model, correct with measurements, weighted by uncertainty.",
                    "K = P / (P + R): trust whichever is more certain.",
                    "Wrong noise numbers mean wrong weights, even with perfect equations.",
                ],
            },
            {
                "heading": "Why 'multiplicative'",
                "body": (
                    "A quaternion has four numbers but only three degrees of freedom, because it must "
                    "keep unit length.  A filter that adds corrections to its four numbers breaks that "
                    "constraint, and its 4×4 covariance is singular.\n\n"
                    "The MEKF keeps the quaternion q̂ as a reference and estimates only a small rotation "
                    "error δθ (three numbers, body axes) on top of it: q_true = q̂ ⊗ δq(δθ).  The "
                    "error state is x = [δθ, δb], attitude error and gyro-bias error, and P is 6×6.  "
                    "After each correction, δθ is folded into q̂ by quaternion multiplication, hence "
                    "the name, and reset to zero.  So δθ stays small, and the linearization that makes "
                    "the filter work stays accurate."
                ),
                "key_points": [
                    "Estimate a 3-number rotation error, not the 4-number quaternion.",
                    "Corrections are applied by multiplication, then the error resets to zero.",
                    "State: attitude error (3) + gyro bias error (3) → 6×6 covariance.",
                ],
            },
            {
                "heading": "The filter in this simulator",
                "body": (
                    "Propagation (mekf.py), with ω̂ = ω_gyro − b̂:\n"
                    "  q̂ ← q̂ ⊗ exp(ω̂ dt)\n"
                    "  δθ̇ = −ω̂ × δθ − δb − noise,    δḃ = noise\n\n"
                    "The process noise Q comes from the IMU datasheet.  The flight software reads one "
                    "gyro sample per step, and a 10 Hz sample's noise is ARW·√10, so over a 1 s step the "
                    "attitude error grows by ARW·√10·dt.  The filter is told exactly that.  Real IMUs "
                    "output integrated delta-angles instead, which removes this penalty.  The bias "
                    "random walk comes from the bias instability and its correlation time.\n\n"
                    "Updates:\n"
                    "  • Star tracker: residual 2·vec(q̂⁻¹ ⊗ q_meas), H = [I 0].  R is anisotropic: 3″ "
                    "across the boresight, 20″ about it.\n"
                    "  • Sun sensor, magnetometer: a unit vector known in ECI.  Predicted b̂ = A(q̂)ᵀ r, "
                    "residual b_meas − b̂, H = [[b̂×] 0].\n"
                    "Covariance updates use the Joseph form, which stays symmetric and positive definite "
                    "despite rounding."
                ),
                "key_points": [
                    "Q from the gyro datasheet, R from each sensor's datasheet.",
                    "A vector measurement's H is [b̂×]: it constrains only two axes.",
                    "The bias is a state: the filter learns it while an attitude sensor sees.",
                ],
            },
            {
                "heading": "What it buys",
                "body": (
                    "'Star tracker outages (dead reckoning)' and 'Star tracker outages with an MEKF' use "
                    "the same sensors, gyro and star tracker, and one 49-minute outage:\n\n"
                    "  Raw gyro, dead reckoning:     77° (3σ)    the 0.1 °/s turn-on bias × time\n"
                    "  MEKF, same sensors:           3.6° (3σ)   bias learned to 0.001 °/s in 50 s\n"
                    "  MEKF + sun + magnetometer:    0.34° (3σ)\n\n"
                    "With the bias removed, what remains over a long outage is bias instability: the "
                    "bias keeps wandering (2.3 °/hr) after the last star fix, about 1.9° in 49 minutes.  "
                    "No filter can predict that, which is why outages must be short or bridged by other "
                    "sensors.\n\n"
                    "On the RefSat-6 hold (ADCS-003) the MEKF knows the attitude to 0.013° (3σ) while "
                    "the star tracker sees stars, which meets the 0.015° budget, and to about 0.17° "
                    "on sun and magnetometer alone."
                ),
                "key_points": [
                    "Estimating the bias turned 77° into 3.6° on the same sensors.",
                    "Long outages are limited by bias instability, which nothing can predict.",
                    "More sensors in the filter: 0.34°.",
                ],
            },
            {
                "heading": "Is the filter honest?  NEES and NIS",
                "body": (
                    "A filter reports how wrong it thinks it is.  NEES = eᵀ P⁻¹ e, with e the TRUE error, "
                    "tests that claim.  Only a simulation knows e.  If P is right, NEES averages its "
                    "degrees of freedom (3 for attitude), and 95% of samples fall between 0.22 and "
                    "9.35.  NIS does the same for measurement residuals and needs no truth, so it can "
                    "be monitored in flight.\n\n"
                    "On the RefSat-6 hold: mean NEES 2.7 for 3 dof, 95% of samples in the band, so the "
                    "filter is consistent (SIM-003).  With the process noise scaled by 0.1 the mean "
                    "NEES is 99: overconfident.  The filter believes its gyro propagation, rejects "
                    "corrections, and while the star tracker sees it is 3× less accurate (0.041° against "
                    "0.013°) while claiming to be better.\n\n"
                    "Tuning lesson.  The onboard field model's error measures 0.08° per axis, but "
                    "tuning the magnetometer at 0.2° made knowledge worse (0.24° against 0.16°).  "
                    "The model error changes over minutes, not per sample, so at 1 Hz a white-noise "
                    "filter counts it thousands of times.  Errors correlated in time must be inflated, "
                    "here to 0.5°, or modeled as extra states."
                ),
                "key_points": [
                    "NEES ≈ dof: honest.  ≫ dof: overconfident.  ≪ dof: underconfident.",
                    "NIS needs no truth: flight software can watch it.",
                    "Time-correlated errors must be inflated or estimated, not treated as white.",
                ],
            },
        ],
        "worked_example": (
            "One-axis Kalman update.\n\n"
            "Prior: attitude error 1σ = 0.10° (P = 0.01 deg²).  Star tracker: 1σ = 0.01° (R = 1e-4 deg²).\n"
            "  K = P / (P + R) = 0.01 / 0.0101 = 0.990\n"
            "  New P = (1 − K) P = 0.0099 × 0.01 = 9.9e-5 deg²  → 1σ = 0.00995°\n\n"
            "Same prior, sun sensor 1σ = 0.10° (R = 0.01 deg²):\n"
            "  K = 0.5,  new 1σ = 0.071°\n\n"
            "The precise sensor almost replaces the estimate.  An equally uncertain one is "
            "averaged in, cutting the error by √2."
        ),
    },

    "observability": {
        "title": "Observability: What the Sensors Can and Cannot Tell You",
        "icon": "👁",
        "sections": [
            {
                "heading": "Observable means the data pins it down",
                "body": (
                    "A quantity is observable if the measurements, over time, determine it uniquely.  "
                    "If two different states would produce identical measurements, no estimator, "
                    "however clever, can tell them apart.  Before designing a filter or a calibration, "
                    "ask what the sensors can see."
                ),
                "key_points": [
                    "Unobservable states cannot be estimated by any algorithm.",
                    "Check observability before tuning: tuning cannot fix it.",
                ],
            },
            {
                "heading": "Attitude from vectors",
                "body": (
                    "One measured direction (the Sun, or the field) fixes two of the three attitude "
                    "axes.  Rotating the bus about that direction leaves the measurement unchanged.  "
                    "In the MEKF this shows in H = [b̂×]: it has no component along b̂.  Two "
                    "non-parallel directions fix all three, which is why TRIAD and QUEST need both "
                    "the Sun and the field at once.\n\n"
                    "Over time, one sensor can be enough.  Along an orbit the geomagnetic field "
                    "turns in inertial space by roughly twice the orbit rate, so a magnetometer alone, "
                    "with a gyro bridging the gap, eventually sees the field from different "
                    "directions.  The MEKF uses this in eclipse ('MEKF: magnetometer only'): each "
                    "sample corrects two axes, and different samples correct different pairs."
                ),
                "key_points": [
                    "One vector: two axes.  Two non-parallel vectors: full attitude.",
                    "A changing vector can make the third axis observable over time.",
                ],
            },
            {
                "heading": "Gyro bias needs an attitude reference",
                "body": (
                    "A gyro alone cannot see its own bias: a 0.1 °/s bias looks exactly like a 0.1 °/s "
                    "rotation.  Only an independent attitude measurement can reveal the difference, "
                    "because the bus did not turn as far as the gyro claimed.  This is why the MEKF "
                    "learns the bias while the star tracker sees stars, and why dead reckoning, which "
                    "has no reference, never can."
                ),
                "key_points": [
                    "Bias and rotation are indistinguishable to the gyro itself.",
                    "An attitude sensor makes the bias observable.",
                ],
            },
            {
                "heading": "Calibration needs excitation",
                "body": (
                    "To calibrate a gyro against a star tracker, the fit must separate a scale-factor "
                    "error (proportional to the rate) from the bias (constant).  If the rate barely "
                    "changes, the two look the same.\n\n"
                    "Measured here.  A slow free tumble (0.7 °/s, below the star tracker's limit) "
                    "changes its rates over tens of minutes, about as slowly as the gyro bias drifts.  "
                    "The fit's worst scale and alignment error was 0.9%, as large as the error being "
                    "calibrated.  Fitting a separate bias per window made it worse (8% for 120 s "
                    "windows), because inside a window the rate was nearly constant.  A calibration "
                    "maneuver that swings the rates sinusoidally about all three axes in 2–4 minutes "
                    "brought it to 0.09%.\n\n"
                    "Some things are never observable.  The ellipsoid fit of a magnetometer uses only "
                    "|B|, so it cannot see a rotation of the sensor axes.  And only the RELATIVE "
                    "alignment of two sensors can be measured.  The body frame itself is a convention, "
                    "usually defined by the star tracker or the payload."
                ),
                "key_points": [
                    "Scale factor vs bias: separable only if the rate varies.",
                    "Design the maneuver for the calibration, not the calibration for the data.",
                    "Only relative alignments are observable; the body frame is a definition.",
                ],
            },
        ],
        "worked_example": (
            "Can the sun sensor alone give roll about the Sun line?\n\n"
            "Sun along body +Y: b̂ = [0, 1, 0].  H_attitude = [b̂×] =\n"
            "  [ 0  0  1]\n"
            "  [ 0  0  0]\n"
            "  [-1  0  0]\n"
            "The middle column is zero: the measurement does not depend on δθ_y, rotation "
            "about the Sun line.  Rank 2: two axes observable, one not.  Add the field "
            "direction (not parallel to the Sun) and the stacked H has rank 3."
        ),
    },

    "ground_calibration": {
        "title": "Ground Calibration: Fixing the Errors That Don't Change",
        "icon": "🛠",
        "sections": [
            {
                "heading": "Calibrate on the ground, estimate onboard",
                "body": (
                    "Sensor errors split by how fast they change.\n\n"
                    "  Stable for months: magnetometer hard and soft iron, gyro scale factor and axis "
                    "alignment, sensor-to-sensor alignment.  Calibrate on the ground.\n"
                    "  New every power cycle, or drifting: gyro turn-on bias and bias instability.  "
                    "Estimate onboard (the MEKF).\n\n"
                    "Ground calibration can use hours of telemetry, a careful batch fit, models too "
                    "large for the flight computer (full IGRF), and a person to check the result "
                    "before the new numbers are uploaded.  An onboard estimator would have to add "
                    "every calibration parameter as a state, making it larger, slower and harder to "
                    "verify, for errors that hardly change."
                ),
                "key_points": [
                    "Stable errors → ground calibration.  Changing errors → onboard estimation.",
                    "The ground has more data, bigger models and a human in the loop.",
                ],
            },
            {
                "heading": "Magnetometer: two steps",
                "body": (
                    "The sensor reads B_meas = A·B + b + noise.  Turning the bus through many attitudes "
                    "traces an ellipsoid where a sphere should be.\n\n"
                    "Step 1, ellipsoid fit, attitude-independent (ground/magnetometer.py).  IGRF gives "
                    "|B| at each position, whatever the attitude.  The equation |B|² = "
                    "(B_meas − b)ᵀ M (B_meas − b) is linear in 10 numbers, so one least-squares solve "
                    "gives the hard iron b and the symmetric part of the correction.  Only the "
                    "magnetometer and the orbit are needed.\n\n"
                    "Step 2, alignment.  With the star tracker's attitude, the reference field is known "
                    "in body axes.  The rotation left over is Wahba's problem, solved with an SVD.\n\n"
                    "On the calibration pass of flight unit 7 (3000 nT hard iron, 2% soft iron, 1° "
                    "misalignment): about 3400–4200 nT of error before, 61 nT (3σ) after on the worst "
                    "of 8 noise draws, graded on samples the fit never saw.  ADCS-011 asks for 300 nT."
                ),
                "key_points": [
                    "Step 1 uses only |B| from IGRF: works while tumbling.",
                    "Step 2 needs an attitude reference to find the rotation.",
                    "About 3400 nT → 61 nT (worst of 8 draws) on held-out data.",
                ],
            },
            {
                "heading": "Gyro against the star tracker",
                "body": (
                    "Two star-tracker attitudes Δt apart give the rate the bus actually turned at: "
                    "ω ≈ 2·vec(q_k⁻¹ ⊗ q_k+1)/Δt.  The gyro reads K ω + b, which is linear in the 12 "
                    "unknowns of K and b (ground/gyro.py).  K's polar decomposition K = R·P separates "
                    "the gyro-to-tracker alignment R from the scale factors (diagonal of P) and the "
                    "non-orthogonality (the rest of P).\n\n"
                    "On the calibration pass of unit 7 (0.5% scale factor, 0.25° non-orthogonality, "
                    "0.5° mounting): worst element of K wrong by 1.49% before, 0.045% after on the "
                    "worst of 8 noise draws (median 0.035%; ADCS-012 asks for 0.1%).\n\n"
                    "Getting there took three fixes, each found by testing a premise rather than "
                    "tuning:\n"
                    "  • The gyro over a star pair.  The first fit averaged the gyro samples at the "
                    "two ends of each 2 s interval.  The mean of two end points of a curve is not its "
                    "mean: for ω = a·sin(Ωt) it reads low by (ΩΔt)²/12, 0.09% on the 120 s axis, "
                    "and the fit takes that for a scale factor.  Telemetry now carries the gyro "
                    "averaged over each frame (a delta angle / Δt), the true interval mean.\n"
                    "  • Enough samples in that average.  At 1 Hz a 2 s frame holds two samples; the "
                    "pass runs the flight software at 10 Hz, so it holds 20.\n"
                    "  • The same sky every pass.  Tracking rates alone let each run's gyro bias "
                    "turn into attitude drift, so Earth and Sun blocked the star tracker for "
                    "anywhere from 30% to 92% of the pass.  Tracking an attitude profile makes "
                    "every pass see the same sky: about 1,070 star pairs in the fit window every time.\n\n"
                    "The bias drifting during the pass, the first suspect, turned out not to "
                    "matter: removing the true bias exactly changed the error from 0.117% to 0.101%."
                ),
                "key_points": [
                    "Star-tracker attitude differences give the true rate.",
                    "One linear least-squares solve for 12 numbers.",
                    "1.49% → 0.045% (worst of 8) with a designed maneuver and frame-averaged telemetry.",
                    "Average the gyro over exactly the star pair's interval, not its end points.",
                ],
            },
            {
                "heading": "Designing the calibration pass",
                "body": (
                    "The 'Calibration pass' scenario flies the 'Calibration maneuver' law: the wheels "
                    "swing each body rate sinusoidally, 0.5 °/s amplitude, with periods of 120, 164 "
                    "and 217 s.  The periods share no common multiple, so the rate vector sweeps many "
                    "directions, and they are shorter than the bias's 300 s correlation time, so the "
                    "fit can tell rate-proportional errors from bias.  Peak |ω| is 0.93 °/s, below the "
                    "star tracker's 1 °/s limit.  The rods stay off, so the magnetometer sees only "
                    "Earth.\n\n"
                    "The maneuver is an attitude profile: the reference starts at the first attitude "
                    "estimate and is integrated from the commanded rates, and the law adds attitude "
                    "feedback (Kp) to the rate tracking.  The fits are uploaded to the flight "
                    "software's parameter table: see 'Flight Units' for the upload and what it buys."
                ),
                "key_points": [
                    "Excite every axis, faster than the bias drifts, slower than the sensor limits.",
                    "Keep the rods off while calibrating the magnetometer.",
                ],
            },
        ],
        "worked_example": (
            "Why the gyro scale factor matters.\n\n"
            "A 30° slew with a 0.5% scale-factor error:  30° × 0.005 = 0.15° of attitude error,\n"
            "ten times RefSat-6's 0.015° knowledge budget, until the next star-tracker update.\n"
            "Calibrated to 0.045%:  30° × 0.00045 = 0.014°, removed by the next update."
        ),
    },
}
