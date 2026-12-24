"""
Education topics for Phase 5 step 3: flight units and their calibration, running
campaigns of simulations, filter consistency over an ensemble, and the tip-off Monte Carlo.
Same shape as content.TOPICS (merged into it there).

Numbers are RefSat-6's, from verification.py (ADCS-011, -012, -016, SIM-003) and the
tip-off campaign of analysis/tipoff.py on the flight configuration.
"""

CAMPAIGN_TOPICS = {
    "flight_units": {
        "title": "Flight Units: Errors That Stay, Errors That Change, and the Uploaded Calibration",
        "icon": "🔩",
        "sections": [
            {
                "heading": "Two kinds of sensor error",
                "body": (
                    "Some errors belong to the piece of hardware and stay with it for years: a "
                    "magnetometer's hard and soft iron, a gyro's scale factors and axis "
                    "non-orthogonality, the mounting misalignment of every sensor.  Others change "
                    "every time the unit is switched on (the gyro's turn-on bias) or every sample "
                    "(noise).\n\n"
                    "The simulator keeps them apart with two random streams.  The run's stream "
                    "draws noise, drift and turn-on bias.  The hardware stream draws the fixed "
                    "errors, from SimConfig.hardware_seed and the sensor's name:\n\n"
                    "  default_rng([hardware_seed, crc32(sensor name)])\n\n"
                    "So 'unit 7' has the same misalignments, hard iron and scale factors in every "
                    "run, whatever the noise and whichever other sensors are fitted.  Leave the "
                    "seed empty and each run draws a new unit, as before (Sim Config → Sensors → "
                    "Hardware unit)."
                ),
                "key_points": [
                    "Fixed errors belong to a unit; noise and turn-on bias belong to a run.",
                    "A hardware seed names the unit; its fixed errors repeat exactly.",
                    "Separate random streams keep one kind of draw from shifting the other.",
                ],
            },
            {
                "heading": "Fit on the ground, apply on board",
                "body": (
                    "Ground calibration (ground/magnetometer.py, ground/gyro.py) fits the fixed "
                    "errors from telemetry.  Uploading the result closes the loop: the parameter "
                    "table FswParams carries three corrections, and the flight software applies "
                    "them to every reading before the estimator and the control laws see it:\n\n"
                    "  magnetometer   B = (I + ΔT)(B_meas − b)\n"
                    "  gyro           ω = (I + ΔC) ω_meas,     I + ΔC = K⁻¹\n\n"
                    "Three design choices, each a flight-software convention:\n"
                    "  • The table holds ΔT = T − I and ΔC = C − I, not T and C.  Every field of a "
                    "parameter table defaults to zero, so a table with no calibration in it means "
                    "'no correction'.  Storing T itself would make the default multiply every "
                    "reading by zero.\n"
                    "  • The ground inverts K, not the flight code.  An inverse on board costs time "
                    "and can fail; on the ground it is checked by a person before upload.\n"
                    "  • Init refuses a table that is not finite or would make a sensor "
                    "non-invertible (InitStatus BAD_CALIBRATION), in Python and C++ alike.\n\n"
                    "FDIR reads the raw readings, not the corrected ones: a wrong table must not "
                    "hide a sensor fault, or invent one."
                ),
                "key_points": [
                    "Parameter tables: an all-zero default must be the safe one.",
                    "Do the hard math (inversion) on the ground; apply a multiply on board.",
                    "Validate an upload at init; keep fault detection on raw data.",
                ],
            },
            {
                "heading": "What the calibration buys, and whose it is",
                "body": (
                    "ADCS-016 asks for 2° attitude knowledge (3σ) with the star tracker lost: sun "
                    "sensor, magnetometer and gyro only.  On unit 7, the MEKF with that suite "
                    "knows the attitude to:\n\n"
                    "  calibration uploaded           0.82°\n"
                    "  no calibration                 12.6°\n"
                    "  unit 7's calibration on unit 8 22.1°\n\n"
                    "Uncalibrated, 3000 nT of hard iron against a 20–50 µT field is a several-"
                    "degree error in the measured field direction.  The last line is the lesson: "
                    "a calibration describes one piece of hardware.  Flying it on a spare, which "
                    "has different errors, is worse than flying none."
                ),
                "key_points": [
                    "The star tracker hides calibration errors; losing it exposes them.",
                    "A calibration describes one unit: swap the unit, redo the calibration.",
                ],
            },
        ],
        "worked_example": (
            "Upload a calibration in the GUI.\n\n"
            "1. Scenarios → 'Calibration pass: maneuver for ground calibration' (unit 7, 10 Hz).\n"
            "   Run it, then open the Calibration page: the fits and their residuals.\n"
            "2. Press '⇧ Upload calibration to flight software'.  The Sensors tab shows the table\n"
            "   is loaded and which pass it came from.\n"
            "3. Scenarios → 'RefSat-6: star-tracker outage on unit 7 (ADCS-016)'.  The calibration\n"
            "   is kept.  Run it: Sensors & Estimation shows knowledge without the star tracker.\n"
            "4. Change Hardware unit to 8 and run again: the same table, the wrong unit."
        ),
    },

    "campaigns": {
        "title": "Running Campaigns: Processes, Seeds and Ensemble Statistics",
        "icon": "🧮",
        "sections": [
            {
                "heading": "Processes, not threads",
                "body": (
                    "A campaign is many independent runs.  Python's global interpreter lock (GIL) "
                    "lets one thread run Python code at a time, so threads give no speedup on a "
                    "pure-Python simulation.  Separate processes each have their own interpreter "
                    "and run in parallel (analysis/campaign.py, ProcessPoolExecutor).\n\n"
                    "Processes cost something:\n"
                    "  • Each one starts by importing the package (about a second).\n"
                    "  • Arguments and results cross between processes by pickling.  A worker "
                    "returns a compact RunRecord (a few time series and the metrics), not a whole "
                    "SimResult with its sensor histories.\n"
                    "  • The function a worker runs must be importable: defined at module level, "
                    "not a lambda.\n"
                    "  • On Windows a new process re-imports the main script, so it must guard its "
                    "entry point with `if __name__ == '__main__':`.\n\n"
                    "Libraries can start threads of their own.  numpy's OpenBLAS starts one per "
                    "core in every process; 19 workers × 20 threads fight for 20 cores.  The "
                    "matrices here are 6×6 at most, too small for threads to help, so workers are "
                    "started with OPENBLAS_NUM_THREADS=1.  It must be in the environment before the "
                    "worker imports numpy, which happens before any of our code runs there.\n\n"
                    "Expect less than one core's speed per worker on a laptop.  With every core "
                    "busy the chip lowers its clock, efficiency cores are slower than performance "
                    "cores, and two threads on one core share it.  Measure the speedup on the "
                    "machine that will run the campaign, on mains power."
                ),
                "key_points": [
                    "The GIL: threads don't speed up Python code; processes do.",
                    "Send little across the process boundary.",
                    "One BLAS thread per worker when the workers already fill the cores.",
                ],
            },
            {
                "heading": "Seeds: a campaign you can repeat",
                "body": (
                    "Every run needs its own random stream, and the campaign must give the same "
                    "answer when run again: on another day, with another number of workers, with "
                    "the runs finishing in another order.\n\n"
                    "numpy's SeedSequence does both.  SeedSequence(seed).spawn(n) gives n child "
                    "seeds, statistically independent, and child i depends only on the campaign "
                    "seed and i.  So run i's dispersions and noise are fixed whichever worker runs "
                    "it, and adding runs to a campaign leaves the earlier ones unchanged.  The "
                    "tests check that four workers reproduce one process run for run, bit for bit.\n\n"
                    "Avoid seeding run i with seed + i: two campaigns with seeds 0 and 1 would then "
                    "share 99 of their 100 runs, and look like independent evidence when they are not."
                ),
                "key_points": [
                    "One campaign seed → n independent child streams (SeedSequence.spawn).",
                    "Run i's stream doesn't depend on scheduling or on n.",
                    "Repeatable campaigns turn a surprising run into a bug report.",
                ],
            },
            {
                "heading": "Filter consistency over an ensemble",
                "body": (
                    "NEES (normalized estimation error squared) is ε = eᵀ P⁻¹ e, the attitude error "
                    "measured in units of the filter's own covariance.  If the filter is honest, "
                    "ε is χ² with 3 degrees of freedom: mean 3.\n\n"
                    "From one run, the samples of ε are correlated in time (the error now is "
                    "mostly the error a second ago), so their average converges slowly and its "
                    "band is hard to state.  Across N independent runs, the N values at one "
                    "instant are independent:\n\n"
                    "  N · ε̄(t) ~ χ²(3N)      95% band for ε̄:  χ²(0.025, 3N)/N  to  χ²(0.975, 3N)/N\n\n"
                    "For N = 20 that is 2.02 to 4.16, against 0.22 to 9.35 for one run.  A "
                    "consistent filter keeps ε̄ inside about 95% of the time.  Above the band "
                    "means overconfident (P too small, the filter ignores good measurements); "
                    "below means pessimistic (P too large, the filter throws away information).\n\n"
                    "SIM-003 now uses 20 runs of the nadir hold: ensemble NEES 3.04 "
                    "for 3 degrees of freedom, 95% of samples inside the band.  The Monte "
                    "Carlo analysis draws the same band on Sensors & Estimation."
                ),
                "key_points": [
                    "NEES ~ χ²(3) if the filter's covariance is honest.",
                    "The mean of N runs: N·ε̄ ~ χ²(3N); the band tightens as 1/√N.",
                    "Above the band: overconfident.  Below: pessimistic.",
                ],
            },
        ],
        "worked_example": (
            "The 95% band for the ensemble-average NEES, 3 degrees of freedom.\n\n"
            "   N runs    band for ε̄\n"
            "      1      0.22 – 9.35\n"
            "      5      1.25 – 5.50\n"
            "     20      2.02 – 4.16\n"
            "    100      2.54 – 3.50\n\n"
            "With 20 runs, a filter whose standard deviations are 30% too small (P × 0.49)\n"
            "reads ε̄ ≈ 3/0.7² ≈ 6.1, far above 4.16: caught.  One run's band, up to 9.35,\n"
            "would let it through."
        ),
    },

    "tipoff_monte_carlo": {
        "title": "Tip-off Monte Carlo: How Low Does the Battery Go?",
        "icon": "🛰",
        "sections": [
            {
                "heading": "The question",
                "body": (
                    "After separation the spacecraft tumbles at whatever rate the deployer's "
                    "springs gave it (ADCS-001: up to 5 °/s per axis), in any attitude, at any "
                    "point in the orbit.  The flight software detumbles on the magnetorquers, "
                    "then turns the array to the Sun, with no ground contact (MIS-004).  Until "
                    "the array faces the Sun the battery drains.\n\n"
                    "Phase 4 flew one case: 5 °/s on every axis.  Its lowest charge was 0.271 "
                    "against the 0.25 safe-mode trip.  One case cannot say how much margin there "
                    "is, because the lowest charge depends on things that interact:\n"
                    "  • Detumble removes momentum fastest about the axes the field rotates "
                    "around.  The spin left last decides where the array points.\n"
                    "  • Eclipse timing: deploying just before eclipse gives up to 36 minutes of "
                    "drain with no chance to charge.\n"
                    "  • How far sun-safe must swing the array from where detumble left it."
                ),
                "key_points": [
                    "The battery margin after separation is a distribution, not one number.",
                    "Disperse what you cannot control: rate, attitude, orbit position, unit.",
                ],
            },
            {
                "heading": "The campaign and what it found",
                "body": (
                    "analysis/tipoff.py flies mission phases 1 to 2 from separation for 3 orbits.  "
                    "Each run draws the tip-off rate uniformly in ±5 °/s per axis, a uniformly "
                    "random attitude (a normalized 4-D Gaussian quaternion), a random point in the "
                    "orbit, and a new flight unit.  The battery starts at 0.6.\n\n"
                    "Result, 19 random separations plus the 8 corners, 3 orbits each (ADCS-017):\n\n"
                    "  lowest charge, random draws     0.342   (median 0.458)\n"
                    "  lowest charge, corners          0.288\n"
                    "  safe-mode trip                  0.25    none of 27 tripped\n"
                    "  reached sun-safe                27 of 27, 95th percentile 138 min\n\n"
                    "The worst cases are corners: all three axes at 5 °/s, |ω| = 8.7 °/s, which "
                    "uniform draws in the box almost never produce.  A campaign of random draws alone "
                    "would have reported 0.342 and overstated the margin.  The corners say the margin "
                    "is 0.04 of charge, and that it rests on the 0.6 starting charge, an assumption "
                    "the launch provider's storage and integration timeline must confirm."
                ),
                "key_points": [
                    "Report the worst run and a low percentile, not the mean.",
                    "A trip of safe mode is the design working, but it means no margin there.",
                ],
            },
        ],
        "worked_example": (
            "Why uniform draws miss the corners of a box.\n\n"
            "Draw each axis uniformly in ±5 °/s.  The chance that all three land within 10% of\n"
            "the limit (|ω_i| > 4.5 °/s) is (0.1)³ = 0.001: one run in a thousand.  A 19-run\n"
            "campaign will almost surely never fly a corner.\n\n"
            "Yet a requirement written per axis allows the corner, and the corner is the largest\n"
            "rate: |ω| = 5√3 = 8.7 °/s, against 5 °/s for a single-axis tip-off.  B-dot needs\n"
            "longer to remove it, and the battery drains meanwhile.  So the campaign flies the\n"
            "8 corners as cases of their own: random draws for the spread, corners for the edge."
        ),
    },
}
