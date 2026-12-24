"""
Education topics for Phase 5 step 2: pointing budgets, push-broom imaging and
geolocation.  Same shape as content.TOPICS (merged into it there).

Numbers are RefSat-6's: the Simera Sense MultiScape100 from catalog.py, the reference
500 km orbit, and the 12° strip flown by verification._imaging_budget (PID, MEKF, 1 Hz).
"""

IMAGING_TOPICS = {
    "pushbroom_imaging": {
        "title": "Push-Broom Imaging: What the Camera Asks of the ADCS",
        "icon": "📷",
        "sections": [
            {
                "heading": "One row of pixels, swept by the orbit",
                "body": (
                    "A push-broom imager has a line of detectors across the ground track, not a "
                    "square frame.  The orbit carries that line over the ground and the camera reads "
                    "it out at a fixed rate; the image is the stack of lines.  The MultiScape100 "
                    "line is 4,096 pixels of 5.5 µm behind a 580 mm telescope.\n\n"
                    "  IFOV  = pixel / focal length = 5.5e-6 / 0.58 = 9.48 µrad\n"
                    "  GSD   = range × IFOV = 500 km × 9.48 µrad = 4.74 m   (datasheet: 4.75 m)\n"
                    "  swath = 4,096 × 4.74 m = 19.4 km\n"
                    "  FOV   = 2·atan(4,096 × 5.5 µm / 2 / 0.58 m) = 2.22°\n\n"
                    "The ground under a 500 km orbit moves at 7.06 km/s, so one 4.74 m line passes "
                    "in 0.67 ms: about 1,490 lines a second.  The camera must keep up, and the "
                    "spacecraft must not add motion of its own."
                ),
                "key_points": [
                    "GSD = range × pixel / focal length: optics and altitude set it, not the ADCS.",
                    "Line time = GSD / ground speed; 0.67 ms here.",
                    "Check a datasheet against itself: GSD, swath and FOV must agree.",
                ],
            },
            {
                "heading": "TDI and smear",
                "body": (
                    "One line time is too short to collect enough light, so the detector has several "
                    "rows, and time delay integration (TDI) adds the charge from the same ground line "
                    "as it passes each row in turn.  32 stages collect 32 times the signal, with "
                    "about √32 = 5.7 times the signal-to-noise ratio of one row for shot noise.\n\n"
                    "The cost: the integration now lasts 32 × 0.67 ms = 21.5 ms.  If the line of "
                    "sight moves during it, the image of a point smears across pixels:\n\n"
                    "  smear = rate error × integration time / IFOV\n\n"
                    "Holding smear under 1/3 pixel needs a rate error below 9.48 µrad / 3 / 21.5 ms "
                    "= 1.47e-4 rad/s, 0.0084 °/s.  ADCS-015 rounds it down to 0.008 °/s.  One flown "
                    "strip measured 0.0048 °/s (0.19 px); eight strips with independent noise, pooled, "
                    "give 0.0073 °/s (0.29 px), the figure ADCS-015 judges.  One strip's 3σ is nearly "
                    "its largest sample, so one strip alone is a poor estimate.\n\n"
                    "TDI also needs the ground to move exactly along the detector columns.  The "
                    "track axis is held along the ground track including Earth's rotation (a yaw of "
                    "about 3.7° at the equator for this orbit); without that yaw, each TDI row would "
                    "see a slightly different patch."
                ),
                "key_points": [
                    "More TDI stages: more signal, longer integration, tighter rate requirement.",
                    "Smear in pixels = rate × integration time / IFOV.",
                    "The rate requirement, not the angle requirement, is often the harder one for imaging.",
                ],
            },
            {
                "heading": "Off-nadir: resolution against revisit",
                "body": (
                    "Rolling the spacecraft reaches targets beside the ground track, but the range "
                    "grows and the ground tilts away from the line of sight.  For an off-nadir "
                    "angle η on a spherical Earth:\n\n"
                    "  incidence i = asin((R + h)·sin η / R)\n"
                    "  GSD along  = slant × IFOV,    GSD across = slant × IFOV / cos i\n\n"
                    "  η     0°      10°     12°     20°     30°\n"
                    "  GSD  4.74 m  4.91 m  4.98 m  5.46 m  6.59 m   (across track)\n\n"
                    "MIS-001 asks for 5 m, which caps the roll at 12.4°.  The flight software refuses "
                    "targets beyond 12° (max_off_nadir_deg).  Over two days the planner finds 74 "
                    "imaging windows for the reference targets with a 30° limit, but only 33 with "
                    "12°: resolution is bought with revisit time.  This trade is a mission decision, "
                    "and the ADCS engineer brings the numbers to it."
                ),
                "key_points": [
                    "Off nadir, pixels grow faster across the track than along it (the 1/cos i term).",
                    "A GSD requirement becomes an off-nadir limit, which becomes fewer imaging chances.",
                ],
            },
            {
                "heading": "Flying a strip, not staring at a point",
                "body": (
                    "An obvious guidance law points the boresight at the target and keeps it there.  "
                    "For a framing camera that is right.  For a push-broom imager it is wrong: if the "
                    "line of sight stays on the site, the ground stops moving across the detector "
                    "and the camera images the same line again and again.\n\n"
                    "TARGET guidance therefore flies a strip.  At the command it computes the roll "
                    "that puts the site under the detector line at mid-window (the cross-track part "
                    "of the line of sight; fsw/guidance.strip_roll), then holds the line of sight at "
                    "that roll from local nadir while the orbit carries it along.  The site crosses "
                    "the detector near mid-window.  The reference attitude still turns, at the orbit "
                    "rate of 0.063 °/s, to keep following local nadir."
                ),
                "key_points": [
                    "Push-broom: the ground must move across the detector at the ground-track speed.",
                    "The roll is set once from the predicted mid-window geometry, then held.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: How much TDI can the ADCS afford?\n"
            "──────────────────────────────────────────────────\n"
            "Eight strips pooled: line-of-sight rate error 0.0073 °/s (3σ) = 1.27e-4 rad/s.\n"
            "Smear limit 1/3 pixel = 3.16 µrad.\n"
            "  Longest integration = 3.16e-6 / 1.27e-4 = 24.8 ms.\n"
            "  Line time 0.67 ms → at most 24.8 / 0.67 = 37 TDI stages.\n"
            "The imager offers 32, so the ADCS leaves a little margin: 32 stages smear 0.29 px.\n"
            "(One strip alone said 0.0048 °/s and 56 stages: optimistic by half.)\n"
            "A dimmer target needing more signal would need a quieter ADCS, not more stages."
        ),
    },

    "pointing_budget": {
        "title": "Pointing Budgets: APE, RPE, Knowledge, and Adding Errors Up",
        "icon": "🎯",
        "sections": [
            {
                "heading": "The vocabulary (ECSS-E-ST-60-10C)",
                "body": (
                    "Pointing requirements are only meaningful once everyone agrees what is "
                    "measured.  The European standard for control performance, ECSS-E-ST-60-10C, "
                    "gives the names most programmes use:\n\n"
                    "  APE  absolute performance error: actual minus commanded, at an instant\n"
                    "  MPE  mean performance error: the mean of the APE over a window\n"
                    "  RPE  relative performance error: APE minus the MPE of its window; how much\n"
                    "       the pointing wanders within the window\n"
                    "  PDE  performance drift error: the change of the MPE between two windows\n"
                    "  AKE  absolute knowledge error: estimated minus actual\n\n"
                    "Each needs a window length and a statistic (here 3σ, the 99.73rd percentile of "
                    "the samples).  'RPE < 0.01° over 10 s' (ADCS-004) is precise; 'stable to "
                    "0.01°' is not."
                ),
                "key_points": [
                    "APE: where it points; RPE: how much it wanders within a window; AKE: how well it knows.",
                    "A pointing requirement must name its error index, window and statistic.",
                ],
            },
            {
                "heading": "Errors on the line of sight",
                "body": (
                    "The camera cares about its line of sight, not the whole attitude.  Rotation "
                    "about the boresight only turns the detector line, which moves the swath edges "
                    "by a fraction of a pixel per arcminute.  So the budget takes each error on the "
                    "boresight vector b and splits it along and across the track:\n\n"
                    "  APE = b(q_true) − b(q_commanded)\n"
                    "  AKE = b(q_estimated) − b(q_true)\n"
                    "  control error = b(q_estimated) − b(q_commanded) = APE + AKE\n\n"
                    "The controller sees only the control error and drives it toward zero.  The "
                    "knowledge error it cannot see; it passes straight into the APE.  That is why "
                    "the knowledge requirement (ADCS-003, 0.015°) is tighter than the pointing one "
                    "(ADCS-002, 0.1°): it feeds geolocation, which has no controller to correct it."
                ),
                "key_points": [
                    "APE = control error − knowledge error; the controller cannot remove the second.",
                    "Across-track error moves the strip sideways; along-track error shifts it in time.",
                ],
            },
            {
                "heading": "Simulated terms and allocations",
                "body": (
                    "A budget lists every contributor, whether or not it is simulated.  The Pointing "
                    "Budget analysis measures two in the flown strip, the control and knowledge "
                    "errors, and carries the rest as allocations: values the design sets aside, each "
                    "with its reason.\n\n"
                    "  alignment, imager to star tracker   0.005°  after calibration on ground control points\n"
                    "  thermal distortion                  0.003°  orbit-to-orbit mount motion\n"
                    "  time-tag error                      1 ms    × 7.06 km/s = 7 m on the ground\n"
                    "  GNSS position                       10 m\n"
                    "  terrain height                      30 m    × tan(incidence)\n\n"
                    "An allocation is a promise another subsystem must keep: the structures engineer "
                    "owns the thermal term, the payload team the alignment.  Writing them down is "
                    "what turns a simulation result into a budget."
                ),
                "key_points": [
                    "Mark every row simulated or allocated; an allocation is another team's requirement.",
                    "Unmodelled terms still belong in the budget, with their basis.",
                ],
            },
            {
                "heading": "Adding errors: root sum of squares, and when not to",
                "body": (
                    "Independent random errors add in variance, so their 3σ values add as a root "
                    "sum of squares:\n\n"
                    "  total = √(a² + b² + c² + …)\n\n"
                    "The flown strip: control 0.0429°, knowledge 0.0075°, alignment 0.005°, thermal "
                    "0.003°.  RSS = 0.0439°; the control term is 95% of the variance.  Halving the "
                    "alignment allocation would change the total by 0.0002°; the place to work is the "
                    "controller.\n\n"
                    "Biases (an error the same every time: an uncalibrated misalignment, a fixed "
                    "timing offset) do not average out, and add linearly.  Correlated errors also do "
                    "not RSS.  A budget that RSSes everything looks better than the spacecraft "
                    "will be."
                ),
                "key_points": [
                    "RSS independent random terms; add biases linearly.",
                    "The largest term dominates an RSS: work on it first.",
                ],
            },
            {
                "heading": "What the flown strip shows",
                "body": (
                    "The 12° strip (Pointing Budget, or verification MIS-002/003, ADCS-004/015) holds "
                    "0.043° APE (3σ) and 0.005° RPE over 10 s.  The APE is a slow swing of about 60 s "
                    "period: 2π / ωn with ωn = 0.11 rad/s, the PID loop's own response still settling "
                    "after the slew to the strip.  That is why the RPE grows with the window (the "
                    "'RPE against window' plot): over 2 s the loop barely moves; over 45 s it has "
                    "swung through most of its range.\n\n"
                    "Two ways to improve it: a longer imaging lead so the loop settles before the "
                    "strip, or a faster loop (higher ωn).  Gain Design measured the second: above "
                    "ωn ≈ 0.11 rad/s the RPE and smear limits bind long before the stability margins "
                    "do.  Both are design choices with numbers attached, which is what a budget is "
                    "for."
                ),
                "key_points": [
                    "RPE against window length tells you the error's time scale.",
                    "An error at the loop's natural period points at settling, not at noise.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Target miss (MIS-003)\n"
            "──────────────────────────────────────\n"
            "Line-of-sight error, RSS of the angle rows: 0.0439° (3σ) = 7.66e-4 rad.\n"
            "Slant range at 12° off nadir: 509 km.\n"
            "  On the ground: 509 km × 7.66e-4 = 390 m.\n"
            "GNSS error moves the whole strip: 10 m.\n"
            "  Miss = √(390² + 10²) = 390 m (3σ), against 2,000 m: 5.1× margin.\n"
            "The flown strip passed the site 334 m from the centre line: one sample, inside the 3σ."
        ),
    },

    "geolocation": {
        "title": "Geolocation: Putting a Pixel on the Map",
        "icon": "🗺️",
        "sections": [
            {
                "heading": "From attitude to a point on the ground",
                "body": (
                    "Geolocation finds where on Earth each pixel looked, from telemetry alone: the "
                    "position from GNSS, the attitude from the star tracker and gyros, the time "
                    "tag, and the camera geometry.  Each pixel's line of sight u starts at the "
                    "spacecraft position r; where it meets the Earth is the solution of\n\n"
                    "  |r + s·u|² = R²   →   s² + 2(r·u)s + |r|² − R² = 0\n\n"
                    "taking the nearer root (imaging.ground_intercept).  Real processors use the "
                    "WGS-84 ellipsoid and a terrain model; the sphere here shows the method.\n\n"
                    "Ground control points (GCPs) are features of known position found in the image.  "
                    "Without them (MIS-002), the error is whatever the budget says."
                ),
                "key_points": [
                    "Geolocation = ray from the spacecraft along the pixel's line of sight, meeting the Earth.",
                    "Without ground control points, attitude knowledge dominates the error.",
                ],
            },
            {
                "heading": "The geolocation budget",
                "body": (
                    "Each error source becomes metres on the ground:\n\n"
                    "  attitude knowledge × slant range      0.0075° × 509 km = 67 m   (simulated)\n"
                    "  alignment × slant range               0.005°  × 509 km = 44 m\n"
                    "  thermal distortion × slant range      0.003°  × 509 km = 27 m\n"
                    "  time tag × ground speed               1 ms × 7.06 km/s  =  7 m\n"
                    "  GNSS position                                              10 m\n"
                    "  terrain height × tan(incidence)       30 m × tan(12.9°)  =  7 m\n"
                    "  RSS                                                       86 m  ≤ 150 m\n\n"
                    "The control error is absent: geolocation uses the attitude the spacecraft "
                    "knew it had, not the one it was commanded to.  A spacecraft that points badly "
                    "but knows exactly where it points still maps its images correctly."
                ),
                "key_points": [
                    "Geolocation depends on knowledge, not on control.",
                    "Angle errors scale with slant range: off-nadir images geolocate worse.",
                    "Terrain height error grows with tan(incidence): a reason to image near nadir.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: How good must the star tracker be?\n"
            "───────────────────────────────────────────────────\n"
            "MIS-002: 150 m (3σ).  Reserve the non-attitude terms: √(44² + 27² + 7² + 10² + 7²) = 54 m.\n"
            "  Left for knowledge: √(150² − 54²) = 140 m.\n"
            "  At 509 km slant: 140 / 509e3 = 2.75e-4 rad = 0.016° (3σ).\n"
            "ADCS-003 asks for 0.015°: the knowledge requirement is this calculation, rounded down."
        ),
    },
}
