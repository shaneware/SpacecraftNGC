"""
Education topics for Phase 7: navigation and time on board.  The orbit filter, the GNSS
receiver's errors, propagation between fixes, and GNSS time.  Same shape as content.TOPICS
(merged into it there).

Numbers are measured on RefSat-6's defaults: fsw/navigation.py, sensors/gnss.py,
comms/clock.py and the NAV-001, NAV-002 and CDH-004 checks in verification.py.
"""

NAVIGATION_TOPICS = {
    "onboard_navigation": {
        "title": "Onboard Navigation: The Orbit Filter",
        "icon": "🛰",
        "sections": [
            {
                "heading": "Who needs the position",
                "body": (
                    "Until Phase 7 this flight software was handed the true orbit.  A real one "
                    "never is.  It must estimate its own position and velocity, and almost every "
                    "part of the ADCS uses them:\n\n"
                    "  the attitude estimator   evaluates the field model at the position\n"
                    "  guidance                 nadir, the Sun, a ground target: all start from r\n"
                    "  keep-out checks          where the Earth's limb is, seen from r\n"
                    "  imaging                  predicts where the spacecraft will be over a site\n"
                    "  telemetry                the ground geolocates images from it\n\n"
                    "So navigation runs first in every step (fsw/flight.py, fsw/fsw.cpp), and its "
                    "answer is passed to the rest explicitly.  Nothing reads the GNSS fields of the "
                    "frame directly: the raw fix is in the wrong frame, at the wrong time, and "
                    "sometimes wrong."
                ),
                "key_points": [
                    "The orbit is an estimate, like the attitude.",
                    "Navigation runs before attitude estimation, which needs the position.",
                    "One solution, passed explicitly to every user.",
                ],
            },
            {
                "heading": "Three things wrong with a raw fix",
                "body": (
                    "A GNSS fix cannot be used as it arrives:\n\n"
                    "  The frame.  The receiver reports Earth-fixed coordinates (ECEF).  The flight "
                    "software works in inertial ECI.  Turning one into the other needs the Earth's "
                    "rotation angle at the fix's time, and the velocity needs the ground's own "
                    "motion added back: ω × r is about 510 m/s at 7,000 km.\n\n"
                    "  The time.  The fix describes the moment of its measurement, 0.1 s before the "
                    "message arrives.  At 7.6 km/s that is 760 m.  The filter carries each fix "
                    "forward over its latency with the orbit propagator (tests/test_navigation.py "
                    "shows a filter that forgets this ending over 500 m off).\n\n"
                    "  Its errors.  A single fix is off by metres, by errors that change over "
                    "minutes, and now and then by far more.  A filter combines fixes with the "
                    "orbit's dynamics, weighs each by its geometry, and refuses the ones that "
                    "disagree with everything else."
                ),
                "key_points": [
                    "ECEF to ECI: rotate by the Earth angle; add ω × r to the velocity.",
                    "A fix is old when it arrives: carry it forward over its latency.",
                    "Weigh fixes; reject the ones that disagree.",
                ],
            },
            {
                "heading": "The extended Kalman filter",
                "body": (
                    "State, in ECI:  x = [r, v, b], nine numbers.  b is the receiver's slowly "
                    "varying position error.\n\n"
                    "Between fixes:  r and v follow gravity with J2 (guidance.predict, RK4).  b "
                    "decays toward zero with the receiver's 10-minute time constant.  The "
                    "covariance follows the linearized dynamics, Φ P Φᵀ + Q, with the gravity "
                    "gradient G = μ/r³ (3 r̂ r̂ᵀ − I) linking position to acceleration.\n\n"
                    "At a fix:  the measurement is r + b and v, so H = [[I, 0, I], [0, I, 0]].  The "
                    "innovation y = z − Hx is weighed against S = H P Hᵀ + R, and R grows with "
                    "the fix's PDOP: a fix from four low satellites counts for less than one "
                    "from twelve.  The update uses the Joseph form, which stays symmetric and "
                    "positive through rounding.\n\n"
                    "The uploaded prior is 700 m off with σ 1,000 m.  The first fix replaces it in "
                    "one step: 1.6 m off one second later.  What the filter then learns over "
                    "minutes is the velocity and the slow error."
                ),
                "key_points": [
                    "Nine states: position, velocity, receiver slow error.",
                    "Predict with gravity + J2; update with each fix, weighted by PDOP.",
                    "A good fix replaces a poor prior at once.",
                ],
            },
            {
                "heading": "Why the slow error must be a state",
                "body": (
                    "The first version of this filter had six states and treated each fix's error as "
                    "independent noise of 1.6 m.  Fixes a second apart carry almost the same slow "
                    "error, so averaging sixty of them does not shrink it, but the filter believed "
                    "it did.  It reported 0.12 m (1σ) while the true error was 4 m, a NEES near "
                    "1,070 where an honest filter gives 3.  Worse, it then rejected good fixes, "
                    "which disagreed with its false confidence.\n\n"
                    "With b as a state, the filter knows that b and r cannot be told apart over "
                    "minutes.  It reports about 1 m per axis (5 m, 3σ, over all three) and its NEES is 2.8.\n\n"
                    "The general rule: noise correlated in time is not white.  Either model it as a "
                    "state (a Gauss-Markov process here), or inflate R by much more than the "
                    "datasheet says.  The state is the honest choice: its covariance says what the "
                    "filter does not know."
                ),
                "key_points": [
                    "Correlated errors averaged as white noise give false confidence.",
                    "A Gauss-Markov state models an error that changes over minutes.",
                    "NEES ≈ the state dimension means the covariance is honest.",
                ],
            },
            {
                "heading": "Tuning the process noise",
                "body": (
                    "The propagator leaves out drag, the higher harmonics and the Sun's light "
                    "pressure.  The process noise q (white acceleration, m/s²/√Hz) stands in for "
                    "them.  Too small, and the filter trusts its prediction too much; too large, and "
                    "it reports an uncertainty it does not have.  Measured on routine nadir "
                    "operations with a one-orbit GNSS outage:\n\n"
                    "  q        NEES, fixes   NEES, propagating   worst error / 3σ\n"
                    "  1e-5     2.85          14.1                1.05  (3σ 35 m)\n"
                    "  3e-5     2.84           3.27               0.50  (3σ 91 m)\n"
                    "  1e-4     3.04           1.66               0.47  (3σ 277 m)\n\n"
                    "With fixes every second, q hardly matters: the fixes dominate.  Through an "
                    "outage it decides everything.  3e-5 is the default: honest in both regimes.  "
                    "Tuning against NEES, not against the error, is the point: the error is what "
                    "you get, the covariance is what you claim."
                ),
                "key_points": [
                    "q covers what the propagator leaves out.",
                    "Tune q so the NEES is right while propagating.",
                    "A filter's covariance is a claim; check it against the truth.",
                ],
            },
            {
                "heading": "Bad fixes: the gate and the reset",
                "body": (
                    "Each fix's normalized innovation squared, NIS = yᵀ S⁻¹ y, follows a χ² "
                    "distribution with 6 degrees of freedom when the filter and the fix agree.  "
                    "The gate is 22.5, its 99.9% point.  A fix above it is not used and is counted "
                    "(NAV_FIX_REJECTED, the NAV packet's 'rejected').\n\n"
                    "But the gate cannot tell a bad fix from a filter that has gone wrong.  If "
                    "every fix for a minute (nav_reset_fixes, 60) disagrees with the filter but "
                    "agrees with the others, the filter restarts on the fixes (NAV_RESET).\n\n"
                    "Faults panel → GNSS bad solution offsets every fix by 500 m.  For 30 s the "
                    "gate rides it out.  For 90 s the filter resets onto the bad fixes, then "
                    "rejects the good ones when they return, and resets again a minute later.  "
                    "No onboard logic can always be right here; the ground, comparing with "
                    "tracking data, is the final check."
                ),
                "key_points": [
                    "Gate on NIS: χ² with 6 degrees of freedom, 22.5 at 99.9%.",
                    "Persistent disagreement means the filter, not the fix, may be wrong.",
                    "The ground keeps an independent orbit to catch what the gate cannot.",
                ],
            },
        ],
    },

    "gnss_errors": {
        "title": "GNSS Receivers and Their Errors",
        "icon": "📡",
        "sections": [
            {
                "heading": "What a receiver measures",
                "body": (
                    "Each GNSS satellite broadcasts its time and its orbit.  The receiver measures "
                    "when each signal arrives, and the delay times the speed of light is a range: "
                    "a pseudorange, because the receiver's own clock is wrong by an unknown "
                    "amount.  Four unknowns (x, y, z, clock), so at least four satellites.  More "
                    "satellites spread around the sky give a better fix.\n\n"
                    "Geometry turns range errors into position errors.  The position dilution of "
                    "precision (PDOP) is the factor: with satellites all on one side the fix is "
                    "poorly fixed along that direction.  The receiver reports its PDOP with each "
                    "fix, and the filter weighs the fix by it."
                ),
                "key_points": [
                    "Pseudoranges: four unknowns including the receiver clock.",
                    "At least four satellites; more and wider-spread is better.",
                    "PDOP turns range error into position error.",
                ],
            },
            {
                "heading": "Error sources and their time scales",
                "body": (
                    "  ionosphere          delays the signal; a single-frequency (L1) receiver\n"
                    "                      can only model it.  Changes over tens of minutes.\n"
                    "  broadcast orbits    the satellites' own orbit and clock errors, a metre\n"
                    "  and clocks          or so.  Change over tens of minutes.\n"
                    "  multipath           reflections off the spacecraft.  Seconds to minutes.\n"
                    "  noise               tracking noise.  White.\n\n"
                    "Most of the error is slow.  The model here (sensors/gnss.py) has a "
                    "Gauss-Markov error of 1.5 m with a 600 s time constant and white noise of "
                    "0.5 m.  The time constant is assumed, not from the datasheet: datasheets "
                    "quote a total, not a spectrum.  Errors that change over minutes are why the "
                    "filter has a state for them (Onboard Navigation)."
                ),
                "key_points": [
                    "Most GNSS error changes over minutes, not seconds.",
                    "Single frequency cannot remove the ionosphere; dual frequency can.",
                    "A datasheet gives a total; the time scale must be found elsewhere.",
                ],
            },
            {
                "heading": "Reading a GNSS datasheet",
                "body": (
                    "NovAtel OEM719, single point L1 (catalog.py, with the page it came from):\n\n"
                    "  position          1.5 m RMS (1.2 m with L1/L2)\n"
                    "  velocity          0.03 m/s RMS\n"
                    "  time              5 ns RMS\n"
                    "  first fix, cold   34 s;  hot 20 s;  reacquisition 0.5 s\n\n"
                    "Every figure is 'typical, under ideal open-sky conditions': on the ground, "
                    "with the sky clear.  RMS is about 1σ, not 3σ.  And a receiver sold for the "
                    "ground stops working above 600 m/s or 18 km by export rule, so a space "
                    "receiver needs licensed firmware: check that before anything else.\n\n"
                    "Orbit adds two things the datasheet does not cover: the Doppler shift from "
                    "moving at 7.6 km/s, which a space firmware handles, and geometry that changes with "
                    "the attitude."
                ),
                "key_points": [
                    "Datasheet RMS is about 1σ, measured on the ground, open sky.",
                    "Export rules disable ground receivers in orbit: space firmware is needed.",
                    "Cold start, hot start and reacquisition times set how long a loss lasts.",
                ],
            },
            {
                "heading": "The antenna and the attitude",
                "body": (
                    "The antenna is a patch on one face (+Z here) and sees a hemisphere.  The "
                    "satellites in view fall as the face turns from the zenith: 12 at the "
                    "zenith, 6 with the face sideways, none facing the Earth.  At nadir pointing "
                    "+Z is at the zenith and the receiver always has a fix.\n\n"
                    "Elsewhere it does not.  Holding an inertial attitude, the receiver had a fix "
                    "only about 60% of the time.  While detumbling after separation, the fixes "
                    "come and go as the face sweeps the sky.  That is why navigation must "
                    "propagate well: losing the sky is normal, not a fault.\n\n"
                    "At separation the receiver starts cold: no almanac, no time, no position.  "
                    "Its first fix came at 34 s, the datasheet figure.  Until then navigation ran "
                    "on the uploaded state vector, 702 m off; one fix brought it to 1.7 m."
                ),
                "key_points": [
                    "Antenna off the zenith: fewer satellites, worse PDOP, then no fix.",
                    "Losing fixes is normal outside nadir pointing.",
                    "After separation: a cold start, and the uploaded orbit until the first fix.",
                ],
            },
        ],
    },

    "orbit_propagation": {
        "title": "Orbit Propagation Between Fixes",
        "icon": "🌐",
        "sections": [
            {
                "heading": "Two-body is not enough",
                "body": (
                    "The Earth is flattened: 21 km wider at the equator than pole to pole.  The "
                    "J2 term of its gravity pulls toward the equator:\n\n"
                    "  a_J2 = −(3/2) J2 μ Re² / r⁵ · [x(1 − 5z²/r²), y(1 − 5z²/r²), z(3 − 5z²/r²)]\n\n"
                    "At 500 km it is 0.0118 m/s², 1/700 of central gravity, but it adds up.  "
                    "Two-body and J2 orbits from the same state part by 1.9 km after 10 minutes, "
                    "27 km after an hour and 33 km after one orbit.  It also turns the orbit "
                    "plane: 0.989°/day here, the sun-synchronous rate (0.986°/day) that keeps "
                    "RefSat-6's local time fixed.\n\n"
                    "So the truth orbit (physics/orbit.py) and the flight software's predictor "
                    "(guidance.predict, in Python and C++) both have J2.  A two-body predictor "
                    "would miss an imaging target by kilometres from a ten-minute-old orbit."
                ),
                "key_points": [
                    "J2 is 1/700 of gravity but tens of kilometres per orbit.",
                    "J2 turns the orbit plane: the basis of sun-synchronous orbits.",
                    "Onboard prediction needs J2 at least.",
                ],
            },
            {
                "heading": "What the predictor leaves out",
                "body": (
                    "  drag                  1e-7 to 1e-6 m/s² at 500 km, changing with solar\n"
                    "                        activity by ten times\n"
                    "  higher harmonics      J3, J4 and the tesseral terms, each ~2e-5 m/s²\n"
                    "  Sun's light pressure  ~3e-8 m/s² for a 12 kg CubeSat\n"
                    "  Sun and Moon          ~1e-6 m/s²\n\n"
                    "A full model costs processor time and adds parameters to keep up to date.  "
                    "Onboard propagation keeps what moves the answer between fixes and lets the "
                    "filter's process noise cover the rest.  The RK4 integrator takes steps of at "
                    "most 10 s: at that step its own error is far below what is left out."
                ),
                "key_points": [
                    "Model what matters between fixes; cover the rest with process noise.",
                    "Drag is small but uncertain by a factor of ten.",
                    "Integrator error must be far below the force-model error.",
                ],
            },
            {
                "heading": "How the error grows in an outage",
                "body": (
                    "Through a one-orbit GNSS outage (NAV-002) the onboard position drifted 36 m "
                    "from the truth.  Most of it is along the track, and most of that comes from "
                    "the velocity error at the start of the outage, not from the forces left out.\n\n"
                    "Why: a few mm/s of radial velocity error changes the orbit's period slightly, "
                    "and a period error accumulates as an along-track drift every orbit.  Position "
                    "error at the start mostly oscillates around the orbit; velocity error "
                    "builds up.  So the velocity knowledge before an outage sets how long the "
                    "spacecraft can go without fixes.\n\n"
                    "The filter's reported 3σ grew to 91 m and the error never passed half of it.  "
                    "The planner and the ground can rely on that 3σ: an image planned during the "
                    "outage still lands within MIS-002's geolocation limit."
                ),
                "key_points": [
                    "Along-track error grows fastest in an outage.",
                    "Velocity knowledge at the start sets the growth.",
                    "The reported 3σ is what the ground plans with: it must bound the error.",
                ],
            },
            {
                "heading": "Ground orbit determination as a backup",
                "body": (
                    "Operations keep an independent orbit: ground tracking or a TLE (two-line "
                    "element set) published from radar.  It is less precise than GNSS (a TLE is "
                    "off by a kilometre or more after a day) but it does not share GNSS failures.\n\n"
                    "Uses: comparing with the onboard orbit to catch a bad receiver, uploading a "
                    "state vector after a long outage or before separation, and pointing the "
                    "ground station.  The uploaded state vector in this simulator (the prior) is "
                    "700 m off, about what a fresh launch-provider vector gives."
                ),
                "key_points": [
                    "Keep an orbit that does not depend on the receiver.",
                    "Upload a state vector after a long outage.",
                    "Compare onboard and ground orbits to catch a receiver fault.",
                ],
            },
        ],
    },

    "gnss_time": {
        "title": "GNSS Time and the On-board Clock",
        "icon": "⏱",
        "sections": [
            {
                "heading": "Why time matters to NGC",
                "body": (
                    "Every position, every image and every event is tagged with a time.  An "
                    "image's place on the ground moves 7 m along the track per millisecond of "
                    "time error.  An anomaly timeline puts on-board events beside ground "
                    "commands.\n\n"
                    "Without GNSS, the ground dates packets by correlation (Time Correlation, "
                    "CDH-003): fitting a line through pairs of on-board and ground times.  Over "
                    "four hours of operations that gave 0.28 ms (3σ).  A GNSS receiver gives the "
                    "spacecraft GPS time directly, to nanoseconds, as a pulse per second (PPS)."
                ),
                "key_points": [
                    "1 ms of time error is 7 m along the track.",
                    "Correlation: fractions of a millisecond, from the ground.",
                    "GNSS: nanoseconds, on board, while there is a fix.",
                ],
            },
            {
                "heading": "Locking the clock to the pulse",
                "body": (
                    "The C&DH's time service compares its clock with each pulse and steers the "
                    "clock's rate: a phase-locked loop (comms/clock.py).\n\n"
                    "  measured error   x = e + noise          e = on-board time − GPS time\n"
                    "  integrator       u ← u + Ki·x·Δt        the crystal's rate error, learned\n"
                    "  steering         s = u + Kp·x\n"
                    "  clock            e ← e + (y − s)·Δt     y: the crystal's real rate error\n\n"
                    "With Kp = 2ζωn and Ki = ωn² the error obeys ë + 2ζωn ė + ωn² e = ẏ.  A constant "
                    "rate error leaves no error at all; a changing one leaves e ≈ ẏ/ωn².\n\n"
                    "The loop time 1/ωn is the design choice.  The crystal's rate swings 0.05 ppm "
                    "with temperature each orbit (assumed for a TCXO), so ẏ ≈ 5.5e-11 per second.  "
                    "A 100 s loop leaves 0.55 µs; a 20 s loop leaves 29 ns (3σ, CDH-004), with the "
                    "5 ns pulse noise averaged over twenty pulses."
                ),
                "key_points": [
                    "A PI loop on the PPS: the integrator learns the crystal's rate.",
                    "Tracking error ≈ ẏ/ωn²: a faster loop follows a wandering crystal.",
                    "A slower loop averages more pulse noise: the loop time is a trade.",
                ],
            },
            {
                "heading": "Acquisition and holdover",
                "body": (
                    "At the first pulse the clock is set to GPS time at once (a jam), and ten "
                    "seconds later its rate too.  Left to the loop, a 20 ppm error would take "
                    "minutes to pull in, and the clock would wander by milliseconds meanwhile.\n\n"
                    "With no fix there is no pulse.  The loop stops correcting and keeps steering "
                    "by its last rate estimate: holdover.  The error then grows only as the "
                    "crystal drifts from that estimate.  Through a one-orbit outage it reached "
                    "71 µs in the CDH-004 run and 250 µs in another, depending on where in the "
                    "temperature cycle the outage started.  An unsteered 20 ppm crystal would be "
                    "114 ms off.\n\n"
                    "When the pulses return more than 1 µs off, the clock is jammed again instead "
                    "of pulled in slowly: every packet dated during a slow pull-in would carry "
                    "the error."
                ),
                "key_points": [
                    "Jam the phase, then measure the rate, then lock.",
                    "Holdover: keep the learned rate; the error grows slowly.",
                    "After holdover, jam again if the error is large.",
                ],
            },
            {
                "heading": "Two clocks, one comparison",
                "body": (
                    "This simulator keeps both.  Packets are still tagged by the free-running "
                    "counter (Phase 6), so CDH-003 still shows what correlation achieves.  The "
                    "GNSS-disciplined time service runs beside it, and the Navigation page plots "
                    "its error.  The same run shows both:\n\n"
                    "  free running, ground correlation   0.28 ms (3σ)\n"
                    "  GNSS locked                        29 ns (3σ)\n"
                    "  GNSS holdover, one orbit           0.07 to 0.25 ms\n\n"
                    "A real mission tags packets with GNSS time while locked and keeps "
                    "correlation running as the fallback: a receiver fault should cost precision, "
                    "never the timeline.  The NAV packet reports the time service's state and the "
                    "last measured pulse offset; the ground cannot see the true error, only how "
                    "far the clock was from the last pulse."
                ),
                "key_points": [
                    "GNSS time is ten thousand times better than correlation, while locked.",
                    "Keep correlation as the fallback.",
                    "Telemetry shows the pulse offset, not the true error.",
                ],
            },
        ],
    },
}
