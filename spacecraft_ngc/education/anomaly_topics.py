"""
Education topics for Phase 6 steps 2-5: the faults FDIR can and cannot see, trending,
working an anomaly, and lifetime.  Same shape as content.TOPICS (merged into it there).

Numbers are measured from this simulator: faults.py, fsw/fdir.py, ops/trending.py,
ops/drills.py and analysis/lifetime.py.
"""

ANOMALY_TOPICS = {
    "fault_signatures": {
        "title": "Fault Signatures: What Each Failure Looks Like",
        "icon": "🔍",
        "sections": [
            {
                "heading": "Three ways to know a unit is wrong",
                "body": (
                    "A monitor can only compare a reading with something.  There are three things "
                    "to compare it with:\n\n"
                    "  A limit.  The battery is below 25%; the rate is above 2 °/s.  Simple, but "
                    "a reading can be wrong and still inside its limits.\n"
                    "  Itself.  A self-consistency check asks whether the reading behaves like a "
                    "real measurement: a magnetometer that repeats the same three numbers ten times "
                    "has no noise, so it is frozen (MAG_FROZEN).\n"
                    "  A model or another unit.  Analytical redundancy predicts what the reading "
                    "should be from other information: the wheel torque from the command, the rod "
                    "dipole from its current sense, the field strength from the field model.\n\n"
                    "Analytical redundancy is how a small spacecraft gets fault coverage without "
                    "duplicate hardware.  RefSat-6 has one magnetometer, so it cannot vote two "
                    "magnetometers against each other, but it can check the one it has against "
                    "the onboard IGRF model."
                ),
                "key_points": [
                    "Limit checks miss a wrong reading that is still in range.",
                    "Self-consistency: real sensors have noise; frozen data is a fault.",
                    "Analytical redundancy uses a model or another unit instead of a second copy.",
                ],
            },
            {
                "heading": "Choosing what to compare: the field-strength check",
                "body": (
                    "A saturated magnetometer axis is pinned at full scale (100 µT) while the "
                    "other two axes still move.  MAG_FROZEN never trips, because two axes change.  "
                    "Comparing each axis with the model would need the attitude, and the attitude "
                    "comes partly from the magnetometer.  A fault would hide itself in the "
                    "estimate.\n\n"
                    "The field strength |B| avoids that: it does not depend on the attitude at "
                    "all.  The GNSS position and the onboard model give |B| (20 to 50 µT at "
                    "500 km), and the measured |B| must agree to within 25%.  One axis pinned at "
                    "100 µT makes the measured strength at least 100 µT, so MAG_FIELD_NORM "
                    "isolates the sensor 30 s after the fault.\n\n"
                    "The general rule: compare quantities that do not depend on the thing you "
                    "suspect.  A check that uses the estimate to test the sensor that feeds the "
                    "estimate can be fooled by the fault it is meant to find."
                ),
                "key_points": [
                    "|B| does not depend on attitude, so it can test the magnetometer independently.",
                    "A check must not depend on the unit it checks.",
                ],
            },
            {
                "heading": "The recovery ladder: reset before you replace",
                "body": (
                    "Many faults are temporary.  A heavy ion can switch on a parasitic thyristor "
                    "in a CMOS chip: single-event latch-up.  The chip stops working and draws extra "
                    "current until its power is removed.  If the current is high enough and stays "
                    "long enough, it burns out the chip.  A power cycle clears it completely.\n\n"
                    "So the response climbs a ladder, cheapest first:\n\n"
                    "  1. Retry: ignore one bad sample (the persistence).\n"
                    "  2. Reset: power-cycle the unit.\n"
                    "  3. Replace: switch to a redundant unit, or to another source (the field "
                    "model for the magnetometer).\n"
                    "  4. Degrade: drop the modes that need the unit (TARGET → NADIR).\n"
                    "  5. Safe mode, and wait for the ground.\n\n"
                    "RefSat-6's star tracker: no solution for 120 s while clear → isolate it "
                    "(STAR_NO_SOLUTION) and switch its power off for 10 s (UNIT_RESET).  It boots "
                    "for 20 s.  If it gives a valid solution within the watch time, it returns to "
                    "use (UNIT_RECOVERED).  A latch-up recovers 30 s after the reset; a dead "
                    "tracker stays isolated.\n\n"
                    "A real EPS usually catches latch-up faster, in hardware: a latching current "
                    "limiter on each unit's power rail opens within milliseconds of an overcurrent.  "
                    "The software ladder here is the backup for latch-ups whose extra current is "
                    "too small for the limiter.  RefSat-6's are 1 to 2 W."
                ),
                "key_points": [
                    "Retry, reset, replace, degrade, safe: the cheapest response that works.",
                    "A power cycle clears a latch-up; the watch time must be longer than the boot.",
                    "Hardware current limiters catch large latch-ups in milliseconds.",
                ],
            },
            {
                "heading": "Faults FDIR cannot see",
                "body": (
                    "Some faults never trip anything:\n\n"
                    "  Wheel friction growth.  A bearing loses lubricant and its drag grows over "
                    "weeks.  The pointing loop simply commands a little more torque, and the wheel "
                    "still follows its command, so the mismatch stays below the 5e-5 N·m "
                    "tolerance until the very end.  At 3e-4 N·m per hour it trips after about 12 "
                    "minutes; at a realistic rate, months.\n"
                    "  A gyro bias jump.  One axis's bias steps by 0.02 °/s.  The MEKF estimates "
                    "bias, so it absorbs the jump over about 400 s.  Pointing holds, and the only "
                    "signs are the bias estimate's step and a burst of large NIS (about 10, "
                    "against 3 when the filter is consistent).\n\n"
                    "Both are signatures in the telemetry, not trips.  To make the first one "
                    "visible, the flight software computes a wheel-drag estimate: the torque the "
                    "wheel did not deliver, times the sign of its spin, through a 300 s low-pass "
                    "filter.  It costs one number per wheel per packet and turns a hidden fault "
                    "into a trend.  The ground watches that trend on the Trends page."
                ),
                "key_points": [
                    "Slow degradation stays inside every on-board tolerance until it is too late.",
                    "An estimator that absorbs a fault hides it; its internal states reveal it.",
                    "Downlink derived health parameters (drag, bias, NIS) so the ground can trend them.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Telling a latch-up from a dead tracker\n"
            "──────────────────────────────────────────────────────\n"
            "Both stop giving solutions; FDIR responds the same way to both.  The difference is "
            "in the power telemetry.\n"
            "Expected load = base load + the units the switch states say are on.  The measured "
            "load comes from the EPS.  Residual = measured − expected.\n"
            "  Dead tracker: no solutions, residual stays near 0 W.\n"
            "  Latch-up:     no solutions, residual steps to +1.3 W at the onset, and drops back "
            "to 0 at the power cycle, 119 s later.\n"
            "The residual also dates the onset: a step fit on the load residual gives the "
            "latch-up time to within a sample, while STAR_NO_SOLUTION comes 2 minutes late."
        ),
    },

    "trending": {
        "title": "Trending: Seeing Faults Before They Trip",
        "icon": "📈",
        "sections": [
            {
                "heading": "Why the ground trends",
                "body": (
                    "On-board FDIR is tuned to avoid false alarms: a false safe mode costs a day "
                    "of operations, so its tolerances are wide.  The ground has time and the whole "
                    "history.  It can see a parameter moving slowly towards its limit weeks before "
                    "FDIR would trip, and plan around it.\n\n"
                    "Each trended parameter has two limits:\n\n"
                    "  Yellow: unusual, look at it.  Often 40 to 70% of the way to the on-board "
                    "trip, or the edge of the range seen in commissioning.\n"
                    "  Red: act now.  Close to the on-board trip or a hardware limit.\n\n"
                    "RefSat-6's (Trends page): wheel drag 40% and 80% of the FDIR tolerance; wheel "
                    "momentum 70% and 90% of its capacity; battery charge at the charge-priority "
                    "and safe-mode levels; recorder 50% and 80% full; load residual ±0.5 and "
                    "±1.0 W.  Gyro bias and NIS are trended without limits: their normal level "
                    "depends on the unit."
                ),
                "key_points": [
                    "On-board tolerances avoid false alarms; ground limits catch trends early.",
                    "Yellow: look.  Red: act.",
                    "Set limits from the on-board trips and from what commissioning showed.",
                ],
            },
            {
                "heading": "Derived parameters: residuals",
                "body": (
                    "A raw value is often hard to judge.  The battery load is 6 W in one mode and "
                    "11 W in another; is 9 W wrong?  A residual removes what is explained and "
                    "leaves what is not:\n\n"
                    "  residual = measured − expected\n\n"
                    "The expected load comes from the power budget and the switch states the "
                    "spacecraft reports: base load, plus each unit that is on, plus each wheel the "
                    "power system reports switched on, plus the transmitter during contacts.\n\n"
                    "Use the reported switch, never a guess from an analog value.  In sun-safe the "
                    "flight software commands a spin-down torque far below one telemetry step: the "
                    "torque reads 0, but the wheel is on and draws 0.5 W.  Guessing from the torque "
                    "and speed gave a false 1 W residual for two idle wheels.  On a healthy "
                    "spacecraft the residual stays within a few tenths of a watt.  A step means "
                    "something draws current that the budget does not explain, for example a "
                    "latched-up chip or a stuck heater.\n\n"
                    "The wheel drag is a residual too: the torque commanded minus the torque "
                    "delivered.  Residuals are the ground's version of analytical redundancy."
                ),
                "key_points": [
                    "residual = measured − expected; a healthy residual is near zero.",
                    "Expected values come from the budget and the reported state, not from truth.",
                ],
            },
            {
                "heading": "Per-orbit statistics",
                "body": (
                    "Many values repeat every orbit: battery charge falls in eclipse and rises in "
                    "sunlight, and the wheels follow the gravity-gradient and aerodynamic torques.  "
                    "Plotted raw, a slow trend hides under that orbital ripple.  The minimum, mean "
                    "and maximum per orbit remove the ripple: a battery whose minimum falls each "
                    "orbit is losing charge, whatever its maximum does.\n\n"
                    "Plot the minimum for things that must not go low (charge), the maximum for "
                    "things that must not go high (momentum, temperature), and the mean for "
                    "slow drifts."
                ),
                "key_points": [
                    "Orbital ripple hides slow trends; per-orbit statistics remove it.",
                    "Trend the worst point each orbit: minimum charge, maximum momentum.",
                ],
            },
            {
                "heading": "Fits and forecasts",
                "body": (
                    "Three fits answer three questions (Trends page, Fit):\n\n"
                    "  Line: v = a + b·t.  Is it drifting, and how fast?\n"
                    "  Ramp: flat until t₀, then a line.  When did the drift start?  The fit "
                    "searches t₀ for the lowest RMS: a change-point fit.\n"
                    "  Step: one level before t₀, another after.  When did it jump, and by how "
                    "much?  A bias jump or a latch-up.\n\n"
                    "A line or a ramp also gives a forecast: time to the red limit = (limit − "
                    "current fit value) / slope.  That number decides how urgent a problem is.  "
                    "Red in three hours is an emergency; red in three months is a maintenance "
                    "plan.\n\n"
                    "Be careful with forecasts.  A fit is only valid while the cause stays the "
                    "same.  Bearing wear often accelerates near its end, so a straight-line "
                    "forecast is optimistic.  Report the forecast with the window it was fitted "
                    "over."
                ),
                "key_points": [
                    "Line: rate.  Ramp: rate and onset.  Step: size and time of a jump.",
                    "Time to limit = (limit − now) / slope; it sets the urgency.",
                    "Forecasts assume the cause does not change; wear-out usually accelerates.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Forecasting a wheel's drag\n"
            "──────────────────────────────────────────\n"
            "The drag on wheel 2 has been 0 for an hour, then rises.  A ramp fit gives\n"
            "  t₀ = 1:10:00, slope b = 9e-6 N·m per hour, current value 1.2e-5 N·m.\n"
            "Red limit = 80% of the 5e-5 N·m FDIR tolerance = 4.0e-5 N·m.\n"
            "  time to red = (4.0e-5 − 1.2e-5) / 9e-6 = 3.1 h\n"
            "Note the filter: the drag telemetry passes a 300 s low-pass filter, so it lags a "
            "ramp by 300 s.  The fitted onset is about 5 minutes after the real one; subtract "
            "the filter's time constant when you report it."
        ),
    },

    "anomaly_resolution": {
        "title": "Anomaly Resolution: Working an On-Call Anomaly",
        "icon": "🧯",
        "sections": [
            {
                "heading": "The on-call call",
                "body": (
                    "Operations teams keep an engineer on call.  An automatic limit check or an "
                    "operator sees something wrong and calls them.  The first questions are always "
                    "the same:\n\n"
                    "  Is the spacecraft safe?  Power positive, attitude stable, no limit still "
                    "getting worse.  If not, safe it first and diagnose later.\n"
                    "  Is anything still changing?  A fault that is over can wait for the morning; "
                    "a fault that is growing cannot.\n"
                    "  When is the next contact?  Every command must fit a pass.\n\n"
                    "Only then: what happened?"
                ),
                "key_points": [
                    "Safe the spacecraft first; diagnose second.",
                    "Ask whether it is still changing: that sets the urgency.",
                ],
            },
            {
                "heading": "The method",
                "body": (
                    "1. Timeline.  When did the first symptom appear?  When could the ground "
                    "first have known (real-time if in contact, otherwise the next contact's "
                    "playback)?  What did FDIR do, and when?  Event times come after the onset by "
                    "the monitor's persistence: STAR_NO_SOLUTION trips 120 s after the tracker "
                    "stops.\n\n"
                    "2. What changed.  Every parameter that left its trend, every event, every "
                    "command sent before the onset.  A command just before an anomaly is the "
                    "first suspect.\n\n"
                    "3. Candidates.  List every cause that could produce the first symptom.  For "
                    "'no star-tracker solutions': Sun in the field of view, high rate, a dead "
                    "unit, a latch-up, a software hang.\n\n"
                    "4. Discriminate.  For each candidate, what else would you see?  Sun in the "
                    "field of view is predicted by geometry; a high rate shows in the gyro; a "
                    "latch-up draws current.  Keep the one candidate that explains every symptom.  "
                    "A cause that explains only some symptoms is wrong, or there are two faults.\n\n"
                    "5. Recommend.  What should the team do, by when, and what would show it "
                    "worked?"
                ),
                "key_points": [
                    "Timeline first: onset, first ground knowledge, FDIR's response.",
                    "List candidates, then find the evidence that tells them apart.",
                    "The right cause explains every symptom.",
                ],
            },
            {
                "heading": "Afterwards: the anomaly report",
                "body": (
                    "Every anomaly gets a report, reviewed by an anomaly review board: what "
                    "happened, the timeline, the root cause (or the most likely cause and how "
                    "sure the team is), the immediate response, and the corrective action.  The "
                    "corrective action is often not on the spacecraft: a new telemetry point, a "
                    "new ground limit, a procedure, or a change for the next mission.\n\n"
                    "Missions have been lost to second faults during a first anomaly's recovery.  "
                    "Hurried commanding in an unfamiliar state is dangerous.  A rehearsed "
                    "procedure, and the discipline to stop and look, are the defence."
                ),
                "key_points": [
                    "Root cause, response, corrective action: the report's three parts.",
                    "Corrective actions often change telemetry, limits or procedures.",
                ],
            },
            {
                "heading": "The drills in this simulator",
                "body": (
                    "⚠ Anomaly Drill flies three orbits of RefSat-6's routine imaging with one "
                    "hidden fault.  It hides every truth page; only the Telemetry and Trends pages "
                    "remain.  The diagnosis names the unit (30 points), the fault (40; 15 for the "
                    "right kind of fault on the right unit), and the onset (30 within a minute, "
                    "falling to 0 at 30 minutes).  Submitting it brings the truth back and gives "
                    "a debrief: the signatures you should have seen, the timeline, and what the "
                    "team would do next.\n\n"
                    "'Quiet faults only' draws only friction growth and gyro bias jumps.  Nothing "
                    "trips, and the trends are the only evidence.  A drill number repeats a drill, "
                    "so a team can work the same one and compare answers."
                ),
                "key_points": [
                    "Unit 30, fault 40, onset 30: dating the onset is the hard part.",
                    "Quiet drills can only be solved from the trends.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Drill #1234\n"
            "───────────────────────────\n"
            "The event log shows, at 1:27:44, FAULT STAR_NO_SOLUTION and a power cycle of the "
            "star tracker; at 1:28:14 the tracker is back in use.\n"
            "Candidates: Sun in the field of view (no: the monitor counts only while the view is "
            "predicted clear); dead unit (no: it came back); latch-up (yes, if the load rose).\n"
            "Trends → load residual, step fit: a step of +1.3 W at 1:25:45, back to 0 at 1:27:44.\n"
            "Diagnosis: star tracker, latch-up, onset 1:25:45 (the residual's step; the fault "
            "event is 119 s late because of its persistence).  Score 100."
        ),
    },
    "lifetime": {
        "title": "Lifetime: Will It Last the Mission?",
        "icon": "⏳",
        "sections": [
            {
                "heading": "Verifying three years without waiting three years",
                "body": (
                    "Lifetime cannot be tested, so it is verified by analysis: measure the wear "
                    "of a representative orbit, then multiply by the number of orbits in the "
                    "mission.  RefSat-6's orbit lasts 94.6 minutes, so 3 years is about 16,700 "
                    "orbits.  Every per-orbit number is multiplied by 16,700: a small error per "
                    "orbit becomes a large one at the end.\n\n"
                    "Damage from cycles of different sizes adds up by Miner's rule: if a cycle of "
                    "a given size can be repeated N times before failure, each one uses 1/N of "
                    "the life.  The life is used up when the shares add to 1.\n\n"
                    "⏳ Lifetime flies three orbits of routine imaging and adds up: battery "
                    "cycles, wheel revolutions and zero crossings, rod duty, and orbit decay.  "
                    "Each figure not from a datasheet (cycle life, bearing life, top speed) is a "
                    "parameter marked assumed: a real analysis takes them from qualification "
                    "tests."
                ),
                "key_points": [
                    "Lifetime = wear per orbit × orbits in the mission (16,700 for 3 years here).",
                    "Miner's rule: each cycle uses 1/N of the life; the shares add.",
                    "Assumed figures must be replaced by qualification data.",
                ],
            },
            {
                "heading": "Batteries: depth of discharge",
                "body": (
                    "A LEO battery charges and discharges every orbit.  Its life depends mainly on "
                    "the depth of discharge (DoD): the share of its capacity used in eclipse.  "
                    "Cycle life falls steeply with depth; a common model is\n\n"
                    "  N(DoD) = N₁₀₀ · DoD^−k\n\n"
                    "With N₁₀₀ = 500 cycles at full depth and k = 2 (assumed, typical of 18650 "
                    "Li-ion cells), a 20% DoD gives 12,500 cycles, fewer than 3 years in LEO, and "
                    "an 8% DoD gives 78,000.  This is why LEO batteries are sized far above the "
                    "eclipse energy: RefSat-6's 77 Wh battery loses 8% per orbit and uses 22% of "
                    "its cycle life in 3 years.\n\n"
                    "Capacity also fades with use, to about 80% at the end of cycle life.  The "
                    "same eclipse energy is then a larger share of a smaller battery, so check "
                    "the lowest charge at the end of life against the level where operations "
                    "stop imaging (40% here).  RefSat-6's: 59%."
                ),
                "key_points": [
                    "LEO batteries cycle every orbit: about 5,500 cycles a year.",
                    "Cycle life rises steeply as the depth of discharge falls.",
                    "Check the end-of-life charge with the faded capacity, not the new one.",
                ],
            },
            {
                "heading": "Reaction wheels: revolutions and zero crossings",
                "body": (
                    "A wheel's bearings wear with revolutions, but in nadir pointing RefSat-6's "
                    "wheels turn slowly (60 to 90 rpm on average): 150 million revolutions in 3 "
                    "years, 3% of an assumed 5-billion-revolution life.\n\n"
                    "Slow is not good either.  A ball bearing runs on a thin oil film that the "
                    "rolling motion builds up.  Near zero speed the film thins, friction rises and "
                    "becomes erratic, and the wheel's torque is least predictable.  Each zero "
                    "crossing is a small disturbance and extra wear.  RefSat-6's wheels cross zero "
                    "up to 4 times per orbit: tens of thousands of times in 3 years.  Many missions "
                    "bias their wheels to a speed well away from zero and let momentum management "
                    "hold it there.\n\n"
                    "Bearing degradation shows first as growing drag, which is why the flight "
                    "software reports a drag estimate.  FDIR tolerates drag up to 5e-5 N·m, so a "
                    "drag trend steeper than 1.9e-9 N·m per hour would trip it before 3 years: "
                    "that is the slope the ground should watch for."
                ),
                "key_points": [
                    "Bearing life is counted in revolutions; slow wheels use little of it.",
                    "Near zero speed the oil film thins: friction rises and torque is erratic.",
                    "A momentum bias keeps wheels away from zero speed.",
                ],
            },
            {
                "heading": "Orbit decay, the solar cycle and the control floor",
                "body": (
                    "Drag lowers a circular orbit at\n\n"
                    "  da/dt = −ρ · (Cd·A/m) · √(μ·a)\n\n"
                    "ρ is the air density, Cd ≈ 2.2, A the area facing the flow, and m the mass.  "
                    "Density rises steeply as the orbit falls, so the decay speeds up.  It also "
                    "follows the Sun: over the 11-year solar cycle, density at 500 km changes by "
                    "a factor of about ten.\n\n"
                    "RefSat-6 in nadir pointing leads with its largest face (0.081 m²; Cd·A/m = "
                    "0.022 m²/kg).  From 500 km at the epoch (January 2027, on the way down from "
                    "the late-2024 maximum), the orbit lasts 3.8 years.  Launched at solar "
                    "maximum it would last 0.8 years; flying the smallest face forward (0.024 m²) "
                    "would give 8.2 years.  The launch date and the attitude matter more than "
                    "any wear item.\n\n"
                    "The mission ends before re-entry.  Aerodynamic torque grows with density, "
                    "and the rods must dump the momentum it adds.  Here the aerodynamic share of "
                    "the disturbance is 6% at 500 km and the rods run at 5% duty, so they reach "
                    "50% duty (ADCS-006's margin) when the density is about 170 times higher: "
                    "near 230 km.  That control floor, not re-entry, ends the mission.  After 3 "
                    "years RefSat-6 is at 384 km, above it."
                ),
                "key_points": [
                    "Decay rate ∝ ρ·Cd·A/m; density rises steeply as the orbit falls.",
                    "The solar cycle changes density about tenfold: the launch date matters.",
                    "The ADCS loses control authority before the orbit decays: the control floor.",
                ],
            },
            {
                "heading": "Disposal: the other side of drag",
                "body": (
                    "Drag ends missions, but it also clears old satellites out of orbit.  Debris "
                    "rules require a satellite in LEO to leave orbit within a set time after its "
                    "mission ends.  The older international guideline (IADC) is 25 years; the US "
                    "FCC has required 5 years for satellites it licenses since 2024.  RefSat-6 "
                    "re-enters 0.8 years after its 3-year mission, and needs no propulsion to "
                    "comply.  A spacecraft in a higher orbit, or flying a low-drag attitude, may "
                    "need a drag sail or a deorbit burn.\n\n"
                    "So the same design choice works both ways: a low-drag attitude would make "
                    "the mission longer and the disposal slower."
                ),
                "key_points": [
                    "Disposal: 5 years (FCC, since 2024) or 25 years (IADC) after the mission.",
                    "More drag shortens the mission and speeds disposal; less does the opposite.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Battery cycle life\n"
            "──────────────────────────────────\n"
            "Eclipse lasts 35 minutes; the load in eclipse is 10.3 W (both from the flown run).\n"
            "  energy per eclipse = 10.3 W × 35/60 h = 6.0 Wh\n"
            "  DoD = 6.0 / 77 Wh = 7.8%   (the flown charge history gives 8.0 to 8.1%)\n"
            "  N(0.08) = 500 × 0.08^−2 = 78,000 cycles\n"
            "  3 years = 16,700 orbits → 16,700 / 78,000 = 21% of the cycle life\n"
            "At end of life: capacity ≈ 1 − 0.2 × 0.21 = 96%; the eclipse takes 8.4%.\n"
            "Halve the battery to 38.5 Wh and DoD doubles to 16%: N = 19,500 cycles, 86% of "
            "the life used, and no margin for a fault or a longer mission."
        ),
    },
}
