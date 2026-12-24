"""
Education topics for Phase 5 step 4: actuator sizing with phase margins, gain design for
pointing accuracy, and the design review.  Same shape as content.TOPICS (merged into it there).

Numbers are RefSat-6's flight layout: analysis/sizing.py at Phase B and
analysis/gain_design.py on the 12° strip.
"""

DESIGN_TOPICS = {
    "actuator_sizing": {
        "title": "Actuator Sizing: Demand, Capability and Margin",
        "icon": "⚖",
        "sections": [
            {
                "heading": "Demand comes from requirements",
                "body": (
                    "An actuator is sized by asking what each requirement demands of it, then "
                    "comparing with what the datasheet offers.  For reaction wheels and rods:\n\n"
                    "  slew momentum      h = I_max · ω_slew         (the profile's peak rate)\n"
                    "  slew torque        τ = I_max · α_slew         (the profile's acceleration)\n"
                    "  disturbance momentum   what one orbit of disturbance stores with no dumping\n"
                    "  dumping dipole     m = τ_secular / (η · B_min)\n"
                    "  detumble dipole    B-dot time ∝ 1/m when the rods saturate\n\n"
                    "Use the largest principal inertia: the slew may be about any axis.  Add slew "
                    "and disturbance demands together: nothing stops a slew starting with an orbit "
                    "of momentum already stored.\n\n"
                    "The dumping dipole uses η = 0.5.  Only the part of m perpendicular to B makes "
                    "torque, and the field direction turns over the orbit, so a rod cannot use all "
                    "of its dipole all of the time.  0.5 is a common allowance, an assumption to "
                    "check by simulation (ADCS-007 does)."
                ),
                "key_points": [
                    "Every demand traces to a requirement: slew, disturbance, dumping, detumble.",
                    "Size about the largest inertia; add demands that can happen together.",
                    "Simulate what the formula only estimates.",
                ],
            },
            {
                "heading": "Margin, and why it shrinks by phase",
                "body": (
                    "margin = capability / demand − 1.\n\n"
                    "Early in a project the inertia grows, the disturbances are guesses and the "
                    "requirements move, so a design keeps more margin early and spends it as the "
                    "numbers firm up.  GSFC-STD-1000 rule 1.31 asks for actuator torque and "
                    "momentum margins of 100% in Phase A (concept), 50% in Phase B (preliminary "
                    "design) and 25% in Phase C (detailed design).\n\n"
                    "RefSat-6 at Phase B (Analyses → Sizing):\n\n"
                    "  wheel momentum, slew + disturbance   0.0043 of 0.050 N·m·s   1064%\n"
                    "  wheel torque, slew + disturbance     1.0e-4 of 7e-3 N·m      6671%\n"
                    "  rod dipole, dumping                  0.064 of 0.2 A·m²        211%\n"
                    "  rod dipole, detumble in 3 orbits     0.068 of 0.2 A·m²        193%\n\n"
                    "Every margin is met.  The rods are the tightest item.  The wheels carry over "
                    "ten times the momentum they need, so a review would ask whether a smaller, "
                    "lighter, lower-power wheel would do.  Too much margin costs mass, power and "
                    "money, just as too little costs the mission."
                ),
                "key_points": [
                    "Margin = capability / demand − 1.",
                    "GSFC rule 1.31: 100% / 50% / 25% at Phases A / B / C.",
                    "Excess margin is also a finding: it costs mass, power and money.",
                ],
            },
        ],
        "worked_example": (
            "Slew demand for ADCS-005 (30° in 120 s, settle to 0.1°).\n\n"
            "The flight software's slew profile is limited to 0.5 °/s and 0.05 °/s².\n"
            "  Accelerate to 0.5 °/s:   10 s, 2.5°\n"
            "  Cruise:                  25° / 0.5 °/s = 50 s\n"
            "  Decelerate:              10 s, 2.5°           total 70 s, 50 s left to settle\n"
            "  h = I_max ω = 0.1155 kg·m² × 0.00873 rad/s = 1.0e-3 N·m·s\n"
            "  τ = I_max α = 0.1155 × 8.7e-4 rad/s² = 1.0e-4 N·m\n"
            "One RWP050 holds 0.050 N·m·s and gives 0.007 N·m: the slew uses 2% and 1.4%."
        ),
    },

    "gain_design": {
        "title": "Gain Design for Pointing Accuracy",
        "icon": "🎯",
        "sections": [
            {
                "heading": "Why pointing error has a best bandwidth",
                "body": (
                    "Raise the loop's bandwidth ωn and it rejects disturbances harder: the steady "
                    "error from a torque τ is about τ/Kp, and Kp = I ωn², so it falls as 1/ωn².\n\n"
                    "But the controller acts on the estimate, not the truth.  It cannot tell a "
                    "real error from a noisy estimate of one, so a faster loop follows the "
                    "knowledge noise more faithfully and turns it into real motion.  Pointing "
                    "error (APE) falls with bandwidth, reaches a minimum, then rises.\n\n"
                    "Stability limits the bandwidth from the other side.  A 1 Hz flight-software "
                    "step adds about half a sample of delay, plus the computation, and the discrete "
                    "loop loses phase margin as crossover approaches the Nyquist frequency.  "
                    "ADCS-014's 6 dB / 30° margins cut the search off before that."
                ),
                "key_points": [
                    "More bandwidth: less disturbance error, more knowledge noise passed through.",
                    "The optimum depends on the sensors, not only on the plant.",
                    "Margins bound the search from above.",
                ],
            },
            {
                "heading": "The search (analysis/gain_design.py)",
                "body": (
                    "Each candidate (ωn, ζ, p/ωn) is designed by pole placement, as the ground would "
                    "design it for upload.  The cheap checks go first:\n"
                    "  1. Linear analysis: ADCS-014 margins on every axis (milliseconds).\n"
                    "  2. Survivors fly the 12° imaging strip in parallel, with the same noise seed.\n"
                    "  3. Among those meeting the smear-rate limit (ADCS-015) and relative "
                    "pointing (ADCS-004), the lowest 3σ APE wins.\n\n"
                    "Same noise for every candidate is the method of common random numbers.  The "
                    "difference between two candidates then comes from their gains, not from one "
                    "drawing luckier noise, so a small grid can rank designs that differ by a few "
                    "percent.  The winner should still be checked with fresh noise, as the "
                    "requirement matrix does.\n\n"
                    "What RefSat-6's trade found (27 designs, 4 strips each):\n"
                    "  • APE is lowest near ωn = 0.21 rad/s (ζ 0.5, 0.034°) and rises above it: the "
                    "knowledge-noise turnover, as predicted.\n"
                    "  • RPE and the line-of-sight rate rise steadily with bandwidth, and more "
                    "damping makes them worse (Kd = 2ζωnI amplifies rate noise).  They, not the "
                    "stability margins, cap the bandwidth: every design met ADCS-014.\n"
                    "  • The most accurate design inside 90% of the image limits is ωn = 0.11 rad/s, "
                    "ζ = 0.5.  On 8 fresh noise draws it gave APE 0.057° against 0.063° for the old "
                    "default (ωn 0.10, ζ 0.70), RPE 0.0071° against 0.0079°, and LOS rate "
                    "0.0073 °/s against 0.0069 °/s.  It became the default: 10% more accurate, "
                    "paid for with smear margin (14% → 9%).\n\n"
                    "A first search on one noise draw per design picked ωn = 0.15.  On fresh draws "
                    "its smear rate was 0.0089 °/s, over the limit.  One strip's 3σ is nearly its "
                    "largest sample, so one draw cannot rank designs near a limit: pool several."
                ),
                "key_points": [
                    "Run the cheap test (margins) before the expensive one (simulation).",
                    "Common random numbers: compare designs on the same noise.",
                    "Confirm the winner on noise it was not chosen on.",
                ],
            },
        ],
        "worked_example": (
            "How the disturbance part scales.\n\n"
            "A constant 2e-6 N·m disturbance on the 0.084 kg·m² axis, PD loop:\n"
            "  ωn = 0.05 rad/s:  Kp = 0.084 × 0.05² = 2.1e-4   error = τ/Kp = 9.5e-3 rad = 0.55°\n"
            "  ωn = 0.10 rad/s:  Kp = 8.4e-4                     error = 0.14°\n"
            "  ωn = 0.20 rad/s:  Kp = 3.4e-3                     error = 0.034°\n"
            "Doubling ωn cuts it by 4.  The integral of a PID removes the constant part entirely;\n"
            "what is left is the part that changes faster than the integrator, and the noise."
        ),
    },
}
