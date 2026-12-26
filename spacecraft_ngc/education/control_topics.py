"""
Education topics for Phase 5: PID and LQR pointing, classical loop analysis (margins,
sensitivity, Bode/Nyquist/Nichols), discrete-time control at the flight-software rate,
and the python-control library.  Same shape as content.TOPICS (merged into it there).

Numbers are RefSat-6's (verification.flight_config: I = diag(0.0837, 0.1155, 0.0451)
kg·m²) at the 1 Hz flight-software rate, from control/design.py and
analysis/linear.py, or measured in the simulation as stated.  Measurements comparing
PD, PID, feedforward and LQR were taken with the step 1 PID design (ωn 0.1 rad/s,
ζ 0.7); the Phase 5 gain trade later moved the default to ωn 0.11, ζ 0.5
(design_topics.gain_design), which holds 0.025° in the ADCS-002 run.
"""

CONTROL_TOPICS = {
    "pid_control": {
        "title": "PID Pointing: Integral Action, Anti-Windup and Feedforward",
        "icon": "🎚️",
        "sections": [
            {
                "heading": "The PD floor",
                "body": (
                    "A PD law is a spring and a damper: τ = −Kp·θ − Kd·ω.  Against a constant "
                    "disturbance torque d, the spacecraft settles where the spring balances it:\n\n"
                    "  Kp·θ = d   →   θ_ss = d / Kp\n\n"
                    "On RefSat-6 the disturbance is mostly the residual magnetic dipole, about "
                    "1.7e-6 N·m RMS.  With the Phase 2 PD gain (1e-3 N·m/rad) that is 1.7e-3 rad, "
                    "0.10°.  The one-orbit hold measured 0.118° (3σ) against a 0.1° requirement "
                    "(ADCS-002), and the same floor failed the 30° slew (ADCS-005).\n\n"
                    "Raising Kp lowers the floor but raises the bandwidth, which brings in more "
                    "sensor noise and eats into the margin the 1 Hz sampling leaves.  The fix is to "
                    "give the controller a memory."
                ),
                "key_points": [
                    "PD against a constant torque d leaves θ = d/Kp: a spring needs a deflection to push.",
                    "RefSat-6's PD floor is 0.10°, from the residual dipole.",
                    "A stiffer spring trades the floor for noise and stability margin.",
                ],
            },
            {
                "heading": "Integral action",
                "body": (
                    "Add a term that sums the error:\n\n"
                    "  τ = −Kp·θ − Ki·z − Kd·ω,     z = ∫θ dt\n\n"
                    "While any error remains, z keeps growing, so the torque keeps growing.  The "
                    "loop only comes to rest when θ = 0, and then Ki·z supplies the −d that the "
                    "spring used to.  In transfer-function terms the controller has a pole at "
                    "s = 0, so the loop gain is infinite at zero frequency and the steady error to "
                    "a constant disturbance is zero (the final value theorem).  A loop with one "
                    "such integrator is called type 1 for disturbances.\n\n"
                    "The cost is phase: an integrator adds 90° of lag at low frequency.  Keep the "
                    "integral's corner well below the crossover (here a quarter of ωn) and the "
                    "phase margin barely moves.\n\n"
                    "On RefSat-6 the hold improves from 0.118° (PD) to 0.029° (PID), measured "
                    "over one orbit with perfect knowledge and every disturbance.  These comparisons "
                    "use the first PID design, ωn = 0.1 rad/s and ζ = 0.7.  The gain trade (Gain "
                    "Design topic) later chose ωn = 0.11, ζ = 0.5 as the default."
                ),
                "key_points": [
                    "The integral keeps pushing until the error is zero, then holds the torque.",
                    "An integrator gives infinite low-frequency gain: zero steady error to a constant torque.",
                    "Keep the integral corner well below crossover, or it costs phase margin.",
                ],
            },
            {
                "heading": "Designing the gains by pole placement",
                "body": (
                    "One axis, I·θ̈ = τ, with the PID law gives the closed loop\n\n"
                    "  I·s³ + Kd·s² + Kp·s + Ki = 0\n\n"
                    "Choose where the three poles go: a damped pair (ωn, ζ) for the response and a "
                    "real pole at p for the integral.  Match the coefficients of "
                    "I·(s² + 2ζωn·s + ωn²)(s + p):\n\n"
                    "  Kd = I(2ζωn + p)\n"
                    "  Kp = I(ωn² + 2ζωn·p)\n"
                    "  Ki = I·ωn²·p\n\n"
                    "Scaling by the inertia matrix gives every axis the same poles; the gains "
                    "become matrices (Kp = I·kp and so on), and the flight software multiplies "
                    "matrix by vector.  The ground chooses ωn, ζ and p; the flight software never "
                    "sees them, only the matrices (control/design.py → FswParams wp_Kp, wp_Ki, "
                    "wp_Kd).\n\n"
                    "Choosing ωn.  Faster is stiffer against disturbances, but crossover must "
                    "stay well below the sample rate and the sensor noise.  RefSat-6 uses "
                    "ωn = 0.1 rad/s (a 16 s period response) at 1 Hz."
                ),
                "key_points": [
                    "Match I·s³ + Kd·s² + Kp·s + Ki to the polynomial with the poles you want.",
                    "Inertia-scaled gains give identical poles on every axis.",
                    "The flight software holds gain matrices; the design choices stay on the ground.",
                ],
            },
            {
                "heading": "Anti-windup",
                "body": (
                    "The integral is a store of torque.  It goes wrong when the error is large for "
                    "reasons the integral cannot fix:\n\n"
                    "  • a capture or a large slew: the error is big but temporary, and summing it "
                    "stores a torque the loop must later unwind, with overshoot;\n"
                    "  • saturated wheels: the command is not being delivered, so the error persists "
                    "and the sum keeps growing (classic windup).\n\n"
                    "The flight software uses three guards, all uplinked parameters:\n\n"
                    "  1. Integration zone: sum only while |θ| < i_zone (1°).\n"
                    "  2. Conditional integration: pause while |τ| exceeds the wheels' torque "
                    "limit.\n"
                    "  3. Cap: if |Ki·z| > i_max (1e-4 N·m), scale z down.\n\n"
                    "Bumpless transfer is the same idea across mode changes.  The integral holds "
                    "the torque that balances the disturbances, and a change from nadir to "
                    "inertial pointing does not change that torque much.  So the mode manager "
                    "keeps the pointing controller between pointing modes and starts a fresh one "
                    "only when it enters pointing from sun-safe, detumble or calibration.  The "
                    "first Phase 5 version reset it on every mode change, and the 30° slew check "
                    "showed a minute-long 0.09° error while the integral relearned."
                ),
                "key_points": [
                    "Windup: summing an error the loop cannot remove stores torque that later overshoots.",
                    "Guards: integrate only small errors, pause when saturated, cap the stored torque.",
                    "Bumpless transfer: keep the integral across changes that do not change the disturbance.",
                ],
            },
            {
                "heading": "Feedforward",
                "body": (
                    "The integral learns a disturbance only after it has caused an error.  When "
                    "the flight software can predict a torque, it can cancel it at once:\n\n"
                    "  • Gravity gradient: τ_gg = (3μ/r³)·r̂ × (I·r̂), from the GNSS position, the "
                    "attitude and the inertia.\n"
                    "  • Residual dipole: τ = m̂ × B, with m̂ measured on the ground (a magnetic "
                    "test) and B from the magnetometer.\n\n"
                    "The command subtracts the prediction: τ_ff = −(τ_gg + m̂ × B).  Feedforward "
                    "adds no lag and needs no error to act.  It is only as good as the model: "
                    "a wrong m̂ is a new disturbance, which the integral then removes.  The two "
                    "work together: feedforward for what you know, integral for what you do not.\n\n"
                    "Measured on RefSat-6 (one orbit, perfect knowledge): PID 0.029°; PID with "
                    "both feedforward terms and a correct dipole 0.0098°.  Both are off by default; "
                    "turn them on in the Mission panel, under the mode manager's guidance settings."
                ),
                "key_points": [
                    "Feedforward cancels a predicted torque before it causes an error.",
                    "It is only as good as its model; the integral removes what the model misses.",
                    "Telemetry reports tau_int and tau_ff so the ground can see what each supplies.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: PID gains for RefSat-6's x axis\n"
            "────────────────────────────────────────────────\n"
            "Ixx = 0.0837 kg·m².  Choose ωn = 0.1 rad/s, ζ = 0.7, p = 0.25·ωn = 0.025 rad/s.\n\n"
            "  Kd = I(2ζωn + p)     = 0.0837 × (0.14 + 0.025)       = 1.38e-2 N·m·s/rad\n"
            "  Kp = I(ωn² + 2ζωn·p) = 0.0837 × (0.01 + 0.0035)      = 1.13e-3 N·m/rad\n"
            "  Ki = I·ωn²·p         = 0.0837 × 0.01 × 0.025         = 2.09e-5 N·m/(rad·s)\n\n"
            "Check the poles: roots of 0.0837 s³ + 0.0138 s² + 0.00113 s + 2.09e-5\n"
            "  = −0.07 ± 0.0714j (ωn 0.1, ζ 0.7) and −0.025.  ✓\n\n"
            "What the integral must supply: d = 1.7e-6 N·m, so Ki·z = 1.7e-6 and\n"
            "  z = 0.081 rad·s.  The cap i_max = 1e-4 N·m is 60× that: it guards against\n"
            "  windup without limiting normal operation.\n\n"
            "Rate limit: the proportional torque is capped at p_limit = σmin(Kd)·ω_max,\n"
            "so a large error asks for a steady 0.5 °/s slew, not a fast spin:\n"
            "  p_limit = 0.0074 (z axis Kd) × 0.0087 rad/s = 6.5e-5 N·m."
        ),
    },

    "lqr_control": {
        "title": "LQR: Choosing Gains by What You Care About",
        "icon": "⚖️",
        "sections": [
            {
                "heading": "From poles to costs",
                "body": (
                    "Pole placement asks: where should the poles be?  The Linear Quadratic "
                    "Regulator asks a question closer to the job: how much do I care about "
                    "pointing error compared with torque?\n\n"
                    "For a linear system x[k+1] = A·x[k] + B·u[k], LQR finds the state feedback "
                    "u = −K·x that minimizes\n\n"
                    "  J = Σ ( xᵀQx + uᵀRu )\n\n"
                    "Q weights the states (errors), R the control effort.  The answer comes from "
                    "the discrete algebraic Riccati equation, solved once on the ground:\n\n"
                    "  P = AᵀPA − AᵀPB (R + BᵀPB)⁻¹ BᵀPA + Q,     K = (R + BᵀPB)⁻¹ BᵀPA\n\n"
                    "The flight software runs the same u = −K·x as the PID: LQR is a way of "
                    "choosing the gains, not a different controller."
                ),
                "key_points": [
                    "LQR minimizes a weighted sum of squared error and squared torque.",
                    "The Riccati equation is solved on the ground; the flight code just multiplies by K.",
                    "Same flight law as PID: only the gain design differs.",
                ],
            },
            {
                "heading": "The pointing state and Bryson's rule",
                "body": (
                    "For pointing with integral action the state per axis is x = [z, θ, ω]: the "
                    "error integral, the error and the rate.  All three axes together give nine "
                    "states and three torques, and K splits into [Ki | Kp | Kd].\n\n"
                    "Bryson's rule makes Q and R readable: weight each quantity by one over the "
                    "square of its largest acceptable value.\n\n"
                    "  Q = diag(1/z_max², 1/θ_max², 1/ω_max²),    R = 1/τ_max²\n\n"
                    "RefSat-6 uses θ_max = 0.1° (the requirement), ω_max = 0.02 °/s, z_max = "
                    "3 °·s and τ_max = 3e-6 N·m.  Lowering τ_max says torque is expensive, so "
                    "the loop is softer; raising it buys a stiffer loop.\n\n"
                    "With the same weights on every axis, the lightest axis (z, 0.045 kg·m²) "
                    "comes out fastest: ωn 0.18 rad/s against 0.12 on y.  LQR spends torque "
                    "where it buys the most error reduction.  Pole placement scaled by inertia "
                    "gives every axis the same poles instead.  Neither is wrong; they answer "
                    "different questions."
                ),
                "key_points": [
                    "Bryson's rule: weight = 1 / (largest acceptable value)².",
                    "Torque weight sets stiffness: cheaper torque gives a faster, stiffer loop.",
                    "Equal weights make light axes faster: LQR balances effort, not pole locations.",
                ],
            },
            {
                "heading": "Designing in discrete time",
                "body": (
                    "The flight software runs at a fixed step, so the design is done on the "
                    "discrete model at that step (control.dlqr), not the continuous one.  The "
                    "plant is discretized with a zero-order hold, which is exact for a torque "
                    "held constant over the step.  The integral row is replaced by the code's "
                    "own update, z[k+1] = z[k] + dt·θ[k], so the model is the code.\n\n"
                    "A continuous LQR loop has guaranteed margins: at least 60° of phase margin, "
                    "gain may rise without limit and fall by half.  Those guarantees assume "
                    "measuring the full state instantly and continuously.  Sampling, the hold, "
                    "and an estimator in the loop remove them, so the margins must be checked "
                    "(Learn: Loop Shaping).  At 1 Hz RefSat-6's LQR loop has 59.6° of phase "
                    "margin and 15.7 dB of gain margin on its fastest axis.\n\n"
                    "Measured on RefSat-6 (one orbit, perfect knowledge): LQR 0.0167° (3σ), "
                    "against PID 0.029°.  LQR's gains are higher: it was told 0.1° matters more "
                    "than a few micro-newton-metres of torque."
                ),
                "key_points": [
                    "Design at the flight step with a zero-order-hold model; match the code's integrator.",
                    "LQR's guaranteed margins assume continuous full-state feedback: check them anyway.",
                    "Gains change with the rate: re-run the design when the flight-software rate changes.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: what the weights mean\n"
            "─────────────────────────────────────\n"
            "Per axis, Q = diag(1/z², 1/θ², 1/ω²) with\n"
            "  θ_max = 0.1°    = 1.75e-3 rad  → weight 3.3e5\n"
            "  ω_max = 0.02°/s = 3.5e-4 rad/s → weight 8.2e6\n"
            "  z_max = 3°·s    = 5.2e-2 rad·s → weight 3.6e2\n"
            "  R: τ_max = 3e-6 N·m             → weight 1.1e11\n\n"
            "Resulting gains (1 Hz), x / y / z:\n"
            "  Kp = 2.10e-3 / 2.22e-3 / 1.88e-3 N·m/rad\n"
            "  Ki = 5.04e-5 / 5.14e-5 / 4.77e-5 N·m/(rad·s)\n"
            "  Kd = 2.00e-2 / 2.37e-2 / 1.47e-2 N·m·s/rad\n\n"
            "Nearly equal Kp across axes with unequal inertia: the closed-loop\n"
            "frequency √(Kp/I) is highest on the light z axis.\n\n"
            "Try it: Control panel → LQR Pointing (reaction wheels); halve 'Acceptable torque'\n"
            "and run Linear Analysis.  Crossover falls, margins grow, the hold error rises."
        ),
    },

    "loop_shaping": {
        "title": "Loop Analysis: Margins, Sensitivity, Bode, Nyquist, Nichols",
        "icon": "∿",
        "sections": [
            {
                "heading": "Breaking the loop",
                "body": (
                    "A closed loop is judged by opening it.  Cut the loop at the plant input, "
                    "inject a signal, and follow it round: through the plant P (torque to "
                    "attitude and rate) and back through the controller C.  The product is the "
                    "loop transfer function\n\n"
                    "  L = C·P\n\n"
                    "Every closed-loop property follows from L:\n\n"
                    "  S = 1/(1 + L)     sensitivity: how much a disturbance or a model error is "
                    "amplified;\n"
                    "  T = L/(1 + L)     complementary sensitivity: how closely the output follows "
                    "a command;\n"
                    "  θ/d = P_θ·S       the pointing error a disturbance torque leaves.\n\n"
                    "S + T = 1 at every frequency.  Where |L| is large (low frequency), S is "
                    "small: disturbances are rejected.  Where |L| is small (high frequency), T is "
                    "small: sensor noise is ignored.  The crossover, where |L| = 1, divides the "
                    "two.  Loop shaping is choosing where that crossover sits."
                ),
                "key_points": [
                    "L = C·P, the loop opened at the plant input.",
                    "S rejects disturbances where |L| is large; T rejects noise where |L| is small.",
                    "S + T = 1: one cannot be small everywhere the other is.",
                ],
            },
            {
                "heading": "Gain, phase and delay margins",
                "body": (
                    "The loop becomes unstable when L = −1: a signal comes back equal and "
                    "inverted, and the feedback feeds itself.  Margins measure the distance from "
                    "that point.\n\n"
                    "  Gain margin: at the frequency where L's phase is −180°, how much |L| may "
                    "grow before it reaches 1.\n"
                    "  Phase margin: at crossover (|L| = 1), how much extra lag the loop tolerates.\n"
                    "  Delay margin: PM/ωc, the extra time delay that uses up the phase margin.\n\n"
                    "Why margins?  The model is wrong.  Inertia is known to a few percent, wheels "
                    "lag, the estimator filters.  Margins are the room left for what the model "
                    "omits.  NASA Goddard's rule (GSFC-STD-1000 rule 1.30) requires at least "
                    "6 dB of gain margin and 30° of phase margin for rigid-body control, and asks "
                    "for the analysis to include sample-data and delay effects.  RefSat-6 adopts "
                    "it as ADCS-014.\n\n"
                    "With integral action the loop starts near −270° of phase at low frequency, "
                    "so the phase crosses −180° twice.  Below the low crossing, reducing the gain "
                    "destabilizes the loop: there is a gain-reduction margin as well as a "
                    "gain-increase margin.  Such a loop is called conditionally stable.  "
                    "RefSat-6's PID: +21.7 dB / −18.6 dB."
                ),
                "key_points": [
                    "Instability is L = −1; margins measure the distance from it.",
                    "GSFC-STD-1000 rule 1.30: ≥ 6 dB gain margin, ≥ 30° phase margin, sampling included.",
                    "With an integrator the gain can be too low as well as too high.",
                ],
            },
            {
                "heading": "Peak sensitivity",
                "body": (
                    "Gain and phase margins each test one direction.  The sensitivity peak\n\n"
                    "  Ms = max |S| = 1 / (smallest distance from L to −1)\n\n"
                    "tests every direction at once.  Ms ≤ 2 (6 dB) guarantees at least 6 dB of "
                    "gain margin and 29° of phase margin.  It also says how much the loop "
                    "amplifies disturbances near crossover: some amplification is unavoidable "
                    "(the waterbed effect: lowering |S| in one band raises it in another).\n\n"
                    "RefSat-6's PID has Ms = 0.75 dB: a gentle loop.  LQR's z axis, the fastest, "
                    "has 1.55 dB."
                ),
                "key_points": [
                    "Ms = 1/(distance to −1): one number for robustness in every direction.",
                    "Ms ≤ 2 (6 dB) implies GM ≥ 6 dB and PM ≥ 29°.",
                    "Waterbed effect: pushing |S| down in one band pushes it up in another.",
                ],
            },
            {
                "heading": "Three plots of the same L",
                "body": (
                    "Bode: |L| in dB and phase in degrees against log frequency.  Read crossover "
                    "and margins directly; see the slopes: −40 dB/decade for a double integrator, "
                    "−20 where the derivative term flattens it, −60 at low frequency with the "
                    "integral.\n\n"
                    "Nyquist: L as a curve in the complex plane as frequency sweeps.  Stability "
                    "is about encirclements of −1; margins are the distances from −1.  It is the "
                    "only plot that handles every case (unstable plants, conditionally stable "
                    "loops) without special rules.\n\n"
                    "Nichols: phase on x, gain in dB on y.  The margins are the gaps to the point "
                    "(−180°, 0 dB).  Common in aerospace because gain changes move the curve "
                    "straight up and down.\n\n"
                    "The Frequency Response page draws all three, with the 6 dB and 30° limits "
                    "marked, for each axis."
                ),
                "key_points": [
                    "Bode: read margins and slopes.  Nyquist: count encirclements.  Nichols: gaps to (−180°, 0 dB).",
                    "Double integrator: −40 dB/decade; the derivative term flattens it at crossover.",
                    "All three plot the same L; use whichever makes the question easiest.",
                ],
            },
            {
                "heading": "Checking the model against the simulation",
                "body": (
                    "Linear analysis rests on assumptions: small angles, no saturation, exact "
                    "knowledge, rigid body, decoupled axes.  An analysis is only as credible as "
                    "the evidence that those assumptions hold for the case at hand.\n\n"
                    "Linear Analysis therefore ends with a validation run: the same gains fly a "
                    "0.5° step in the full nonlinear simulation, and the page overlays the linear "
                    "prediction.  On RefSat-6 they agree within 0.2% of the step.  A larger step "
                    "hits the rate limit and the curves part: the linear model no longer applies, "
                    "and the plot shows where."
                ),
                "key_points": [
                    "State a linear model's assumptions; then test them in the full simulation.",
                    "Agreement within 0.2% on a small step: the margins describe the real loop.",
                    "Large steps saturate: there the linear model stops applying.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: RefSat-6 PID at 1 Hz, x axis\n"
            "─────────────────────────────────────────────\n"
            "Crossover ωc = 0.175 rad/s (period 36 s).\n"
            "Phase margin 59.0°  → delay margin 59.0° × π/180 / 0.175 = 5.9 s.\n"
            "  The loop tolerates almost 6 s of extra delay; a star-tracker latency\n"
            "  of 0.2 s uses 2° of it.\n"
            "Gain margin +21.7 dB: the gain could rise 12× before instability.\n"
            "  It is set by the sampling (see Discrete-Time Control).\n"
            "Gain-reduction margin −18.6 dB: halving every gain (−6 dB) is safe;\n"
            "  cutting them to 1/8.5 is not.\n"
            "Peak sensitivity Ms = 0.75 dB (1.09): disturbances near crossover are\n"
            "  amplified by at most 9%.\n"
            "Requirement ADCS-014: ≥ 6 dB, ≥ 30°.  PASS on every axis at every\n"
            "  offered rate (0.5 to 10 Hz)."
        ),
    },

    "discrete_control": {
        "title": "Discrete-Time Control and the Flight-Software Rate",
        "icon": "⏱️",
        "sections": [
            {
                "heading": "Sample, compute, hold",
                "body": (
                    "Flight software runs in steps.  Each step it reads the sensors, computes a "
                    "command and sends it; the wheels hold that torque until the next step.  "
                    "This is a zero-order hold (ZOH).\n\n"
                    "On average the held torque is half a step late: a ZOH behaves like a delay "
                    "of dt/2, which costs phase ω·dt/2 at frequency ω.  At RefSat-6's crossover "
                    "(0.175 rad/s) and 1 Hz that is 5°.  At 0.5 Hz it is 10°.\n\n"
                    "Nothing above the Nyquist frequency π/dt (3.14 rad/s at 1 Hz) can be "
                    "controlled or even seen correctly: faster signals alias onto slower ones.  "
                    "A rule of thumb puts the sample rate at 10 to 30 times the crossover "
                    "frequency.  RefSat-6 runs at 36× (6.28 / 0.175)."
                ),
                "key_points": [
                    "A zero-order hold acts like a half-step delay: phase lag ω·dt/2.",
                    "Nothing above π/dt can be controlled; sample at 10–30× crossover.",
                    "Slower flight software means less phase margin at the same gains.",
                ],
            },
            {
                "heading": "Where the gain margin comes from",
                "body": (
                    "In continuous time a PD loop on a rigid body never reaches −180° of phase "
                    "above crossover, so its gain margin is infinite.  Sampled, it does: at the "
                    "Nyquist frequency (z = −1) the held plant is real and negative, and\n\n"
                    "  L(−1) = −Kd·dt / (2I)     →     GM = 2I / (Kd·dt)\n\n"
                    "Halving the rate halves the margin (−6 dB).  RefSat-6's PID:\n\n"
                    "  10 Hz  +41.7 dB      2 Hz  +27.7 dB\n"
                    "   5 Hz  +35.7 dB      1 Hz  +21.7 dB      0.5 Hz  +15.7 dB\n\n"
                    "This is why the rate is a design parameter, and why ADCS-014 checks every "
                    "rate the simulator offers.  Set it per run in the Control panel → "
                    "Flight software → Rate.  The LQR gains are recomputed for the new step; the PID "
                    "pole placement is continuous-time and keeps its gains."
                ),
                "key_points": [
                    "Sampling creates a −180° crossing at the Nyquist frequency.",
                    "For PD/PID on a rigid body, GM = 2I/(Kd·dt): halve the rate, lose 6 dB.",
                    "The flight-software rate is a control design parameter, not just a CPU budget.",
                ],
            },
            {
                "heading": "The reference must move the way the body can",
                "body": (
                    "Guidance hands the controller a reference attitude, rate and acceleration "
                    "each step.  Under a zero-order hold the body's rate changes linearly over "
                    "the step, from ω to ω + ω̇·dt, so the body turns by the average rate.  A "
                    "reference must do the same:\n\n"
                    "  • report the start-of-step rate (what the gyro reads now);\n"
                    "  • turn by the average of the start and end rates.\n\n"
                    "The Phase 4 guidance reported the end-of-step rate and turned by it.  The "
                    "reference then led the body by ω̇·dt²/2 every accelerating step: 0.025° a "
                    "step at 0.05 °/s², a quarter of a degree over a 10 s brake.  The controller "
                    "chased it, and the 30° slew settled with a 0.2° overshoot.  The bug was "
                    "invisible in continuous-time thinking and obvious once written in steps.\n\n"
                    "The braking rule had the same flaw.  The continuous rule, ω = √(2α·θ), "
                    "ignores that braking happens in steps and stops up to rate·dt/2 short.  The "
                    "discrete rule solves v²/(2α) + v·dt/2 = θ − ω·dt/2 for the end-of-step rate v."
                ),
                "key_points": [
                    "A discrete reference must be one the discrete plant can follow exactly.",
                    "Report the start-of-step rate; integrate attitude with the average rate.",
                    "Continuous formulas in discrete code are a common source of small, persistent errors.",
                ],
            },
            {
                "heading": "The order of operations",
                "body": (
                    "In code, 'integrate the error' has two possible orders:\n\n"
                    "  use z, then update it:  τ uses z[k];   z[k+1] = z[k] + dt·θ[k]   (forward Euler)\n"
                    "  update z, then use it:  z[k] = z[k−1] + dt·θ[k];   τ uses z[k]   (backward Euler)\n\n"
                    "Both work, but they are different controllers, and the design model must "
                    "match the code.  RefSat-6 uses the first; control/design.py builds the same "
                    "update into the LQR model, and analysis/linear.py into the loop model.  "
                    "The C++ flight software matches it to 1e-9 (SIM-004).  Writing the update "
                    "after its use is a convention worth keeping: the command never depends on "
                    "the measurement through a path the model omitted."
                ),
                "key_points": [
                    "Forward and backward Euler integrators are different controllers.",
                    "The design model, the analysis model and both flight codes use one order.",
                    "Back-to-back testing catches an order mismatch between languages.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: is 0.5 Hz fast enough?\n"
            "──────────────────────────────────────\n"
            "PID x axis, Kd = 1.38e-2, I = 0.0837, dt = 2 s:\n"
            "  GM = 2I/(Kd·dt) = 0.1674 / 0.0276 = 6.06  → 15.7 dB   (≥ 6 dB ✓)\n"
            "  Hold lag at crossover: 0.175 × 2/2 = 0.175 rad = 10°\n"
            "  Phase margin 54.4° (59.0° at 1 Hz)                   (≥ 30° ✓)\n"
            "  Crossover / Nyquist = 0.175 / 1.57 = 11%: still well separated.\n\n"
            "So 0.5 Hz passes ADCS-014.  What it costs is not stability but\n"
            "disturbance rejection between steps and the knowledge filter's\n"
            "update rate.  Try it: set Flight-software rate to 0.5 Hz, run Linear\n"
            "Analysis, and compare the Nichols plot with 1 Hz."
        ),
    },

    "python_control": {
        "title": "Control Analysis with python-control",
        "icon": "🐍",
        "sections": [
            {
                "heading": "What the library does",
                "body": (
                    "python-control is an open-source Python library for linear control "
                    "analysis and design, modelled on MATLAB's Control System Toolbox.  "
                    "Industry GNC teams mostly use MATLAB, and the calls carry over almost one "
                    "for one, so learning one teaches the other.\n\n"
                    "The objects are state-space systems (ct.ss) and transfer functions (ct.tf), "
                    "continuous or discrete (give a time step).  Systems combine with * (series), "
                    "ct.feedback and ct.parallel.  Analysis functions take a system and return "
                    "numbers or plots.\n\n"
                    "This simulator uses it in two places.  control/design.py discretizes the "
                    "plant (ct.c2d) and solves the LQR (ct.dlqr).  analysis/linear.py builds the "
                    "loop and finds margins (ct.stability_margins) and frequency responses."
                ),
                "key_points": [
                    "ct.ss / ct.tf build systems; a time step makes them discrete.",
                    "Series with *, feedback with ct.feedback.",
                    "The calls mirror MATLAB's Control System Toolbox.",
                ],
            },
            {
                "heading": "The loop in five lines",
                "body": (
                    "From analysis/linear.py, one axis at the flight step dt:\n\n"
                    "  P = ct.ss([[1, dt], [0, 1]], [[dt²/(2I)], [dt/I]], np.eye(2), 0, dt)\n"
                    "      # torque → [θ, ω], zero-order hold of I·θ̈ = u (exact)\n"
                    "  C = ct.ss([[1]], [[dt, 0]], [[Ki]], [[Kp, Kd]], dt)\n"
                    "      # [θ, ω] → torque; state z, z[k+1] = z[k] + dt·θ[k]\n"
                    "  L = C * P\n"
                    "      # series: P first, then C (the product reads right to left)\n"
                    "  gm, pm, sm, wpc, wgc, wms = ct.stability_margins(L, returnall=True)\n"
                    "  H = L(np.exp(1j * w * dt))          # L on the unit circle at frequencies w\n\n"
                    "Margins come back as plain ratios (convert gain margin to dB with "
                    "20·log10) and phase in degrees.  returnall=True returns every crossing, "
                    "which matters for a conditionally stable loop with two −180° crossings."
                ),
                "key_points": [
                    "Model the plant with its zero-order hold; model the controller as the code runs it.",
                    "C * P means P then C; the order matters for multi-input systems.",
                    "returnall=True: a loop with an integrator has more than one phase crossing.",
                ],
            },
            {
                "heading": "Traps met in this project",
                "body": (
                    "  • A crossing at the Nyquist frequency.  The sampled loop's −180° crossing "
                    "sits exactly at z = −1, the end of the frequency range, and the margin "
                    "routine can miss it, reporting infinite gain margin.  linear.py evaluates "
                    "L(−1) directly.\n"
                    "  • An unused state.  A PD controller written with an integrator state and "
                    "Ki = 0 leaves an uncontrollable pole at z = 1.  The math still works but "
                    "evaluating at z = 1 divides by zero.  Build the controller without the state.\n"
                    "  • Asymptotic crossings.  A double integrator's phase approaches −180° at "
                    "low frequency, and the solver may report a meaningless margin of −180 dB "
                    "there.  Discard crossings far below crossover.\n"
                    "  • Optional back ends.  Some functions (zeros of non-square systems, faster "
                    "frequency responses) need the slycot package.  Without it they fall back or "
                    "raise; this project avoids them.\n\n"
                    "The general lesson: check every number a tool reports against a hand "
                    "estimate.  GM = 2I/(Kd·dt) caught the first trap here."
                ),
                "key_points": [
                    "Check tool output against a hand estimate: the tool can miss a crossing.",
                    "Do not leave unused states in a model: they create poles that are not there.",
                    "Know which functions need optional back ends.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: margins for RefSat-6's x axis by hand and by library\n"
            "────────────────────────────────────────────────────────────────────\n"
            ">>> import control as ct, numpy as np\n"
            ">>> I, dt = 0.0837, 1.0\n"
            ">>> Kp, Ki, Kd = 1.13e-3, 2.09e-5, 1.38e-2\n"
            ">>> P = ct.ss([[1, dt], [0, 1]], [[dt*dt/(2*I)], [dt/I]], np.eye(2), np.zeros((2, 1)), dt)\n"
            ">>> C = ct.ss([[1.0]], [[dt, 0.0]], [[Ki]], [[Kp, Kd]], dt)\n"
            ">>> L = C * P\n"
            ">>> abs(complex(np.squeeze(L(-1.0))))    # at the Nyquist frequency\n"
            "0.0824\n"
            ">>> 20 * np.log10(1 / 0.0824)\n"
            "21.7                        # dB: matches 2I/(Kd·dt) = 12.1\n"
            ">>> ct.stability_margins(L, returnall=True)[1]\n"
            "array([59.004])             # phase margin, degrees\n\n"
            "Same numbers as the Frequency Response page and ADCS-014."
        ),
    },
}
