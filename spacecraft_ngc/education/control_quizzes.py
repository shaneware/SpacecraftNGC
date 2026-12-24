"""Quiz questions for PID, LQR, loop analysis, discrete control and python-control (merged into QUIZZES)."""

CONTROL_QUIZZES: dict[str, list[dict]] = {
    "pid_control": [
        {
            "text": "A PD loop with Kp = 1e-3 N·m/rad holds against a constant 2e-6 N·m disturbance.  What "
                    "steady pointing error remains?",
            "options": ["A) Zero", "B) 2e-3 rad (0.11°)", "C) 2e-9 rad", "D) It drifts without limit"],
            "answer": 1,
            "explanation": ("The spring must deflect to push: Kp·θ = d, so θ = 2e-6 / 1e-3 = 2e-3 rad.  "
                            "Integral action removes it."),
            "difficulty": "beginner",
        },
        {
            "text": "Why does adding an integral term remove the steady error to a constant disturbance?",
            "options": [
                "A) It makes the loop faster",
                "B) While any error remains the integral keeps growing, so the loop can only rest at zero error",
                "C) It cancels sensor noise",
                "D) It increases the phase margin",
            ],
            "answer": 1,
            "explanation": ("At rest every term must be constant.  The integral is constant only when its input, "
                            "the error, is zero; it then supplies the torque the spring used to."),
            "difficulty": "beginner",
        },
        {
            "text": "Which is NOT one of the flight software's anti-windup guards?",
            "options": [
                "A) Integrate only while the error is inside a zone",
                "B) Pause integration while the commanded torque exceeds the wheels' limit",
                "C) Cap the stored integral torque",
                "D) Reset the integral on every ground command",
            ],
            "answer": 3,
            "explanation": ("Resetting on every command throws away the torque that balances the disturbances.  "
                            "The mode manager keeps the integral between pointing modes (bumpless transfer)."),
            "difficulty": "intermediate",
        },
        {
            "text": "Pole placement for a PID on one axis, I·θ̈ = τ, matches I·s³ + Kd·s² + Kp·s + Ki to "
                    "I(s² + 2ζωn·s + ωn²)(s + p).  What is Ki?",
            "options": ["A) I·ωn²", "B) I·ωn²·p", "C) I·2ζωn·p", "D) I·p"],
            "answer": 1,
            "explanation": ("Expanding, the constant term is I·ωn²·p.  Likewise Kd = I(2ζωn + p) and "
                            "Kp = I(ωn² + 2ζωn·p)."),
            "difficulty": "intermediate",
        },
        {
            "text": "Feedforward cancels the predicted residual-dipole torque, but the ground's dipole estimate "
                    "is 20% wrong.  What happens?",
            "options": [
                "A) The loop becomes unstable",
                "B) The 20% error acts as a smaller disturbance, which the integral removes",
                "C) Pointing is worse than with no feedforward",
                "D) Nothing: feedforward errors do not matter",
            ],
            "answer": 1,
            "explanation": ("Feedforward is outside the feedback loop, so it cannot destabilize it.  A wrong "
                            "prediction leaves a residual disturbance; the integral then supplies the rest."),
            "difficulty": "advanced",
        },
    ],
    "lqr_control": [
        {
            "text": "In LQR, what does lowering the acceptable torque (raising R) do?",
            "options": [
                "A) Makes the loop stiffer",
                "B) Makes torque more expensive, so the loop is softer and slower",
                "C) Has no effect on the gains",
                "D) Removes the integral",
            ],
            "answer": 1,
            "explanation": "The cost trades error against effort; dearer torque buys less of it, so gains fall.",
            "difficulty": "beginner",
        },
        {
            "text": "Bryson's rule sets each LQR weight to:",
            "options": [
                "A) The largest acceptable value",
                "B) One over the largest acceptable value squared",
                "C) The square of the inertia",
                "D) The closed-loop bandwidth",
            ],
            "answer": 1,
            "explanation": ("Weight 1/x_max² makes each term of the cost equal to 1 when that quantity reaches its "
                            "limit, so the weights read as priorities in physical units."),
            "difficulty": "beginner",
        },
        {
            "text": "A continuous-time LQR guarantees at least 60° phase margin.  Why must RefSat-6's LQR loop "
                    "still be checked?",
            "options": [
                "A) The guarantee is only for single-axis systems",
                "B) It assumes instant, continuous full-state feedback; sampling, the hold and the estimator "
                "remove it",
                "C) LQR has no guarantees",
                "D) Python's dlqr is inaccurate",
            ],
            "answer": 1,
            "explanation": ("The guarantee is for continuous full-state feedback at the plant input.  The flight "
                            "loop samples, holds and estimates, each of which adds lag."),
            "difficulty": "intermediate",
        },
        {
            "text": "With equal LQR weights on every axis, why is RefSat-6's z axis the fastest?",
            "options": [
                "A) Its sensors are better",
                "B) Its inertia is smallest, so torque buys the most error reduction there",
                "C) The z wheel is larger",
                "D) Gravity gradient is weakest about z",
            ],
            "answer": 1,
            "explanation": ("LQR balances error against torque.  On the light axis a little torque moves the "
                            "attitude a lot, so the optimum is a faster loop."),
            "difficulty": "intermediate",
        },
    ],
    "loop_shaping": [
        {
            "text": "A loop has 59° of phase margin at a crossover of 0.175 rad/s.  How much extra time delay "
                    "can it tolerate?",
            "options": ["A) 0.6 s", "B) 5.9 s", "C) 59 s", "D) 337 s"],
            "answer": 1,
            "explanation": "Delay margin = PM/ωc = 1.03 rad / 0.175 rad/s = 5.9 s.",
            "difficulty": "intermediate",
        },
        {
            "text": "What does the sensitivity function S = 1/(1 + L) tell you?",
            "options": [
                "A) How fast the loop responds to commands",
                "B) How much a disturbance or model error is amplified or reduced at each frequency",
                "C) The sensor noise level",
                "D) The actuator saturation limit",
            ],
            "answer": 1,
            "explanation": ("Where |S| < 1 feedback reduces a disturbance; where |S| > 1 it amplifies it.  Its "
                            "peak Ms measures robustness in every direction at once."),
            "difficulty": "beginner",
        },
        {
            "text": "A PID loop on a rigid body reports a gain-reduction margin of −18.6 dB.  What does that mean?",
            "options": [
                "A) The loop is unstable",
                "B) Cutting every gain by more than a factor of about 8.5 destabilizes the loop",
                "C) The gain must be increased by 18.6 dB",
                "D) The loop has no integral",
            ],
            "answer": 1,
            "explanation": ("With an integrator the phase starts near −270° and crosses −180° on the way up.  "
                            "Below that crossing, too little gain is unstable: a conditionally stable loop."),
            "difficulty": "advanced",
        },
        {
            "text": "GSFC-STD-1000 rule 1.30 requires, for rigid-body attitude control:",
            "options": [
                "A) 3 dB gain margin and 20° phase margin",
                "B) 6 dB gain margin and 30° phase margin",
                "C) 12 dB gain margin and 45° phase margin",
                "D) Only that the closed loop is stable",
            ],
            "answer": 1,
            "explanation": ("6 dB lets the loop gain double before instability; 30° tolerates extra lag.  The rule "
                            "also asks flexible modes to stay 12 dB below 0 dB and the analysis to include "
                            "sampling and delay."),
            "difficulty": "beginner",
        },
    ],
    "discrete_control": [
        {
            "text": "A zero-order hold behaves approximately like what?",
            "options": ["A) A gain of 2", "B) A delay of half a step", "C) A low-pass filter at Nyquist",
                        "D) An integrator"],
            "answer": 1,
            "explanation": ("The held value is on average half a step old, so the hold adds phase lag ω·dt/2: "
                            "5° at 0.175 rad/s and 1 Hz."),
            "difficulty": "beginner",
        },
        {
            "text": "For a PD or PID loop on a rigid body, the sampled gain margin is 2I/(Kd·dt).  The flight "
                    "software rate is halved.  What happens to the gain margin?",
            "options": ["A) It doubles (+6 dB)", "B) It halves (−6 dB)", "C) No change", "D) It becomes infinite"],
            "answer": 1,
            "explanation": "dt doubles, so the margin halves: 21.7 dB at 1 Hz, 15.7 dB at 0.5 Hz.",
            "difficulty": "intermediate",
        },
        {
            "text": ("Guidance reports the end-of-step rate and advances the reference attitude by that rate.  "
                     "The wheels hold a constant torque for the step.  What goes wrong during an acceleration?"),
            "options": [
                "A) Nothing",
                "B) The reference leads the body by ω̇·dt²/2 each step, and the error accumulates",
                "C) The wheels saturate",
                "D) The estimator diverges",
            ],
            "answer": 1,
            "explanation": ("Under a hold the body turns by the average rate.  A reference turning by the end rate "
                            "gets ahead by ω̇·dt²/2 per step: a quarter degree over a 10 s brake at 0.05 °/s²."),
            "difficulty": "advanced",
        },
        {
            "text": "Why must the LQR design model use the same integrator update order as the flight code?",
            "options": [
                "A) It does not need to",
                "B) Forward and backward Euler integrators are different controllers, so the designed "
                "margins would describe a different loop",
                "C) To save memory",
                "D) Only the C++ needs to match",
            ],
            "answer": 1,
            "explanation": ("Using z before or after updating it changes the loop by one step of delay on the "
                            "integral path.  Design, analysis and both flight codes all use one order."),
            "difficulty": "intermediate",
        },
    ],
    "python_control": [
        {
            "text": "In python-control, L = C * P with P the plant and C the controller means:",
            "options": [
                "A) C first, then P",
                "B) P first, then C: the product reads right to left, like matrix multiplication",
                "C) C and P in parallel",
                "D) Feedback of C around P",
            ],
            "answer": 1,
            "explanation": "Series connection: the input enters P, P's output enters C.  Order matters for MIMO.",
            "difficulty": "beginner",
        },
        {
            "text": "stability_margins reports infinite gain margin for a sampled PD loop.  Hand analysis gives "
                    "2I/(Kd·dt).  What is the likely cause?",
            "options": [
                "A) The hand analysis is wrong",
                "B) The −180° crossing sits exactly at the Nyquist frequency, the end of the range, and was missed",
                "C) PD loops have infinite gain margin when sampled",
                "D) slycot is not installed",
            ],
            "answer": 1,
            "explanation": ("At z = −1 the held plant is real and negative.  Evaluate L(−1) directly; always "
                            "check a tool's numbers against a hand estimate."),
            "difficulty": "intermediate",
        },
        {
            "text": "Which call designs a discrete-time LQR at the flight step?",
            "options": ["A) ct.lqr on the continuous model", "B) ct.dlqr on the c2d (zero-order hold) model",
                        "C) ct.place", "D) ct.feedback"],
            "answer": 1,
            "explanation": ("Discretize with ct.c2d(sys, dt, 'zoh'), then solve the discrete Riccati equation "
                            "with ct.dlqr.  The gains then belong to that dt."),
            "difficulty": "beginner",
        },
    ],
}
