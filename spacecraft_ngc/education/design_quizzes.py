"""Quiz questions for actuator sizing and gain design (merged into QUIZZES)."""

DESIGN_QUIZZES: dict[str, list[dict]] = {
    "actuator_sizing": [
        {
            "text": "A wheel holds 0.05 N·m·s and the demand is 0.02 N·m·s.  What is the margin, and is it enough at Phase B?",
            "options": ["A) 40%, no", "B) 150%, yes", "C) 250%, yes", "D) 60%, yes"],
            "answer": 1,
            "explanation": "margin = capability / demand − 1 = 0.05 / 0.02 − 1 = 150%, above Phase B's 50%.",
            "difficulty": "beginner",
        },
        {
            "text": "Why does GSFC rule 1.31 ask for more margin in Phase A than in Phase C?",
            "options": [
                "A) Phase A hardware is weaker",
                "B) Early on the inertia, disturbances and requirements are uncertain; margin covers what is not yet known",
                "C) Phase C uses better software",
                "D) To make the reviews shorter",
            ],
            "answer": 1,
            "explanation": "Margin is spent as the design firms up: 100% at concept, 50% at preliminary design, 25% at detail.",
            "difficulty": "beginner",
        },
        {
            "text": "Which inertia should size the slew momentum h = I ω?",
            "options": ["A) The smallest principal inertia", "B) The mean of the three", "C) The largest principal inertia",
                        "D) Whichever axis the first slew uses"],
            "answer": 2,
            "explanation": "A slew can be about any axis; the largest inertia needs the most momentum for the same rate.",
            "difficulty": "intermediate",
        },
        {
            "text": "RefSat-6's wheels show over 1000% momentum margin.  Is that good?",
            "options": [
                "A) Yes: more margin is always better",
                "B) It is a finding: a smaller wheel could save mass, power and cost",
                "C) No: it means the wheels will saturate",
                "D) It means the disturbance model is wrong",
            ],
            "answer": 1,
            "explanation": "A review asks about excess margin as well as shortfalls; margin has a price.",
            "difficulty": "intermediate",
        },
        {
            "text": "Why is the dumping dipole sized with η = 0.5, m = τ_secular / (η·B_min)?",
            "options": [
                "A) Rods only work half the orbit",
                "B) Only the part of m perpendicular to B makes torque, and B turns over the orbit",
                "C) The magnetometer is noisy",
                "D) It is required by the ICD",
            ],
            "answer": 1,
            "explanation": "τ = m × B: a dipole along B gives nothing.  0.5 is an allowance to be checked by simulation.",
            "difficulty": "advanced",
        },
    ],
    "gain_design": [
        {
            "text": "Why does absolute pointing error stop improving, then get worse, as the loop bandwidth rises?",
            "options": [
                "A) The wheels saturate",
                "B) The controller acts on the noisy estimate; a faster loop turns more knowledge noise into real motion",
                "C) Gravity gradient grows with bandwidth",
                "D) It does not: more bandwidth is always better",
            ],
            "answer": 1,
            "explanation": "Disturbance error falls as 1/ωn², but the noise passed through rises with ωn: there is a best bandwidth.",
            "difficulty": "intermediate",
        },
        {
            "text": "Why are the margins checked before any candidate is simulated?",
            "options": [
                "A) Simulations cannot run unstable loops",
                "B) Linear analysis takes milliseconds; a candidate that fails ADCS-014 needs no simulation",
                "C) The margins change the noise",
                "D) It is alphabetical",
            ],
            "answer": 1,
            "explanation": "Order the checks by cost: cheap filters first, expensive evaluation only for survivors.",
            "difficulty": "beginner",
        },
        {
            "text": "Every candidate flies with the same noise seed.  What does that buy, and what must still be done?",
            "options": [
                "A) Nothing; seeds do not matter",
                "B) Differences come from the gains, not luck (common random numbers); the winner must still be checked on fresh noise",
                "C) It makes the runs faster",
                "D) It removes the need for margins",
            ],
            "answer": 1,
            "explanation": ("Common random numbers sharpen comparisons.  Because the winner was chosen on that noise, "
                            "confirm it on other draws: the requirement matrix flies its own."),
            "difficulty": "advanced",
        },
        {
            "text": "A constant 2e-6 N·m torque acts on a 0.084 kg·m² axis under PD control with ωn = 0.1 rad/s.  The steady error?",
            "options": ["A) 0.014°", "B) 0.14°", "C) 1.4°", "D) Zero"],
            "answer": 1,
            "explanation": "Kp = I ωn² = 8.4e-4; error = τ/Kp = 2.4e-3 rad = 0.14°.  A PID's integral would remove it.",
            "difficulty": "intermediate",
        },
    ],
}
