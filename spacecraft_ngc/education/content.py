"""
Educational content for the SpacecraftNgc training application.

Structured as topic dictionaries with title, sections (explanation + key_points),
and worked_example fields.  All content is aimed at experienced NASA engineers
transitioning from hardware to software roles — physical intuition over derivations.
"""

TOPICS = {
    "reference_frames": {
        "title": "Reference Frames in Spacecraft Navigation",
        "icon": "🌍",
        "sections": [
            {
                "heading": "Why Reference Frames Matter",
                "body": (
                    "Every vector quantity in spacecraft navigation — position, velocity, "
                    "magnetic field, angular velocity — only has meaning when you specify "
                    "which frame it's expressed in.  Getting this wrong is the #1 source of "
                    "sign errors in NGC software.  On hardware you build the sensor and know "
                    "physically where it points; in software you must track every frame "
                    "transformation explicitly.\n\n"
                    "A classic mistake: the magnetometer returns a field vector in the sensor "
                    "body frame, but the control law expects it in the spacecraft body frame. "
                    "If the sensor is mounted at 90°, your magnetorquer commands are wrong by "
                    "90° — the spacecraft spins the wrong way."
                ),
                "key_points": [
                    "Every vector belongs to a frame.  Label it.",
                    "Frame confusion is the most common NGC software bug.",
                    "Draw a frame diagram before writing any transform code.",
                ],
            },
            {
                "heading": "Earth-Centered Inertial (ECI / J2000)",
                "body": (
                    "The ECI frame is the workhorse of orbital mechanics.  It is 'inertial' "
                    "in the sense that it does not rotate with Earth — stars appear fixed in it "
                    "(to a good approximation).\n\n"
                    "Origin: Earth's center of mass\n"
                    "+X: Toward the vernal equinox (where the Sun crosses the celestial equator "
                    "going north, ~March 20), fixed to the J2000.0 epoch\n"
                    "+Z: Earth's north rotational pole\n"
                    "+Y: Completes right-hand system (= +Z × +X)\n\n"
                    "Newton's law F=ma holds in this frame, which is why we integrate the "
                    "equations of motion here.  The orbit is simply described: a spacecraft "
                    "at LEO traces an ellipse fixed in ECI space (ignoring perturbations)."
                ),
                "key_points": [
                    "ECI does NOT rotate — stars are fixed, Earth rotates under it.",
                    "+X toward vernal equinox (fixed to J2000 epoch).",
                    "Orbital mechanics, gravity models, and ephemerides live in ECI.",
                ],
            },
            {
                "heading": "Local Vertical Local Horizontal (LVLH)",
                "body": (
                    "LVLH is the 'mission operations' frame — it describes attitude relative "
                    "to the spacecraft's position in its orbit, which is what operators care "
                    "about: 'Is the camera pointing at the ground? Are the solar panels facing "
                    "the Sun?'\n\n"
                    "Origin: Spacecraft center of mass\n"
                    "+Z: Toward nadir (pointing at Earth's center — 'local vertical')\n"
                    "+X: Along the velocity vector for a circular orbit ('local horizontal')\n"
                    "+Y: Completes right-hand system (out of orbital plane, toward -h̄)\n\n"
                    "A spacecraft in 'nadir-pointing' mode has its body +Z aligned with LVLH +Z. "
                    "This is the most common operational attitude for Earth observation satellites.\n\n"
                    "Important: LVLH rotates around Earth once per orbit. If you want to "
                    "maintain nadir pointing, the spacecraft must rotate at the orbital rate "
                    "(~0.001 rad/s for LEO) to compensate."
                ),
                "key_points": [
                    "+Z toward nadir, +X along velocity (circular orbit).",
                    "Rotates once per orbit — nadir-pointing requires active control.",
                    "Attitude error in LVLH = how far from perfect nadir/velocity alignment.",
                ],
            },
            {
                "heading": "Spacecraft Body Frame",
                "body": (
                    "The body frame is fixed to the spacecraft structure.  Sensors and "
                    "actuators are calibrated in this frame.  The attitude quaternion q "
                    "represents the rotation FROM body TO ECI (so you can express a body-frame "
                    "vector in ECI by applying q).\n\n"
                    "For a 6U CubeSat in this simulation:\n"
                    "+X: 240 mm axis (long dimension of 6U flat format)\n"
                    "+Y: 100 mm axis (short dimension)\n"
                    "+Z: 340 mm axis (stacking direction)\n\n"
                    "The inertia tensor is diagonal (no products of inertia) only when the "
                    "body axes align with the principal axes.  For a uniform box, this is "
                    "automatic.  For a real spacecraft with internal mass distribution, you "
                    "need a mass properties analysis."
                ),
                "key_points": [
                    "Body frame is fixed to the physical structure.",
                    "Sensors output vectors in their own sensor frame (may differ from body frame).",
                    "Magnetorquer axes are defined in body frame.",
                ],
            },
            {
                "heading": "Heliocentric Frame (Solar Power Analysis)",
                "body": (
                    "For solar power analysis we want to know: how much of the Sun's "
                    "irradiance is hitting each solar panel?\n\n"
                    "The heliocentric frame used here has:\n"
                    "+X: Toward the Sun (from Earth)\n"
                    "+Z: Ecliptic north pole\n"
                    "+Y: Completes right-hand system\n\n"
                    "Solar panel power = P_max × max(0, n̂_panel · ŝ_Sun)\n\n"
                    "The dot product gives cos(θ) where θ is the angle between the panel "
                    "normal and the Sun direction.  Maximum power when panel faces directly "
                    "at Sun (θ=0°), zero when Sun is behind the panel (θ>90°).\n\n"
                    "Eclipse adds another factor: if the spacecraft is in Earth's shadow, "
                    "power generation drops to zero regardless of panel orientation."
                ),
                "key_points": [
                    "Solar power ∝ cos(θ) between panel normal and Sun direction.",
                    "Eclipse (Earth's shadow) overrides panel orientation — zero power.",
                    "Attitude control affects power generation: pointing matters for budget!",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Frame Transform for Magnetometer Reading\n"
            "─────────────────────────────────────────────────────────\n"
            "Suppose a magnetometer mounted on the +X face of a 6U CubeSat returns:\n"
            "  B_sensor = [35, 2, -8] µT  (in sensor frame)\n\n"
            "The sensor is mounted rotated 90° about the body Z-axis, so the sensor "
            "frame relates to the body frame via:\n"
            "  x_sensor = +y_body,  y_sensor = -x_body,  z_sensor = +z_body\n\n"
            "Transform to body frame:\n"
            "  B_body = [B_sensor · x̂_sensor_in_body, ...]\n"
            "         = [-B_sensor_y, B_sensor_x, B_sensor_z]\n"
            "         = [-2, 35, -8] µT\n\n"
            "Now transform to ECI using the attitude quaternion q (body → ECI):\n"
            "  B_ECI = R(q) @ B_body\n\n"
            "This is the field used by the attitude determination algorithm — "
            "which compares it with the onboard field model (IGRF, degree 8 by default) in ECI."
        ),
    },

    "orbital_mechanics": {
        "title": "Two-Body Orbital Mechanics",
        "icon": "🛸",
        "sections": [
            {
                "heading": "The Central Force Problem",
                "body": (
                    "Earth's gravity dominates all other forces on a LEO spacecraft by "
                    "several orders of magnitude.  In the two-body approximation we treat "
                    "Earth as a point mass and the spacecraft as infinitesimally small.\n\n"
                    "The equation of motion:\n"
                    "  r̈ = -(μ / r³) r\n\n"
                    "where μ = GM_Earth = 3.986 × 10¹⁴ m³/s² and r is the position vector "
                    "from Earth's center.\n\n"
                    "This produces conic section orbits.  For bound orbits (ellipses), the "
                    "orbital period is:\n"
                    "  T = 2π √(a³/μ)\n\n"
                    "At 400 km altitude (a ≈ 6771 km), T ≈ 92.5 minutes."
                ),
                "key_points": [
                    "Two-body gives conic sections: circles, ellipses, parabolas, hyperbolas.",
                    "Period depends only on semi-major axis: T = 2π√(a³/μ).",
                    "LEO orbital period ≈ 90–100 minutes.",
                ],
            },
            {
                "heading": "Keplerian Elements",
                "body": (
                    "Six orbital elements completely describe an elliptic orbit:\n\n"
                    "  a  — Semi-major axis: average of perigee and apogee distances. "
                    "Determines orbital period and energy.\n\n"
                    "  e  — Eccentricity: 0 = circle, 0<e<1 = ellipse. Most LEO CubeSats "
                    "target near-circular orbits (e < 0.01) for constant altitude.\n\n"
                    "  i  — Inclination: angle between orbit plane and equatorial plane. "
                    "ISS orbit: 51.6°.  Sun-synchronous: ~98°.\n\n"
                    "  Ω  — Right Ascension of Ascending Node (RAAN): rotation of the orbit "
                    "plane about Earth's pole.  Drifts due to J2 perturbation.\n\n"
                    "  ω  — Argument of perigee: angle from ascending node to perigee.\n\n"
                    "  ν  — True anomaly: spacecraft's angular position along orbit from perigee."
                ),
                "key_points": [
                    "a and e define the orbit shape; i, Ω, ω define its orientation.",
                    "True anomaly ν gives current position along the orbit.",
                    "Near-circular orbits (e≈0) are most common for LEO missions.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Computing Orbital Period\n"
            "─────────────────────────────────────────\n"
            "A 6U CubeSat deploys from ISS to an orbit of a = 6778 km, e = 0.001.\n\n"
            "  T = 2π × √(a³ / μ)\n"
            "    = 2π × √((6.778×10⁶)³ / 3.986×10¹⁴)\n"
            "    = 2π × √(3.110×10²⁰ / 3.986×10¹⁴)\n"
            "    = 2π × √(7.802×10⁵)\n"
            "    = 2π × 883.3 s\n"
            "    = 5549 s ≈ 92.5 minutes\n\n"
            "The spacecraft completes about 15.6 orbits per day.  Knowing T is "
            "critical for B-dot control: if the magnetometer samples at 1 Hz, "
            "you get ~5500 field measurements per orbit to build up the B-dot estimate."
        ),
    },

    "attitude_dynamics": {
        "title": "Rigid Body Attitude Dynamics",
        "icon": "🔄",
        "sections": [
            {
                "heading": "Euler's Rotational Equations",
                "body": (
                    "The rotational analog of F=ma for a rigid body:\n\n"
                    "  I·ω̇ = τ_ext − ω × (I·ω)\n\n"
                    "The term ω × (I·ω) is the gyroscopic term.  It describes how "
                    "angular momentum is redistributed between axes as the body rotates. "
                    "This is what makes attitude dynamics nonlinear and what causes a "
                    "spinning body to precess — even without any external torque.\n\n"
                    "Physical insight: a torque-free body (τ=0) with I_x ≠ I_y ≠ I_z "
                    "will exhibit 'torque-free precession.'  Only rotation about a principal "
                    "axis aligned with max or min inertia is stable.  Intermediate-axis "
                    "rotation is unstable (the 'tennis racket theorem'). For a 6U CubeSat, "
                    "the minimum inertia axis is Z (longest dimension) — spinning about Z is "
                    "the natural stable state after deployment."
                ),
                "key_points": [
                    "Gyroscopic term ω×(Iω) causes precession even without external torque.",
                    "Only max and min inertia axes are stable for torque-free rotation.",
                    "6U: min inertia ≈ Izz (long axis) → spinning about Z is naturally stable.",
                ],
            },
            {
                "heading": "Quaternion Attitude Representation",
                "body": (
                    "A quaternion q = [qx, qy, qz, qw] represents a rotation by angle θ "
                    "about axis n̂ as:\n"
                    "  q = [n̂ sin(θ/2), cos(θ/2)]\n\n"
                    "Why quaternions instead of Euler angles?\n\n"
                    "1. No gimbal lock: Euler angles have a singularity (gimbal lock) where "
                    "two rotation axes align and you lose a degree of freedom.  This can "
                    "cause numerical issues at ±90° pitch.  Quaternions represent all "
                    "orientations continuously, with no singularity.\n\n"
                    "2. Efficient composition: composing two rotations = quaternion multiply. "
                    "Cheap to compute, numerically stable.\n\n"
                    "3. Easy normalization: unit quaternion constraint |q|=1 enforces "
                    "orthogonality.  Just re-normalize periodically to prevent drift.\n\n"
                    "The downside: quaternions have a double-cover (q and -q represent the "
                    "same rotation), which must be handled in error calculations."
                ),
                "key_points": [
                    "Quaternions avoid gimbal lock — critical for full 3D maneuvers.",
                    "Unit quaternion constraint: |q| = 1 (re-normalize periodically).",
                    "q and -q describe the same rotation — use short-arc convention in control.",
                ],
            },
            {
                "heading": "Kinematics: Relating ω to q̇",
                "body": (
                    "The angular velocity ω (in body frame) tells us how fast the orientation "
                    "is changing.  The quaternion kinematics equation links them:\n\n"
                    "  q̇ = ½ Ω(ω) q\n\n"
                    "where Ω(ω) is a 4×4 skew-symmetric matrix built from ω.  "
                    "Integrating this over time, starting from a known initial attitude, "
                    "propagates the attitude forward — this is the heart of an attitude "
                    "propagator or gyro integration algorithm.\n\n"
                    "Hardware analogy: this is what an IMU does — it integrates gyro "
                    "measurements to propagate attitude.  Gyro bias and noise cause drift "
                    "over time, which is why you also need absolute sensors (magnetometer, "
                    "sun sensor, star tracker) for correction."
                ),
                "key_points": [
                    "q̇ = ½Ω(ω)q links angular velocity to quaternion rate.",
                    "Gyro integration = numerically integrating this equation.",
                    "Gyro bias causes attitude drift — absolute sensors correct it.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Gyroscopic Torques on a Spinning CubeSat\n"
            "──────────────────────────────────────────────────────────\n"
            "A 6U CubeSat (Ixx=0.008, Iyy=0.012, Izz=0.004 kg·m²) is spinning\n"
            "at ω = [0.5, 0.1, 0.0] rad/s after deployment.\n\n"
            "Gyroscopic torque (no external torque):\n"
            "  τ_gyro = -ω × (I·ω)\n"
            "  I·ω = [0.008×0.5, 0.012×0.1, 0.004×0.0]\n"
            "       = [0.004, 0.0012, 0] N·m·s\n"
            "  ω × (I·ω) = [0.5, 0.1, 0] × [0.004, 0.0012, 0]\n"
            "             = [0×0 - 0×0.0012, 0×0.004 - 0.5×0, 0.5×0.0012 - 0.1×0.004]\n"
            "             = [0, 0, 0.0006 - 0.0004] = [0, 0, 0.0002] N·m\n\n"
            "This 0.0002 N·m torque about Z causes the spin axis to precess.\n"
            "The precession rate ≈ τ / |h| ≈ 0.0002 / 0.004 ≈ 0.05 rad/s.\n"
            "This is why B-dot detumbling is needed — to damp this precession."
        ),
    },

    "magnetic_field": {
        "title": "Earth's Magnetic Field for Spacecraft Control",
        "icon": "🧲",
        "sections": [
            {
                "heading": "The Dipole Approximation",
                "body": (
                    "Earth's magnetic field is dominated by a dipole generated in the "
                    "liquid outer core.  In 2027 (IGRF-14) the dipole axis is tilted 9.1° from "
                    "the geographic rotation axis; the 11.5° often quoted is the mid-20th-century "
                    "value.  The pole drifts every year.\n\n"
                    "Dipole field formula at position r:\n"
                    "  B = (μ₀/4π) × M_E × [3(m̂·r̂)r̂ − m̂] / r³\n\n"
                    "where M_E ≈ 7.94×10²² A·m² is Earth's dipole moment.\n\n"
                    "Field strength at LEO (400–600 km altitude): 20–60 µT.\n"
                    "Equatorial: weaker (~20 µT).  Polar: stronger (~60 µT).\n\n"
                    "The simulator's truth is the full IGRF-14 model (195 coefficients, degree 13; "
                    "see the IGRF topic).  The dipole term alone captures the behavior that matters "
                    "for detumbling: the field direction rotates as the spacecraft orbits, which lets "
                    "magnetorquers produce torque in every direction over time (orbit-averaged "
                    "controllability).  Quick fidelity uses only that term."
                ),
                "key_points": [
                    "Dipole tilt (9.1° in 2027) gives different field directions around the orbit.",
                    "Field strength ∝ 1/r³ — higher altitude = weaker field = weaker torques.",
                    "IGRF is the reference; the dipole term is adequate for detumbling design.",
                ],
            },
            {
                "heading": "Why Magnetorquer Control is Underactuated",
                "body": (
                    "The torque produced by a magnetic dipole moment m in field B is:\n"
                    "  τ = m × B\n\n"
                    "The cross product always gives a result perpendicular to both m and B. "
                    "Therefore, the torque about the B direction is ALWAYS ZERO:\n"
                    "  τ · B = (m × B) · B = 0  (identity for any m)\n\n"
                    "This means: at any given instant, magnetorquers can control attitude "
                    "about only 2 of 3 axes — the axis along B is uncontrollable.\n\n"
                    "This is why magnetorquer attitude control is orbital-period-averaged: "
                    "as the spacecraft orbits, B rotates relative to the body frame, so "
                    "all three axes become controllable over time.  A strictly polar orbit "
                    "is a pathological case — B stays nearly constant, making full 3-axis "
                    "control impossible."
                ),
                "key_points": [
                    "τ = m×B → torque along B is always zero (fundamental constraint).",
                    "Only 2 of 3 axes controllable at any instant.",
                    "Full 3-axis control achieved only over one orbit period.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Maximum Torque from a Magnetorquer\n"
            "────────────────────────────────────────────────────\n"
            "A torque rod with m_max = 0.2 A·m² is on the +Z axis of a 6U CubeSat.\n"
            "The magnetic field in body frame is B = [25, 10, 5] µT.\n\n"
            "|B| = √(25² + 10² + 5²) µT = √(625+100+25) µT = √750 µT = 27.4 µT\n\n"
            "Maximum torque (rod fully commanded, m = 0.2 ẑ A·m²):\n"
            "  τ = m × B = 0.2 ẑ × [25, 10, 5] µT\n"
            "    = 0.2 × [10×1 - 5×0, 5×0 - 25×1, 25×0 - 10×0] µT·A·m²\n"
            "    = 0.2 × [10, -25, 0] µT·A·m²\n"
            "    = [2.0, -5.0, 0] × 10⁻⁶ N·m\n\n"
            "Note: zero torque about Z (along rod axis, same as B component direction).\n"
            "Max |τ| = √(4 + 25) × 10⁻⁶ = 5.4 µN·m\n\n"
            "Comparison: the gyroscopic torque we computed was 200 µN·m — so this rod "
            "will detumble the spacecraft, but it will take many orbit periods!"
        ),
    },

    "bdot_control": {
        "title": "B-dot Detumbling Algorithm",
        "icon": "📡",
        "sections": [
            {
                "heading": "Algorithm Overview",
                "body": (
                    "B-dot is almost universally the first attitude control algorithm "
                    "activated after spacecraft deployment.  It requires:\n"
                    "  • A 3-axis magnetometer\n"
                    "  • 3 magnetorquers (at least)\n"
                    "  • NO attitude knowledge whatsoever\n\n"
                    "The law: m_cmd = -k × (dB/dt)_body\n\n"
                    "The physical reason it works: when the spacecraft spins, the body-frame "
                    "field B(t) rotates with it.  The time derivative dB/dt is dominated by "
                    "the rotation: dB/dt ≈ -ω × B.  The resulting torque dissipates rotational "
                    "kinetic energy, which is guaranteed to reduce spin.\n\n"
                    "Lyapunov stability proof (simplified): the total angular momentum magnitude "
                    "is a valid Lyapunov function, and B-dot guarantees it decreases.  This "
                    "makes B-dot globally asymptotically stable — it works from any initial "
                    "spin rate, in any direction."
                ),
                "key_points": [
                    "No attitude knowledge required — just magnetometer + magnetorquers.",
                    "Globally stable: reduces spin from any initial condition.",
                    "Asymptotes to zero spin (not zero attitude error — just detumbling).",
                ],
            },
            {
                "heading": "Gain Selection and Practical Issues",
                "body": (
                    "The gain k has units of A·m²·s/T.  Too small: slow detumbling. "
                    "Too large: magnetorquer saturation on every step, wastes power.\n\n"
                    "Rule of thumb for initial gain:\n"
                    "  k ≈ I_max × ω_max / (m_max × B_avg)\n\n"
                    "This ensures the commanded moment doesn't saturate the rod for the "
                    "expected initial spin rate.\n\n"
                    "Practical issues:\n"
                    "  1. Magnetic cleanliness: spacecraft electronics generate stray fields "
                    "     that corrupt the magnetometer reading.  The magnetometer must be on "
                    "     a boom or in a magnetically quiet location.\n"
                    "  2. Sampling rate: B-dot requires a finite difference — too low a "
                    "     rate introduces quantization error in ḃ.\n"
                    "  3. Magnetorquer interference: running a magnetorquer creates a field "
                    "     that contaminates the magnetometer.  Standard practice: alternate "
                    "     between measuring and actuating (measurement-actuation cycle)."
                ),
                "key_points": [
                    "k ≈ I_max × ω₀ / (m_max × B_avg) is a good starting point.",
                    "Magnetometer must be isolated from stray spacecraft fields.",
                    "Alternate measurement and actuation — don't measure while firing rods.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: B-dot Gain Selection\n"
            "──────────────────────────────────────\n"
            "Given:\n"
            "  I_max = 0.012 kg·m²  (Iyy for our 6U)\n"
            "  ω₀ = 0.1 rad/s       (expected post-deployment spin rate)\n"
            "  m_max = 0.2 A·m²     (rod saturation limit)\n"
            "  B_avg = 35 µT = 35×10⁻⁶ T  (orbit-average for 51.6° incl., 400 km)\n\n"
            "Recommended gain:\n"
            "  k = I_max × ω₀ / (m_max × B_avg)\n"
            "    = 0.012 × 0.1 / (0.2 × 35×10⁻⁶)\n"
            "    = 0.0012 / (7×10⁻⁶)\n"
            "    = 171 A·m²·s/T\n\n"
            "At ω = 0.1 rad/s with B ≈ 35 µT, the commanded ḃ ≈ ω × B ≈ 3.5 µT/s.\n"
            "Command: m = -k × ḃ = -171 × 3.5×10⁻⁶ ≈ -0.0006 A·m² (well below m_max ✓)\n\n"
            "For faster detumbling, increase k by 10-100×, but check saturation:\n"
            "k = 10000 → m ≈ 0.035 A·m² — still comfortable at initial spin rate."
        ),
    },

    "attitude_determination": {
        "title": "Attitude Determination: TRIAD and QUEST",
        "icon": "⭐",
        "sections": [
            {
                "heading": "Wahba's Problem",
                "body": (
                    "Formally: given two or more unit vectors measured in the body frame "
                    "(b₁, b₂, ...) and their known directions in the inertial frame "
                    "(r₁, r₂, ...), find the rotation matrix R (or quaternion q) that "
                    "minimizes:\n\n"
                    "  J(R) = ½ Σ wᵢ |bᵢ − R rᵢ|²\n\n"
                    "This is Wahba's problem (1965).  TRIAD solves it algebraically for "
                    "exactly 2 vectors; QUEST solves it optimally for any number.\n\n"
                    "Vector sources:\n"
                    "  • Sun vector: from a sun sensor (accuracy: 0.1°–2° depending on type)\n"
                    "  • Magnetic field: from a magnetometer, compared against IGRF model\n"
                    "  • Nadir vector: from an Earth horizon sensor or infrared detector\n"
                    "  • Star vectors: from a star tracker (most accurate: <0.01°)\n\n"
                    "For a 6U CubeSat, sun + mag is the typical low-cost combination "
                    "(though it fails in eclipse, when the sun sensor can't see the Sun)."
                ),
                "key_points": [
                    "Need at least 2 non-parallel vectors to determine attitude (3 DOF).",
                    "Sun + magnetometer is the standard low-cost 6U solution.",
                    "Fails in eclipse if sun sensor is primary vector — backup needed.",
                ],
            },
            {
                "heading": "TRIAD Algorithm",
                "body": (
                    "TRIAD constructs a body-frame triad and an inertial-frame triad, "
                    "then directly computes the rotation matrix.  It is deterministic and "
                    "fast but does not optimally weight measurement errors.\n\n"
                    "The algorithm trusts r₁ (the primary vector, e.g., sun) completely "
                    "and uses r₂ only to fill in the third axis.  Any noise in r₁ "
                    "propagates directly into the attitude estimate.\n\n"
                    "When to use TRIAD: real-time applications where computation budget "
                    "is tight, or when one sensor is significantly more accurate than the "
                    "other (put the accurate one as r₁).\n\n"
                    "Limitation: TRIAD degrades if r₁ and r₂ are nearly parallel "
                    "(e.g., when the Sun is near the magnetic pole direction)."
                ),
                "key_points": [
                    "Fast, no iteration — good for real-time onboard applications.",
                    "Put most accurate measurement as r₁ (it's trusted completely).",
                    "Degrades when reference vectors are nearly parallel.",
                ],
            },
            {
                "heading": "QUEST Algorithm",
                "body": (
                    "QUEST (Quaternion Estimator) finds the optimal quaternion by solving "
                    "an eigenvalue problem.  It minimizes Wahba's cost function exactly.\n\n"
                    "The key matrix is Davenport's K matrix (4×4), built from the "
                    "weighted outer products of measurement pairs.  The optimal quaternion "
                    "is the eigenvector of K with the largest eigenvalue.\n\n"
                    "Advantages over TRIAD:\n"
                    "  • Uses all measurements equally (properly weighted)\n"
                    "  • Handles arbitrary numbers of vectors\n"
                    "  • Statistically optimal for Gaussian noise\n"
                    "  • More robust when reference vectors are nearly parallel\n\n"
                    "The cost: a 4×4 eigenvalue decomposition per step, but this is "
                    "trivial on modern flight computers."
                ),
                "key_points": [
                    "QUEST = optimal solution to Wahba's problem.",
                    "Uses weighted combination of all measurements.",
                    "More robust than TRIAD; negligible additional cost on modern CPUs.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: TRIAD with Sun + Magnetometer\n"
            "───────────────────────────────────────────────\n"
            "Inertial (ECI) reference vectors:\n"
            "  r₁ = ŝ_sun = [0.5774, 0.5774, 0.5774]  (sun at 45° in all axes)\n"
            "  r₂ = B̂_ECI = [0.0, -0.7071, 0.7071]    (magnetic field direction)\n\n"
            "Body frame measurements:\n"
            "  b₁ = [0.8165, -0.4082, 0.4082]  (sun sensor reading)\n"
            "  b₂ = [-0.5, -0.5, 0.7071]        (magnetometer reading)\n\n"
            "TRIAD inertial triad:\n"
            "  t1_I = r₁ = [0.5774, 0.5774, 0.5774]\n"
            "  t2_I = (r₁×r₂)/|r₁×r₂| = [0.5, -0.5, 0.0]/0.707 = [0.707, -0.707, 0]\n"
            "  t3_I = t1_I × t2_I  = [0.408, 0.408, -0.816]\n\n"
            "TRIAD body triad: (same construction with b₁, b₂)\n"
            "  t1_B = b₁, t2_B = ..., t3_B = ...\n\n"
            "R = [t1_I|t2_I|t3_I] × [t1_B|t2_B|t3_B]ᵀ → quaternion via Shepperd's method\n\n"
            "This gives the rotation from body → ECI, which is the attitude quaternion."
        ),
    },

    "pd_control": {
        "title": "PD Attitude Control with Magnetorquers",
        "icon": "🎯",
        "sections": [
            {
                "heading": "Quaternion-Based PD Law",
                "body": (
                    "Once we know our attitude (from TRIAD/QUEST), we can drive to a "
                    "desired attitude using a Proportional-Derivative (PD) controller.\n\n"
                    "Control law:\n"
                    "  τ_desired = -Kp × q_e_vec − Kd × ω\n\n"
                    "where q_e = q_des⁻¹ ⊗ q_current is the attitude error quaternion "
                    "and q_e_vec = [q_ex, q_ey, q_ez] is its vector part.\n\n"
                    "Intuition: for small errors, q_e_vec ≈ (θ/2) × n̂, where θ is the "
                    "error angle and n̂ is the rotation axis.  So the Kp term acts "
                    "like a restoring torque proportional to angular error — exactly "
                    "like a torsional spring.  The Kd term damps angular velocity — "
                    "like a rotational dashpot.\n\n"
                    "This is identical in structure to a spring-mass-damper system, "
                    "with well-known stability conditions (Kp, Kd > 0)."
                ),
                "key_points": [
                    "PD = torsional spring (Kp) + rotational dashpot (Kd).",
                    "Error quaternion vector part ≈ half the rotation axis × error angle.",
                    "Use short-arc error: if q_e·w < 0, flip q_e to avoid taking long path.",
                ],
            },
            {
                "heading": "Magnetorquer Torque Allocation",
                "body": (
                    "The PD law gives us τ_desired in the body frame.  But we can only "
                    "produce torque via τ = m × B.  Given τ_desired and B, the optimal "
                    "dipole moment that minimizes |m|² while producing τ_desired is:\n\n"
                    "  m_opt = (B × τ_desired) / |B|²\n\n"
                    "Proof: τ = m × B, so any m = m_opt + α B̂ produces the same torque "
                    "(since B̂ × B = 0).  Choosing α=0 gives minimum magnitude.\n\n"
                    "Note: the component of τ_desired along B is discarded — it's "
                    "unachievable.  This means at any instant, the controller can only "
                    "correct errors about axes perpendicular to B.\n\n"
                    "Over one orbit, B rotates (due to the orbit geometry and dipole tilt), "
                    "so all error components are eventually addressable."
                ),
                "key_points": [
                    "m_opt = (B × τ_des) / |B|² — minimum-norm torque allocation.",
                    "Component of τ along B is unachievable — discarded.",
                    "Orbit-averaged stability still holds if B sweeps all directions.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: PD Gain Tuning for a 6U CubeSat\n"
            "──────────────────────────────────────────────────\n"
            "Target: settle to nadir-pointing within 1 orbit (T ≈ 5540 s).\n"
            "Spacecraft: Ixx = 0.008 kg·m², Iyy = 0.012 kg·m², Izz = 0.004 kg·m²\n\n"
            "Design for worst axis (max inertia, Iyy = 0.012):\n"
            "  Want settling time ts ≈ T/4 = 1385 s (quarter orbit)\n"
            "  Desired natural frequency: ωn = 4 / (ζ·ts) ≈ 4 / (0.7 × 1385) = 0.0041 rad/s\n"
            "  Kp = ωn² × I = 0.0041² × 0.012 = 2.0×10⁻⁷ N·m\n"
            "  Kd = 2ζωn × I = 2 × 0.7 × 0.0041 × 0.012 = 6.9×10⁻⁵ N·m·s\n\n"
            "Check max torque at 45° initial error:\n"
            "  q_e_vec ≈ sin(22.5°) ≈ 0.38\n"
            "  τ_des ≈ Kp × 0.38 = 2.0×10⁻⁷ × 0.38 = 7.7×10⁻⁸ N·m\n"
            "  Required m = τ / B = 7.7×10⁻⁸ / 35×10⁻⁶ = 0.0022 A·m² ✓ (well below m_max)"
        ),
    },

    "monte_carlo": {
        "title": "Monte Carlo Simulation in NGC",
        "icon": "🎲",
        "sections": [
            {
                "heading": "Why Monte Carlo for Spacecraft Control?",
                "body": (
                    "A deterministic simulation tells you: 'if everything is nominal, "
                    "the spacecraft settles in 45 minutes.'  A Monte Carlo tells you: "
                    "'with 95% probability, the spacecraft will settle within 63 minutes, "
                    "even accounting for sensor noise, orbit insertion errors, and "
                    "attitude uncertainty.'\n\n"
                    "For a mission, the second answer is what the launch authority, the "
                    "customer, and the review board need to hear.  Monte Carlo is how we "
                    "generate that confidence interval.\n\n"
                    "In NGC software, Monte Carlo is used to:\n"
                    "  • Validate control gains across the design space\n"
                    "  • Size sensor accuracy requirements\n"
                    "  • Identify worst-case scenarios for fault protection\n"
                    "  • Verify performance margins in the test plan"
                ),
                "key_points": [
                    "Monte Carlo converts nominal performance into probabilistic guarantees.",
                    "Run enough samples: 100 for trend, 1000+ for tail statistics.",
                    "Pay attention to worst-case (5th percentile), not just mean.",
                ],
            },
            {
                "heading": "Key Uncertainty Sources",
                "body": (
                    "Initial attitude uncertainty: The spacecraft arrives at deployment "
                    "with unknown orientation.  Model as uniform random rotation up to "
                    "some maximum angle, or as Gaussian perturbation around a nominal.\n\n"
                    "Initial angular rate: Post-separation tumble rates can be "
                    "estimated from the separation mechanism specs.  Typically "
                    "0.01–0.2 rad/s for a spring-loaded deployer.\n\n"
                    "Sensor noise: Magnetometer noise (10–100 nT) affects B-dot "
                    "estimation.  Sun sensor noise (0.1–2°) affects TRIAD/QUEST "
                    "accuracy.  Draw fresh noise realizations per run.\n\n"
                    "Orbit insertion: Launch vehicle maneuver errors translate to "
                    "SMA uncertainty (±5 km is typical for rideshare).  This changes "
                    "orbital period and magnetic field strength/direction.\n\n"
                    "Field model uncertainty: a dipole differs from the full IGRF by "
                    "±5–10%, and a degree-8 onboard model by tens of nT.  This affects "
                    "both control torque magnitude and attitude determination accuracy."
                ),
                "key_points": [
                    "Give each run its own child seed; keep the campaign seed so the whole set repeats.",
                    "Include all uncertainty sources; missing one can corrupt confidence intervals.",
                    "Orbit insertion error changes field strength → propagates to control margin.",
                ],
            },
        ],
        "worked_example": (
            "WORKED EXAMPLE: Interpreting Monte Carlo Results\n"
            "──────────────────────────────────────────────────\n"
            "100-run Monte Carlo of B-dot detumbling:\n\n"
            "Settling time (time to |ω| < 0.01 rad/s):\n"
            "  Mean:   2340 s  (0.42 orbits)\n"
            "  Std:     280 s\n"
            "  95th%:  2890 s  (0.52 orbits)  ← the design margin\n"
            "  5th%:   1870 s  (0.34 orbits)\n\n"
            "Convergence rate: 96/100 runs settled within simulation window (1 orbit).\n"
            "4 runs did NOT settle — these had initial spin rates > 3σ expectation.\n\n"
            "Decision: control gain k is adequate for 96% of deployment scenarios.\n"
            "For 99% coverage, increase k by 50% (re-run Monte Carlo to verify).\n\n"
            "Power impact: during detumbling, solar panels generate only 23% ± 8% of "
            "maximum power — the spacecraft must survive 1 orbit on stored energy alone."
        ),
    },
}

from .sensor_topics import SENSOR_TOPICS  # noqa: E402  (sensors, estimation, wheels, fidelity)

TOPICS.update(SENSOR_TOPICS)

from .mission_topics import MISSION_TOPICS  # noqa: E402  (mission, environment, flight-software interface)

TOPICS.update(MISSION_TOPICS)

from .estimation_topics import ESTIMATION_TOPICS  # noqa: E402  (MEKF, observability, ground calibration)

TOPICS.update(ESTIMATION_TOPICS)

from .cpp_topics import CPP_TOPICS  # noqa: E402  (C++ for flight software)

TOPICS.update(CPP_TOPICS)

from .operations_topics import OPERATIONS_TOPICS  # noqa: E402  (sun-safe, guidance, modes, FDIR, operations)

TOPICS.update(OPERATIONS_TOPICS)

from .control_topics import CONTROL_TOPICS  # noqa: E402  (PID, LQR, loop analysis, discrete control)

TOPICS.update(CONTROL_TOPICS)

from .imaging_topics import IMAGING_TOPICS  # noqa: E402  (push-broom imaging, pointing budgets, geolocation)

TOPICS.update(IMAGING_TOPICS)

from .campaign_topics import CAMPAIGN_TOPICS  # noqa: E402  (flight units, calibration upload, campaigns, tip-off MC)

TOPICS.update(CAMPAIGN_TOPICS)

from .design_topics import DESIGN_TOPICS  # noqa: E402  (actuator sizing, gain design)

TOPICS.update(DESIGN_TOPICS)

from .telemetry_topics import TELEMETRY_TOPICS  # noqa: E402  (packets, data and link budgets, time correlation)

TOPICS.update(TELEMETRY_TOPICS)

from .anomaly_topics import ANOMALY_TOPICS  # noqa: E402  (fault signatures, trending, anomaly resolution, lifetime)

TOPICS.update(ANOMALY_TOPICS)

from .navigation_topics import NAVIGATION_TOPICS  # noqa: E402  (orbit filter, GNSS errors, propagation, GNSS time)

TOPICS.update(NAVIGATION_TOPICS)


def get_topic_list() -> list[tuple[str, str, str]]:
    """Return list of (key, icon, title) for all topics."""
    return [(k, v["icon"], v["title"]) for k, v in TOPICS.items()]


def get_topic(key: str) -> dict:
    """Return topic dict for the given key."""
    return TOPICS.get(key, {})
