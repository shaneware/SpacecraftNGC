"""
Quiz questions for the SpacecraftNgc training application.

Each question is a dict with:
  topic    : str  — matches TOPICS key in content.py
  text     : str  — question text
  options  : list[str]  — multiple choice options (A, B, C, D)
  answer   : int  — 0-based index of correct answer
  explanation : str  — why the answer is correct (shown after answering)
  difficulty  : str  — 'basic', 'intermediate', 'advanced'
"""

QUIZZES: dict[str, list[dict]] = {

    "reference_frames": [
        {
            "text": (
                "A magnetometer returns B = [40, 0, 0] µT in its sensor frame. "
                "The sensor is mounted on the +Y face of the spacecraft, with its "
                "measurement axis aligned with the spacecraft's +X body axis. "
                "What is the B field in the spacecraft body frame?"
            ),
            "options": [
                "A) [40, 0, 0] µT  — same frame, no transform needed",
                "B) [0, 40, 0] µT  — sensor X axis = body Y axis",
                "C) [40, 0, 0] µT  — depends on mounting, need more info",
                "D) [0, 0, 40] µT  — sensor is on +Y face so it reads Z",
            ],
            "answer": 0,
            "explanation": (
                "The sensor's measurement axis is aligned with the spacecraft +X body axis. "
                "Therefore B_sensor_x = B_body_x = 40 µT.  The key information is which "
                "sensor axis maps to which body axis — here they're aligned, so no rotation "
                "is needed.  Option C is tempting but the question gives us the mounting: "
                "sensor X = body X.  Options B and D would apply with different mountings."
            ),
            "difficulty": "basic",
        },
        {
            "text": (
                "In the LVLH frame, which direction does the +Z axis point?"
            ),
            "options": [
                "A) Along the velocity vector",
                "B) Toward the Sun",
                "C) Toward nadir (Earth's center)",
                "D) Aligned with Earth's magnetic north pole",
            ],
            "answer": 2,
            "explanation": (
                "+Z in LVLH points toward nadir — straight down toward Earth's center. "
                "This is the 'local vertical.'  +X points along the velocity vector "
                "(the 'local horizontal').  A nadir-pointing spacecraft has its body "
                "+Z aligned with LVLH +Z.  The Sun and magnetic pole directions are "
                "unrelated to the LVLH definition."
            ),
            "difficulty": "basic",
        },
        {
            "text": (
                "A spacecraft is in nadir-pointing mode (body +Z aligned with LVLH +Z). "
                "To maintain nadir pointing as it orbits Earth, the spacecraft must rotate "
                "at what rate about which axis?"
            ),
            "options": [
                "A) 0 rad/s — LVLH is inertial, no rotation needed",
                "B) Orbital rate (~0.001 rad/s) about LVLH +Y — normal to orbit plane",
                "C) Orbital rate about LVLH +Z — nadir direction",
                "D) Earth's rotation rate (7.3×10⁻⁵ rad/s) about body +Z",
            ],
            "answer": 1,
            "explanation": (
                "LVLH rotates once per orbit relative to ECI.  To keep body +Z pointing "
                "at nadir, the spacecraft must rotate about the orbit-normal axis (+Y in LVLH) "
                "at the orbital angular rate ωorbit = √(μ/a³) ≈ 0.00113 rad/s for ISS altitude. "
                "LVLH is NOT inertial — it rotates with the orbit.  This rotation must be "
                "commanded as a steady-state angular rate in the attitude control law."
            ),
            "difficulty": "intermediate",
        },
        {
            "text": (
                "You want to know if a solar panel will generate power.  "
                "Which frames do you need to compute the panel power?"
            ),
            "options": [
                "A) Only the heliocentric frame",
                "B) Body frame (panel normal) and ECI frame (sun vector), linked by attitude",
                "C) Only the body frame — panel normal and sun are both already in body frame",
                "D) LVLH and ECI — LVLH gives nadir, which is needed for eclipse calculation",
            ],
            "answer": 1,
            "explanation": (
                "Power = max(0, n̂_panel · ŝ_sun) where n̂_panel is in body frame and ŝ_sun "
                "comes from the solar ephemeris in ECI.  You need the attitude quaternion to "
                "express either vector in the other's frame.  Option C is wrong because the "
                "sun vector is NOT naturally in body frame — it comes from ECI ephemeris.  "
                "Eclipse requires knowing r_ECI vs sun direction, but the power calculation "
                "itself is body-frame normal dot ECI sun vector (via attitude transform)."
            ),
            "difficulty": "intermediate",
        },
    ],

    "orbital_mechanics": [
        {
            "text": (
                "A 6U CubeSat is at altitude 500 km (a = 6871 km).  "
                "μ = 3.986×10¹⁴ m³/s².  What is its orbital period?"
            ),
            "options": [
                "A) ~87 minutes",
                "B) ~94.7 minutes",
                "C) ~102 minutes",
                "D) ~24 hours",
            ],
            "answer": 1,
            "explanation": (
                "T = 2π√(a³/μ) = 2π√((6.871×10⁶)³ / 3.986×10¹⁴)\n"
                "  = 2π√(3.243×10²⁰ / 3.986×10¹⁴)\n"
                "  = 2π√(8.136×10⁵)\n"
                "  = 2π × 902 s = 5669 s ≈ 94.5 min.\n"
                "24 hours = GEO.  ~87 min would be ~300 km.  ~102 min would be ~800 km."
            ),
            "difficulty": "basic",
        },
        {
            "text": (
                "If you increase the semi-major axis of a spacecraft's orbit, "
                "what happens to the orbital period and the magnetic field strength?"
            ),
            "options": [
                "A) Period increases, field strength increases",
                "B) Period increases, field strength decreases",
                "C) Period decreases, field strength increases",
                "D) Period decreases, field strength decreases",
            ],
            "answer": 1,
            "explanation": (
                "Period T ∝ a^(3/2), so larger a → longer period.  "
                "Magnetic field B ∝ 1/r³, so larger r (altitude) → weaker field.  "
                "This is a critical design trade: higher orbits have longer periods "
                "(more time to detumble) but weaker magnetic fields (less torque).  "
                "The net effect: detumbling time scales roughly as a^3 — higher orbits "
                "are much harder to detumble with magnetorquers."
            ),
            "difficulty": "intermediate",
        },
        {
            "text": (
                "Which orbital parameter directly controls how much time the spacecraft "
                "spends in eclipse per orbit?"
            ),
            "options": [
                "A) Eccentricity",
                "B) Inclination",
                "C) Altitude and inclination together",
                "D) Argument of perigee",
            ],
            "answer": 2,
            "explanation": (
                "Eclipse fraction depends on both altitude (shadow cone geometry — "
                "R_Earth/r sets the maximum eclipse fraction) and inclination (how "
                "the orbit plane tilts relative to the Sun direction).  A sun-synchronous "
                "orbit (~98°) can be nearly eclipse-free with proper RAAN selection.  "
                "ISS at 51.6° experiences eclipses ~35% of each orbit.  Eccentricity and "
                "argp affect eclipse duration too for elliptic orbits, but altitude and "
                "inclination are the primary drivers for near-circular orbits."
            ),
            "difficulty": "intermediate",
        },
    ],

    "attitude_dynamics": [
        {
            "text": (
                "A torque-free 6U CubeSat has principal moments Ixx < Iyy < Izz. "
                "It is spinning purely about the Y axis.  Is this motion stable?"
            ),
            "options": [
                "A) Yes — all pure-axis rotations are stable for a rigid body",
                "B) No — intermediate axis rotation is unstable (tennis racket theorem)",
                "C) Yes — Iyy is the intermediate axis so it's marginally stable",
                "D) No — it's unstable only if the body is dissipative (not perfectly rigid)",
            ],
            "answer": 1,
            "explanation": (
                "The tennis racket theorem: for a torque-free rigid body, rotation about the "
                "minimum and maximum inertia axes is stable; rotation about the intermediate "
                "axis is unstable.  Iyy is the intermediate axis → rotation about Y is "
                "unstable.  Any small perturbation will cause the spin axis to tumble.  "
                "Option D is actually TRUE for the physical spacecraft (energy dissipation "
                "eventually drives it to spin about the max inertia axis), but the question "
                "asks about a rigid body, where Iyy rotation is unstable even without "
                "dissipation — small perturbations grow without bound."
            ),
            "difficulty": "advanced",
        },
        {
            "text": (
                "The quaternion [0, 0, 0, 1] represents which attitude?"
            ),
            "options": [
                "A) 180° rotation about the Z axis",
                "B) The identity rotation — body frame aligned with reference frame",
                "C) 90° rotation about the Z axis",
                "D) The attitude is undefined at this quaternion value",
            ],
            "answer": 1,
            "explanation": (
                "q = [x, y, z, w] = [0, 0, 0, 1] corresponds to θ = 0 (no rotation), "
                "since q = [n̂ sin(θ/2), cos(θ/2)] = [0, 0, 0, cos(0)] = [0, 0, 0, 1]. "
                "This is the identity quaternion — body frame perfectly aligned with the "
                "reference frame.  The DCM is the 3×3 identity matrix."
            ),
            "difficulty": "basic",
        },
        {
            "text": (
                "Why must you periodically re-normalize the attitude quaternion "
                "during numerical integration?"
            ),
            "options": [
                "A) Re-normalization corrects for measurement noise",
                "B) Floating-point errors cause |q| to drift from 1.0, corrupting the rotation",
                "C) The attitude quaternion must be normalized only at the start",
                "D) Re-normalization is only needed for Euler angle representations",
            ],
            "answer": 1,
            "explanation": (
                "Unit quaternions represent rotations only when |q| = 1.  "
                "Floating-point arithmetic introduces tiny errors at each integration step. "
                "These accumulate, causing |q| to drift.  A quaternion with |q| ≠ 1 represents "
                "a 'rotation' that also scales vectors — incorrect behavior.  "
                "Re-normalizing every step (or every few steps) with q = q/|q| is cheap and "
                "maintains correctness.  This is analogous to orthonormalizing a DCM."
            ),
            "difficulty": "basic",
        },
    ],

    "magnetic_field": [
        {
            "text": (
                "At what point in a spacecraft's orbit will the magnetorquer "
                "torque be weakest (hardest to control attitude)?"
            ),
            "options": [
                "A) At the ascending node (equatorial crossing going north)",
                "B) At the poles (highest latitude)",
                "C) When the desired torque direction is aligned with the local B field",
                "D) When the spacecraft is in eclipse",
            ],
            "answer": 2,
            "explanation": (
                "The fundamental constraint: τ = m × B cannot produce torque along B̂.  "
                "When your desired torque direction is aligned with B, that torque is "
                "completely unachievable at that instant.  Eclipse (option D) cuts power "
                "but doesn't directly affect magnetorquer torque capability.  Poles "
                "have stronger field (better, not worse).  The answer is purely geometric: "
                "when desired torque ∥ B, control authority is zero."
            ),
            "difficulty": "intermediate",
        },
        {
            "text": (
                "A CubeSat at 500 km altitude is over the magnetic equator. "
                "Another is at 500 km over the magnetic pole. "
                "Which experiences a stronger magnetic field?"
            ),
            "options": [
                "A) Equatorial CubeSat — closer to the equatorial bulge",
                "B) Polar CubeSat — dipole field is stronger at higher latitudes",
                "C) They experience the same field — same altitude",
                "D) Depends on the time of year and solar activity",
            ],
            "answer": 1,
            "explanation": (
                "A magnetic dipole field is not spherically symmetric.  "
                "B ∝ √(1 + 3sin²(λ)) / r³  where λ is magnetic latitude.  "
                "At the magnetic equator (λ=0): B ∝ 1/r³.  "
                "At the magnetic pole (λ=90°): B ∝ 2/r³ — twice as strong!  "
                "This means magnetorquers produce about 2× more torque over the poles.  "
                "Same altitude means same r, so the latitude factor dominates."
            ),
            "difficulty": "intermediate",
        },
    ],

    "bdot_control": [
        {
            "text": (
                "After B-dot detumbling completes (ω ≈ 0), the controller goes silent "
                "(m_cmd ≈ 0).  Why?"
            ),
            "options": [
                "A) The algorithm detects zero angular velocity and shuts down",
                "B) When ω → 0, dB/dt → 0 (only orbital variation remains), so m = -k·ḃ → 0",
                "C) The magnetometer saturates at low field rates",
                "D) The gain k automatically decreases as ω decreases",
            ],
            "answer": 1,
            "explanation": (
                "The B-dot estimate ḃ = dB/dt includes two components: the rotation-induced "
                "term (-ω × B, which we want to cancel) and the orbital variation term "
                "(∂B/∂t due to changing position, much smaller: ~10⁻⁸ T/s vs. ~10⁻⁶ T/s "
                "for typical spin rates).  When ω → 0, only the orbital variation remains, "
                "and the resulting command is very small — effectively zero.  The algorithm "
                "naturally 'turns off' without explicit logic.  This is elegant: no mode "
                "switching required."
            ),
            "difficulty": "intermediate",
        },
        {
            "text": (
                "You double the B-dot gain k.  What is the MOST LIKELY consequence?"
            ),
            "options": [
                "A) Detumbling time halves with no other effect",
                "B) Faster detumbling, but risk of magnetorquer saturation at high initial spin",
                "C) The controller becomes unstable",
                "D) Detumbling time is unchanged — saturation limits the effective gain",
            ],
            "answer": 1,
            "explanation": (
                "Higher k → faster detumbling in the linear (unsaturated) regime.  "
                "However, m_cmd = -k × ḃ, and ḃ is large at high spin rates.  "
                "If 2k × ḃ_max > m_rod_max, the rod saturates and you lose the factor-of-2 "
                "benefit.  The controller remains stable (Lyapunov proof holds at saturation), "
                "but you waste power and may introduce noise-driven spurious commands.  "
                "Option C is wrong: B-dot is globally stable regardless of gain (for positive k)."
            ),
            "difficulty": "intermediate",
        },
        {
            "text": (
                "Which of the following best explains why you should alternate between "
                "magnetometer measurements and magnetorquer firings?"
            ),
            "options": [
                "A) Power budget: running both simultaneously draws too much current",
                "B) Magnetorquer current generates a local field that contaminates the B measurement",
                "C) The magnetometer and magnetorquers share a data bus that can't handle both",
                "D) Firing rods while measuring causes mechanical vibration that corrupts the reading",
            ],
            "answer": 1,
            "explanation": (
                "A magnetorquer carrying current generates its own magnetic field, which "
                "superposes on Earth's field at the magnetometer location.  If you measure "
                "while firing, you measure B_Earth + B_rod, giving a corrupt B-dot estimate "
                "and a corrupt dipole model for attitude determination.  The standard practice "
                "is to interleave: measure (rods off) → compute command → fire (rods on, "
                "no measurement) → repeat.  This is implemented as a simple timing cycle "
                "in the flight software."
            ),
            "difficulty": "advanced",
        },
    ],

    "attitude_determination": [
        {
            "text": (
                "TRIAD vs. QUEST: in what scenario does TRIAD give the WORST result "
                "relative to QUEST?"
            ),
            "options": [
                "A) When the two reference vectors are nearly parallel",
                "B) When one measurement has much lower noise than the other",
                "C) When the spacecraft is near the equator",
                "D) When the spacecraft is in eclipse",
            ],
            "answer": 0,
            "explanation": (
                "TRIAD forms the second triad vector as (r₁ × r₂)/|r₁ × r₂|.  When r₁ and r₂ "
                "are nearly parallel, their cross product is nearly zero and numerically "
                "unreliable.  QUEST, which solves the eigenvalue problem, handles this "
                "gracefully — it simply weights the nearly-parallel vector information "
                "appropriately.  The near-parallel case happens in practice when the Sun "
                "is near the magnetic axis direction, about twice per orbit for some orbits."
            ),
            "difficulty": "intermediate",
        },
        {
            "text": (
                "The QUEST algorithm finds the quaternion by maximizing the eigenvalue of "
                "what matrix?"
            ),
            "options": [
                "A) The inertia tensor I",
                "B) The B matrix (sum of weighted outer products)",
                "C) Davenport's K matrix (4×4 matrix built from measurement pairs)",
                "D) The direction cosine matrix R",
            ],
            "answer": 2,
            "explanation": (
                "Davenport's K matrix is the 4×4 symmetric matrix built from the measurements: "
                "K = [[σ, zᵀ], [z, S - σI]] where B = Σwᵢbᵢrᵢᵀ, σ = tr(B), S = B+Bᵀ, "
                "z is the antisymmetric part of B.  The optimal quaternion is the eigenvector "
                "corresponding to K's maximum eigenvalue.  This eigenvalue equals the maximum "
                "achievable value of Wahba's gain function."
            ),
            "difficulty": "advanced",
        },
    ],

    "pd_control": [
        {
            "text": (
                "The PD controller computes τ_des = -Kp·q_e_vec − Kd·ω. "
                "Why do we use the VECTOR PART of the error quaternion, not the full quaternion?"
            ),
            "options": [
                "A) The scalar part is always 1 for unit quaternions",
                "B) The vector part ≈ (θ/2)·n̂ for small errors — directly proportional to error angle and axis",
                "C) The scalar part causes numerical instability in the controller",
                "D) Using the full quaternion would double-count the rotation",
            ],
            "answer": 1,
            "explanation": (
                "For unit quaternion q_e = [q_vec, q_w], the vector part q_vec = n̂ sin(θ/2) "
                "where θ is the error angle and n̂ is the error axis.  For small errors, "
                "sin(θ/2) ≈ θ/2, so q_vec ≈ (θ/2)·n̂.  The Kp·q_vec term therefore acts "
                "like a restoring torque proportional to error angle, pointing in the right "
                "direction.  The scalar q_w = cos(θ/2) contains magnitude info but not "
                "direction — not directly useful as a torque command."
            ),
            "difficulty": "intermediate",
        },
        {
            "text": (
                "A PD controller computes τ_des = [0, 0, 5] µN·m, but the body-frame "
                "magnetic field is B = [0, 0, 35] µT.  What torque will actually be produced?"
            ),
            "options": [
                "A) [0, 0, 5] µN·m — the controller always produces the desired torque",
                "B) [0, 0, 0] N·m — the desired torque is exactly along B, so zero torque is produced",
                "C) [0, 0, 2.5] µN·m — half the desired torque due to the underactuation",
                "D) [5, 0, 0] µN·m — the controller redirects the torque to a controllable axis",
            ],
            "answer": 1,
            "explanation": (
                "τ_des = [0,0,5] µN·m is exactly parallel to B = [0,0,35] µT.  "
                "Since τ = m × B, and cross products are always perpendicular to B, "
                "there is NO magnetorquer command that produces torque along B.  "
                "The allocation m = (B × τ_des)/|B|² = (B × B×something)/... → 0 when τ ∥ B.  "
                "This is the fundamental underactuation: at this instant, you cannot correct "
                "an attitude error about the Z axis.  You must wait until the spacecraft "
                "orbits to a position where B rotates away from Z."
            ),
            "difficulty": "advanced",
        },
    ],

    "monte_carlo": [
        {
            "text": (
                "You run 100 Monte Carlo simulations and 87 converge (attitude settles). "
                "What does this tell you about the 13 that did NOT converge?"
            ),
            "options": [
                "A) The control algorithm is unstable and must be redesigned",
                "B) 13% is within normal variation — no action needed",
                "C) These runs likely had initial conditions or noise realizations at the "
                   "tail of the distribution — investigate the worst cases",
                "D) Run 100 more simulations to get better statistics",
            ],
            "answer": 2,
            "explanation": (
                "13/100 non-convergence is significant (87th percentile performance).  "
                "The right action is to examine those 13 runs: what were their initial "
                "spin rates, attitude errors, and noise realizations?  Are they just "
                "extreme outliers (>3σ), or does a pattern emerge (e.g., all had high "
                "initial Z spin)?  Understanding the failure mode guides either redesign "
                "(if systematic) or documentation of operating envelope (if tail-statistical).  "
                "Option D is also valid as a next step, but investigation comes first."
            ),
            "difficulty": "intermediate",
        },
        {
            "text": (
                "In the Monte Carlo setup, why do we randomize the initial TRUE ANOMALY "
                "(orbit position) as well as attitude and angular rates?"
            ),
            "options": [
                "A) To test all orbit positions — B field direction changes around the orbit",
                "B) Because we don't know when in the orbit the spacecraft deploys",
                "C) Both A and B — B field direction affects control torque AND we don't "
                   "know deployment timing",
                "D) True anomaly doesn't matter — two-body orbits are azimuthally symmetric",
            ],
            "answer": 2,
            "explanation": (
                "Both factors are relevant.  The magnetic field direction in body frame "
                "depends on where the spacecraft is in its orbit relative to Earth's dipole.  "
                "Detumbling effectiveness varies with orbit position.  Also, deployment "
                "timing is uncertain — we don't know at what point in the orbit the "
                "spacecraft will separate from the launch vehicle.  Option D is wrong: "
                "the dipole tilt breaks the azimuthal symmetry significantly."
            ),
            "difficulty": "advanced",
        },
    ],
}

from .sensor_quizzes import SENSOR_QUIZZES  # noqa: E402

QUIZZES.update(SENSOR_QUIZZES)

from .mission_quizzes import MISSION_QUIZZES  # noqa: E402

QUIZZES.update(MISSION_QUIZZES)

from .estimation_quizzes import ESTIMATION_QUIZZES  # noqa: E402

QUIZZES.update(ESTIMATION_QUIZZES)

from .cpp_quizzes import CPP_QUIZZES  # noqa: E402

QUIZZES.update(CPP_QUIZZES)

from .operations_quizzes import OPERATIONS_QUIZZES  # noqa: E402

QUIZZES.update(OPERATIONS_QUIZZES)

from .control_quizzes import CONTROL_QUIZZES  # noqa: E402

QUIZZES.update(CONTROL_QUIZZES)

from .imaging_quizzes import IMAGING_QUIZZES  # noqa: E402

QUIZZES.update(IMAGING_QUIZZES)

from .campaign_quizzes import CAMPAIGN_QUIZZES  # noqa: E402

QUIZZES.update(CAMPAIGN_QUIZZES)

from .design_quizzes import DESIGN_QUIZZES  # noqa: E402

QUIZZES.update(DESIGN_QUIZZES)

from .telemetry_quizzes import TELEMETRY_QUIZZES  # noqa: E402

QUIZZES.update(TELEMETRY_QUIZZES)

from .anomaly_quizzes import ANOMALY_QUIZZES  # noqa: E402

QUIZZES.update(ANOMALY_QUIZZES)

from .navigation_quizzes import NAVIGATION_QUIZZES  # noqa: E402

QUIZZES.update(NAVIGATION_QUIZZES)


def get_quiz_for_topic(topic_key: str) -> list[dict]:
    """Return list of quiz question dicts for the given topic."""
    return QUIZZES.get(topic_key, [])


def get_all_quizzes() -> list[dict]:
    """Return all quiz questions with topic key added."""
    all_q = []
    for topic, questions in QUIZZES.items():
        for q in questions:
            all_q.append({"topic": topic, **q})
    return all_q


def check_answer(question: dict, selected_index: int) -> tuple[bool, str]:
    """
    Check a selected answer.

    Returns
    -------
    (is_correct, explanation)
    """
    is_correct = selected_index == question["answer"]
    return is_correct, question["explanation"]
