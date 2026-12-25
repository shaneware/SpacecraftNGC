"""
Guidance: where the spacecraft should point, and how it gets there.

Guidance produces a reference attitude q_ref with its rate ω_ref and acceleration ω̇_ref.
The pointing law then tracks the reference (control/laws.py PDWheels):

    τ = −Kp·q_e − Kd·(ω − ω_ref) + I·ω̇_ref + ω × (Iω + h)

Target attitudes.  Each fixes a primary body axis on a direction in space, which leaves
one rotation free: rotation about that axis.  A second body axis is pointed as close as
possible to a second direction, which fixes it (`two_vector_attitude`).

    SUN_POINT   array normal → Sun;        imager → as close to nadir as possible
    NADIR       imager → nadir;            array normal → as close to the Sun as possible
                                           (yaw steering: the array collects the most power)
    TARGET      imager → a fixed roll from  along-track axis → along the ground track,
                nadir, across the track,   in the 0° or 180° option that puts the array
                toward the target's strip  sunward

Push-broom imaging.  The imager's detector is one row of pixels across the track; the
image is built line by line as the ground moves under it.  So the boresight must sweep
the ground at the ground-track speed, not stare at the site: TARGET flies a strip.  The
roll (the cross-track off-nadir angle) is set once, from the site at mid-window, and held;
the orbit carries the detector row along the strip, and the site crosses it near
mid-window.  Holding the track axis along the ground track (Earth's rotation included)
keeps the rows perpendicular to the ground motion, so the lines do not smear sideways.

Slews.  The reference does not jump to a new target: it turns toward it about the
eigenaxis (the single axis that rotates one attitude into the other) with the rate
limited to ω_max and the rate change limited to α_max per second.  The speed toward
the target follows

    speed = min(ω_max, √(2 α_max θ), θ / T)

The square-root term is the speed from which a constant deceleration α_max stops
exactly at the target; the linear term takes over in the last degree, so the reference
settles smoothly instead of switching between accelerating and braking each step.  The
same rule follows a moving target (nadir, a ground site): the target's own rate is
added, and only the remaining difference is shaped.

Constraints.  `keep_out_margins` gives the star tracker's angles to the Sun and the Earth
limb, and the imager's angle to the Sun, each minus its keep-out.  Negative means
violated: a blinded star tracker, or sunlight into the imager.

The C++ (fsw_cpp/src/guidance.cpp) mirrors this file operation by operation.
"""

import numpy as np

from ..utils.quaternions import dcm_to_quat, quat_conj, quat_mult, quat_normalize, quat_rotate
from ..sensors.base import small_rotation
from ..utils.frames import gmst_rad

MU_EARTH = 3.986004418e14
R_EARTH_M = 6378137.0
OMEGA_EARTH = 7.2921150e-5
LINEAR_ZONE_S = 4.0              # T in the speed rule: time constant of the final approach
TARGET_RATE_STEP_S = 1.0         # finite-difference step for a moving target's rate
_Z = np.array([0.0, 0.0, 1.0])
_X = np.array([1.0, 0.0, 0.0])


def unit(v: np.ndarray) -> np.ndarray:
    return v / np.linalg.norm(v)


def angle_between(a: np.ndarray, b: np.ndarray) -> float:
    """Angle between two vectors (rad), accurate at every angle (atan2, not acos)."""
    return float(np.arctan2(np.linalg.norm(np.cross(a, b)), a @ b))


def two_vector_attitude(b1, e1, b2, e2) -> np.ndarray:
    """
    Body → ECI quaternion that puts body axis b1 on direction e1 exactly and body axis b2
    as close to e2 as b1 allows.  Builds an orthonormal triad in each frame and rotates one
    onto the other (the TRIAD construction).
    """
    t1b = unit(b1)
    t2b = unit(np.cross(b1, b2))
    t3b = np.cross(t1b, t2b)
    t1e = unit(e1)
    c = np.cross(e1, e2)
    if np.linalg.norm(c) < 1e-9 * np.linalg.norm(e1) * np.linalg.norm(e2):   # e2 along e1: any second axis
        c = np.cross(e1, _Z if abs(t1e[2]) < 0.9 else _X)
    t2e = unit(c)
    t3e = np.cross(t1e, t2e)
    R = np.column_stack((t1e, t2e, t3e)) @ np.column_stack((t1b, t2b, t3b)).T
    return dcm_to_quat(R)


def site_eci(lat: float, lon: float, alt: float, t: float, epoch_jd: float) -> np.ndarray:
    """Earth-fixed site (rad, rad, m) in ECI at flight time t: spherical Earth, sidereal rotation."""
    ang = lon + gmst_rad(epoch_jd + t / 86400.0)
    r = R_EARTH_M + alt
    return r * np.array([np.cos(lat) * np.cos(ang), np.cos(lat) * np.sin(ang), np.sin(lat)])


J2_EARTH = 1.08262668e-3


def accel_two_body(r: np.ndarray) -> np.ndarray:
    return -MU_EARTH / np.linalg.norm(r) ** 3 * r


def accel_j2(r: np.ndarray) -> np.ndarray:
    """Oblateness (J2) acceleration, ECI (see physics/orbit.py).  The flight software keeps its
    own copy of the constants and formula, as the C++ does."""
    x, y, z = r
    r2 = x * x + y * y + z * z
    s = 5.0 * z * z / r2
    k = -1.5 * J2_EARTH * MU_EARTH * R_EARTH_M * R_EARTH_M / (r2 * r2 * np.sqrt(r2))
    return k * np.array([x * (1.0 - s), y * (1.0 - s), z * (3.0 - s)])


def accel_gravity(r: np.ndarray) -> np.ndarray:
    return accel_two_body(r) + accel_j2(r)


def predict(r: np.ndarray, v: np.ndarray, dt: float, h: float = 10.0) -> tuple[np.ndarray, np.ndarray]:
    """Position and velocity dt seconds ahead under gravity with J2 (RK4, steps of at most h
    seconds).  Drag is left out: at 500 km it moves the orbit metres per orbit, J2 kilometres."""
    n = max(1, int(np.ceil(abs(dt) / h)))
    step = dt / n
    for _ in range(n):
        k1r, k1v = v, accel_gravity(r)
        k2r, k2v = v + 0.5 * step * k1v, accel_gravity(r + 0.5 * step * k1r)
        k3r, k3v = v + 0.5 * step * k2v, accel_gravity(r + 0.5 * step * k2r)
        k4r, k4v = v + step * k3v, accel_gravity(r + step * k3r)
        r = r + step / 6.0 * (k1r + 2.0 * k2r + 2.0 * k3r + k4r)
        v = v + step / 6.0 * (k1v + 2.0 * k2v + 2.0 * k3v + k4v)
    return r, v


class Layout:
    """The body axes guidance works with, read from FswParams."""

    def __init__(self, p):
        self.array = np.asarray(p.array_axis, float)
        self.payload = np.asarray(p.payload_axis, float)
        self.track = np.asarray(p.payload_track_axis, float)
        self.star = np.asarray(p.star_axis, float)
        self.has_star = bool(p.has_star_tracker)
        self.star_sun_excl, self.star_earth_excl = p.star_sun_excl, p.star_earth_excl
        self.payload_sun_excl = p.payload_sun_excl


def sun_point(L: Layout, r, sun) -> np.ndarray:
    return two_vector_attitude(L.array, sun, L.payload, -r)


def nadir(L: Layout, r, sun) -> np.ndarray:
    return two_vector_attitude(L.payload, -r, L.array, sun)


def ground_track_direction(r, v) -> np.ndarray:
    """Velocity relative to the rotating Earth: the direction the ground track runs."""
    return v - OMEGA_EARTH * np.cross(_Z, r)


def _strip_axes(r, v) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(nadir, along-track, cross-track) unit vectors: the frame a strip's roll is measured in."""
    n = unit(-r)
    gt = ground_track_direction(r, v)
    a = unit(gt - (gt @ n) * n)            # along track, made exactly horizontal
    return n, a, np.cross(a, n)


def strip_roll(r, v, site) -> float:
    """Roll (rad) from nadir, about the along-track axis, that puts the strip over `site`:
    the cross-track part of the line of sight.  Its along-track part only moves the
    moment the site crosses the detector row."""
    n, _, c = _strip_axes(r, v)
    los = site - r
    return float(np.arctan2(los @ c, los @ n))


def strip(L: Layout, r, v, roll: float, sign: float) -> np.ndarray:
    """Push-broom strip attitude: imager `roll` from nadir across the track, track axis along ±the ground track."""
    n, a, c = _strip_axes(r, v)
    return two_vector_attitude(L.payload, np.cos(roll) * n + np.sin(roll) * c, L.track, sign * a)


def sunward_strip(L: Layout, r, v, roll: float, sun) -> tuple[np.ndarray, float]:
    """
    (attitude, sign) for a strip, with the yaw about the boresight (track axis forward or
    backward) that turns the array more toward the Sun.  Both image the same strip, one
    with the image upside down.  The flight software and the ground planner both call
    this, so they choose the same attitude.
    """
    best = None
    for sign in (1.0, -1.0):
        q = strip(L, r, v, roll, sign)
        lit = quat_rotate(q, L.array) @ sun
        if best is None or lit > best[2]:
            best = (q, sign, lit)
    return best[0], best[1]


def slew_time(theta: float, rate_max: float, accel_max: float) -> float:
    """
    Time for Slew to turn theta (rad) from rest to rest, ignoring the final linear zone:
    a trapezoid (accelerate, cruise, brake) if the cruise rate is reached, else a
    triangle.  Reaching rate_max takes rate_max/α and covers rate_max²/(2α), twice.
    """
    if theta * accel_max >= rate_max * rate_max:
        return theta / rate_max + rate_max / accel_max
    return 2.0 * np.sqrt(theta / accel_max)


def keep_out_margins(L: Layout, q, r, sun) -> tuple[float, float, float]:
    """(star–Sun, star–Earth limb, imager–Sun) angles minus their keep-outs (rad)."""
    star_sun = star_earth = np.pi
    if L.has_star:
        b = quat_rotate(q, L.star)
        star_sun = angle_between(b, sun) - L.star_sun_excl
        earth_radius = np.arcsin(min(1.0, R_EARTH_M / np.linalg.norm(r)))
        star_earth = angle_between(b, -r) - earth_radius - L.star_earth_excl
    payload_sun = angle_between(quat_rotate(q, L.payload), sun) - L.payload_sun_excl
    return star_sun, star_earth, payload_sun


def rate_between(q0: np.ndarray, q1: np.ndarray, dt: float) -> np.ndarray:
    """Body rate (in q0's axes) that turns q0 into q1 in dt: 2·vec(q0⁻¹ ⊗ q1)/dt, small-angle."""
    dq = quat_mult(quat_conj(q0), q1)
    if dq[3] < 0.0:
        dq = -dq
    return 2.0 * dq[:3] / dt


def brake_speed(theta: float, w_along: float, accel: float, dt: float) -> float:
    """
    The fastest rate for the end of this step from which braking at `accel` still stops
    within `theta`, in steps of dt.  The body turns by the average rate over a step, so
    from rate v braking covers exactly v²/(2·accel) (a sum of trapezoids).  After this
    step the turn left is theta − (w_along + v)·dt/2; requiring v²/(2a) ≤ that gives

        v = −a·dt/2 + √((a·dt/2)² + 2a·(theta − w_along·dt/2))

    The continuous rule √(2a·theta) ignores the step and, at 0.5 °/s and 1 Hz, stops
    up to half a degree short.
    """
    h = 0.5 * accel * dt
    room = theta - 0.5 * max(w_along, 0.0) * dt
    return max(0.0, -h + np.sqrt(h * h + 2.0 * accel * max(room, 0.0)))


class Slew:
    """The reference attitude and rate, shaped toward a (possibly moving) target."""

    def __init__(self, rate_max: float, accel_max: float):
        self.rate_max, self.accel_max = rate_max, accel_max
        self.q_ref = np.array([0.0, 0.0, 0.0, 1.0])
        self.w_ref = np.zeros(3)

    def reset(self, q: np.ndarray, omega: np.ndarray):
        """Start from the current attitude and rate, so the reference does not jump."""
        self.q_ref = q.copy()
        self.w_ref = omega.copy()

    def step(self, q_tgt: np.ndarray, w_tgt: np.ndarray, dt: float):
        """
        Reference (q_ref, ω_ref, ω̇_ref) at the start of this step; then advances to the next.

        The reference must move the way the body can.  The wheels hold one torque for the
        whole step (zero-order hold), so the body's rate changes linearly from ω_ref to
        ω_ref + ω̇_ref·dt and it turns by the average rate times dt.  The reference therefore
        reports the start-of-step rate (what the gyro reads now) and turns by the average.
        Reporting the end-of-step rate and turning by it gives a reference that leads the
        body by ω̇·dt²/2 each step: 0.025° a step at 0.05 °/s², a quarter degree over a
        10 s brake, which the loop then has to chase (found under ADCS-005, Phase 5).
        """
        q_e = quat_mult(quat_conj(self.q_ref), q_tgt)      # rotation from the reference to the target
        if q_e[3] < 0.0:
            q_e = -q_e
        s = np.linalg.norm(q_e[:3])
        theta = 2.0 * np.arctan2(s, q_e[3])
        w_tgt_ref = quat_rotate(q_e, w_tgt)                 # target's rate, in reference axes
        w_rel = self.w_ref - w_tgt_ref
        want = np.zeros(3)
        if s > 1e-15:
            speed = min(self.rate_max, brake_speed(theta, np.dot(w_rel, q_e[:3] / s), self.accel_max, dt),
                        theta / LINEAR_ZONE_S)
            want = (q_e[:3] / s) * speed
        dw = want - w_rel
        n = np.linalg.norm(dw)
        lim = self.accel_max * dt
        if n > lim:
            dw = dw * (lim / n)
        w_next = w_rel + dw + w_tgt_ref
        w_now = self.w_ref
        w_dot = (w_next - w_now) / dt
        q_out = self.q_ref.copy()
        self.w_ref = w_next
        self.q_ref = quat_normalize(quat_mult(self.q_ref, small_rotation(0.5 * (w_now + w_next) * dt)))
        return q_out, w_now, w_dot
