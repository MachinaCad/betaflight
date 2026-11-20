"""Scripted virtual pilot: sticks for acro, angle and horizon flights.

Ported from Machina's probe P1c (spikes/cl_p01c_betaflight/bf_pilot.py); the acro pilot is the
probe's, bit for bit, at ``shift=0``. The pilot closes attitude, altitude and position loops around
the firmware through the sticks and flies a script: hover, then open-loop rate steps, angle
commands and a flip.

Acro: with ``rates_type = ACTUAL``, ``rc_rate = srate = 100`` and no expo, one microsecond of
stick is ``RATE_PER_US`` deg/s. Angle and horizon: a stick deflection of d microseconds commands
a tilt of d / 500 of ``angle_limit`` (60 degrees by default). Stick conventions: roll right, pitch
forward (nose down) and yaw left (counter-clockwise from above) are the positive FLU body rates and
angles; the yaw stick is reversed (stick right yaws clockwise), so ``yaw = 1500 - wz / RATE_PER_US``.

``shift`` moves the whole timeline (arming, release, script, end) by that many seconds: the
board-rate runs cut the 3 s DShot detection (``--dshot-detect-ms 0``) and fly 2 s earlier.
"""

from __future__ import annotations

import math

import numpy as np

RATE_PER_US = 2.0
ANGLE_LIMIT_DEG = 60.0
# Betaflight refuses to arm until DShot's 3 s protocol-detection delay has passed, and an arm
# switch raised while arming is blocked latches until it is lowered again; so arm at 3.5 s.
T_ARM = 3.5
T_RELEASE = 4.0
T_END = 11.0
Z_HOLD = 1.5
THROTTLE_HOVER = 1290.0
G = 9.80665
KP_ATT = 6.0  # rate command per radian of attitude error, 1/s
KP_Z, KD_Z, KI_Z = 80.0, 60.0, 20.0  # us/m, us/(m/s), us/(m s)
KP_XY, KD_XY = 1.0, 1.5  # (m/s^2)/m, (m/s^2)/(m/s)
MAX_RATE_DEG = 500.0
MAX_TILT = 0.35  # rad

# Segments: (start s, end s, (roll, pitch, yaw) deg/s or None for the attitude loop, throttle us).
# In angle and horizon scripts roll and pitch are tilt commands in degrees, yaw stays a rate.
HOVER: tuple = ()
YAW_STEP = ((6.0, 6.5, (None, None, 200.0), 0.0),)
ACRO = (
    (6.0, 6.25, (200.0, None, None), 0.0),
    (7.0, 7.25, (None, 200.0, None), 0.0),
    (8.0, 8.5, (None, None, 200.0), 0.0),
    (9.0, 9.3, (None, None, None), 150.0),
    (9.3, 9.8, (720.0, 0.0, 0.0), -150.0),
)
CHOP = ((6.0, 6.3, (None, None, None), -250.0),)
PUNCH = ((6.0, 6.4, (None, None, None), 710.0),)  # full throttle: rotors past 480 Hz, the 1 kHz notch ceiling
ANGLE_STEPS = (
    (6.0, 6.6, (15.0, None, None), 0.0),
    (7.0, 7.6, (-15.0, None, None), 0.0),
    (8.0, 8.6, (None, 15.0, None), 0.0),
    (9.0, 9.6, (None, -15.0, None), 0.0),
)
# Horizon blends the stick's rate (acro) with self-levelling that fades as the stick moves out, so
# a held deflection settles at a tilt where the two balance, not at d / 500 of angle_limit: the
# script deflects briefly, then centres that stick for 0.3 s (a tilt command of 0 is the centred
# stick), so the self-levelling acts alone, then hands the axis back to the position loop.
HORIZON_STEPS = (
    (6.0, 6.3, (5.0, None, None), 0.0),
    (6.3, 6.6, (0.0, None, None), 0.0),
    (7.0, 7.3, (-5.0, None, None), 0.0),
    (7.3, 7.6, (0.0, None, None), 0.0),
    (8.0, 8.3, (None, 5.0, None), 0.0),
    (8.3, 8.6, (None, 0.0, None), 0.0),
    (9.0, 9.3, (None, -5.0, None), 0.0),
    (9.3, 9.6, (None, 0.0, None), 0.0),
)
SCRIPTS = {
    "hover": HOVER,
    "yaw_step": YAW_STEP,
    "chop": CHOP,
    "acro": ACRO,
    "punch": PUNCH,
    "angle": ANGLE_STEPS,
    "horizon": HORIZON_STEPS,
}
MODE_OF_SCRIPT = {"angle": "angle", "horizon": "horizon"}


def qmul(a, b) -> np.ndarray:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ]
    )


def qconj(q) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]])


def qaxis(axis: int, angle: float) -> np.ndarray:
    q = np.zeros(4)
    q[0] = math.cos(angle / 2.0)
    q[1 + axis] = math.sin(angle / 2.0)
    return q


def yaw_of(q) -> float:
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def euler_flu(q) -> tuple[float, float, float]:
    """Roll (right wing down), pitch (nose down) and yaw (counter-clockwise) in radians, ZYX."""
    w, x, y, z = q
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    return roll, pitch, yaw_of(q)


def segments(script, shift: float = 0.0):
    return tuple((a + shift, b + shift, rates, dthr) for a, b, rates, dthr in script)


class Pilot:
    """Sticks (roll, pitch, throttle, yaw, aux1, aux2, aux3) in microseconds for each RC frame.

    ``mode`` is 'acro', 'angle' or 'horizon': AUX2 high selects angle, AUX3 high horizon (the
    harness's configuration). ``arm=False`` keeps the arm switch low throughout.
    """

    def __init__(
        self,
        script=ACRO,
        throttle_hover: float = THROTTLE_HOVER,
        *,
        shift: float = 0.0,
        mode: str = "acro",
        arm: bool = True,
    ):
        self.script = segments(script, shift)
        self.throttle_hover = throttle_hover
        self.t_arm, self.t_release = T_ARM + shift, T_RELEASE + shift
        self.mode = mode
        self.arm = arm
        self.iz = 0.0
        self.yaw_hold = 0.0
        self.t_last: float | None = None

    def segment(self, t: float):
        for seg in self.script:
            if seg[0] <= t < seg[1]:
                return seg
        return None

    def _aux(self, t: float) -> tuple[float, float, float]:
        aux1 = 1800.0 if self.arm and t >= self.t_arm else 1000.0
        return (
            aux1,
            1800.0 if self.mode == "angle" else 1000.0,
            1800.0 if self.mode == "horizon" else 1000.0,
        )

    def sticks(self, t: float, quad) -> tuple[float, ...]:
        dt = 0.0 if self.t_last is None else t - self.t_last
        self.t_last = t
        aux = self._aux(t)
        if t < self.t_arm + 0.1:
            return (1500.0, 1500.0, 1000.0, 1500.0, *aux)
        if t < self.t_release:
            ramp = (t - self.t_arm - 0.1) / (self.t_release - self.t_arm - 0.1)
            return (1500.0, 1500.0, 1000.0 + ramp * (self.throttle_hover - 1000.0), 1500.0, *aux)
        q = np.asarray(quad.quat, dtype=float)
        pos = np.asarray(quad.pos, dtype=float)
        vel = np.asarray(quad.vel, dtype=float)
        seg = self.segment(t)
        rates, dthr = (seg[2], seg[3]) if seg else ((None, None, None), 0.0)
        if rates[2] is not None:
            self.yaw_hold = yaw_of(q)
        a = np.clip(-KP_XY * pos[:2] - KD_XY * vel[:2], -3.0, 3.0)
        c, s = math.cos(self.yaw_hold), math.sin(self.yaw_hold)
        a_fwd, a_left = c * a[0] + s * a[1], -s * a[0] + c * a[1]
        pitch = float(np.clip(a_fwd / G, -MAX_TILT, MAX_TILT))
        roll = float(np.clip(-a_left / G, -MAX_TILT, MAX_TILT))
        ez = Z_HOLD - pos[2]
        if seg is None:
            self.iz += KI_Z * ez * dt
        tilt = max(1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]), 0.5)
        lift = self.throttle_hover - 1000.0 + self.iz + KP_Z * ez - KD_Z * vel[2]
        throttle = 1000.0 + lift / tilt + dthr
        if self.mode in ("angle", "horizon"):
            return self._level_sticks(q, roll, pitch, rates, throttle, aux)
        q_des = qmul(qaxis(2, self.yaw_hold), qmul(qaxis(1, pitch), qaxis(0, roll)))
        err = qmul(qconj(q), q_des)
        if err[0] < 0.0:
            err = -err
        w_deg = np.clip(np.degrees(KP_ATT * 2.0 * err[1:]), -MAX_RATE_DEG, MAX_RATE_DEG)
        for i, r in enumerate(rates):
            if r is not None:
                w_deg[i] = r
        return (
            1500.0 + w_deg[0] / RATE_PER_US,
            1500.0 + w_deg[1] / RATE_PER_US,
            throttle,
            1500.0 - w_deg[2] / RATE_PER_US,
            *aux,
        )

    def _level_sticks(self, q, roll, pitch, cmds, throttle, aux):
        """Angle and horizon: the sticks command tilt; the yaw stick commands a rate."""
        tilt_deg = [math.degrees(roll), math.degrees(pitch)]
        for i in range(2):
            if cmds[i] is not None:
                tilt_deg[i] = cmds[i]
        yaw_err = math.remainder(self.yaw_hold - yaw_of(q), 2.0 * math.pi)
        wz_deg = cmds[2] if cmds[2] is not None else math.degrees(KP_ATT * yaw_err)
        per_deg = 500.0 / ANGLE_LIMIT_DEG
        return (
            1500.0 + tilt_deg[0] * per_deg,
            1500.0 + tilt_deg[1] * per_deg,
            throttle,
            1500.0 - wz_deg / RATE_PER_US,
            *aux,
        )
