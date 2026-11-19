"""MuJoCo quadrotor with DC-motor dynamics: the plant the harness flies Betaflight on.

Ported from Machina's probe P1c (spikes/cl_p01c_betaflight/bf_quad.py). Body axes are FLU (x
forward, y left, z up), the world is ENU (z up). Motor order and positions are Betaflight's Quad X:
M1 rear right, M2 front right, M3 rear left, M4 front left. A rotor's spin sign is +1 when it turns
counter-clockwise seen from above (right-handed about +z). Betaflight's default, props in, is M1 CW,
M2 CCW, M3 CCW, M4 CW; ``yaw_motors_reversed = ON`` (props out) is the mirror image.

The step is a parameter: 1 ms reproduces the probe bit for bit; the board-rate checks step at the
gyro's period (125 us at 8 kHz), so that every gyro sample is the plant's state at its own tick.
"""

from __future__ import annotations

import math

import mujoco
import numpy as np

DT = 0.001
G = 9.80665
MASS = 0.6
ARM = 0.08  # motor offset along x and along y, m
POS_X = np.array([-ARM, ARM, -ARM, ARM])
POS_Y = np.array([-ARM, -ARM, ARM, ARM])
SPIN_PROPS_IN = (-1.0, 1.0, 1.0, -1.0)
SPIN_PROPS_OUT = (1.0, -1.0, -1.0, 1.0)
KV_RAD = 2450.0 * 2.0 * math.pi / 60.0  # rad/s per V; the torque constant is 1/KV_RAD
R_MOTOR = 0.08  # ohm
VBAT = 16.0  # V
J_ROTOR = 6e-6  # kg m^2, rotor and propeller
KF = 1e-6  # N per (rad/s)^2
KQ = 1.6e-8  # N m per (rad/s)^2
C_DRAG = 0.1  # N per m/s, linear body drag
POLE_PAIRS = 7  # 14 poles: the electrical speed is 7 times the rotor's

XML = """
<mujoco model="p01c_quad">
  <option timestep="{dt}" gravity="0 0 {g}" integrator="RK4"/>
  <worldbody>
    <body name="quad" pos="0 0 1.5">
      <freejoint/>
      <inertial pos="0 0 0" mass="{mass}" diaginertia="1e-3 1e-3 1.8e-3"/>
    </body>
  </worldbody>
</mujoco>
"""


def hover_command() -> float:
    """Motor command (0..1) whose steady speed lifts a quarter of the weight."""
    w = math.sqrt(MASS * G / 4.0 / KF)
    return (KQ * w * w * KV_RAD * R_MOTOR + w / KV_RAD) / VBAT


def pack_current(u, w) -> float:
    """Current drawn from the pack, A: the motors' currents (DC model) times their duty cycles."""
    u = np.clip(np.asarray(u, dtype=float), 0.0, 1.0)
    i_motor = np.maximum((u * VBAT - np.asarray(w) / KV_RAD) / R_MOTOR, 0.0)
    return float((u * i_motor).sum())


class Quad:
    """Rigid body in MuJoCo, four motors integrated alongside, held on a cradle until released.

    ``quat0`` is the cradle's attitude (w, x, y, z, FLU body to ENU world); the identity by default.
    """

    def __init__(self, spin=SPIN_PROPS_IN, z0: float = 1.5, dt: float = DT, quat0=None):
        self.dt = dt
        xml = XML.format(dt=dt, g=-G, mass=MASS)
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        self.d.qpos[2] = z0
        if quat0 is not None:
            q = np.asarray(quat0, dtype=float)
            self.d.qpos[3:7] = q / np.linalg.norm(q)
        mujoco.mj_forward(self.m, self.d)
        self.spin = np.asarray(spin, dtype=float)
        self.w = np.zeros(4)  # rotor speeds, rad/s, unsigned
        self.held = True
        self._r = np.zeros(9)
        self.f_body = self.rot().T @ np.array([0.0, 0.0, G])  # specific force, FLU body, m/s^2

    @property
    def pos(self):
        return self.d.qpos[0:3]

    @property
    def quat(self):
        """World-from-body quaternion, w x y z."""
        return self.d.qpos[3:7]

    @property
    def vel(self):
        return self.d.qvel[0:3]

    @property
    def omega(self):
        """Body rate in FLU body axes, rad/s."""
        return self.d.qvel[3:6]

    def rot(self) -> np.ndarray:
        mujoco.mju_quat2Mat(self._r, self.d.qpos[3:7])
        return self._r.reshape(3, 3)

    def step(self, u) -> None:
        dt = self.dt
        u = np.clip(np.asarray(u, dtype=float), 0.0, 1.0)
        current = (u * VBAT - self.w / KV_RAD) / R_MOTOR  # negative when braking
        dw = (current / KV_RAD - KQ * self.w * self.w) / J_ROTOR
        w_new = np.maximum(self.w + dw * dt, 0.0)
        dw = (w_new - self.w) / dt
        self.w = w_new
        w2 = w_new * w_new
        thrust = KF * w2
        total = float(thrust.sum())
        yaw = -float(self.spin @ (KQ * w2 + J_ROTOR * dw))
        torque = np.array([float(POS_Y @ thrust), -float(POS_X @ thrust), yaw])
        rot = self.rot()
        if self.held:
            self.f_body = rot.T @ np.array([0.0, 0.0, G])
            self.d.time += dt
            return
        drag = -C_DRAG * self.d.qvel[0:3]
        self.d.xfrc_applied[1, 0:3] = rot[:, 2] * total + drag
        self.d.xfrc_applied[1, 3:6] = rot @ torque
        mujoco.mj_step(self.m, self.d)
        self.f_body = (np.array([0.0, 0.0, total]) + rot.T @ drag) / MASS
