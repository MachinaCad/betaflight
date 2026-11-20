"""Packet layouts, frame conversions and eRPM coding of the fork's SITL (lockstep and paced).

Stock SITL, Gazebo bridge (``ENABLE_GAZEBO_BRIDGE=1``, the default):

- state -> UDP 9003, ``fdm_packet`` ``<18d``: t, gyro[3] rad/s, acc[3] m/s^2, quat wxyz[4],
  vel[3], pos[3], pressure.
- RC -> UDP 9004, ``rc_packet`` ``<d16H``: t, 16 channels (AETR, AUX1 is channel 4).
- motors <- UDP 9002, ``servo_packet`` ``<4f``: normalised motor outputs, 0..1.

Lockstep (``--lockstep``), packet version 0 (Machina's probe P1c, kept as is):

- state -> 9003 ``<18d4d16HII``: fdm_packet, eRPM[4], rc[16], flags (bit 0: rc fresh), spare.
- reply <- 9002 ``<d4f4f4f3f3fII``: t echo, motor[4], motorHz[4], notchHz[4], gyroADC[3],
  gyroADCf[3] (deg/s), armingDisableFlags, armed.

Lockstep, packet version 1 (the fork's ``lockstepStateV1_t`` and ``lockstepReplyV1_t``, sitl.c):

- state -> 9003, 288 bytes ``<IHHQq18d8d2d16HII``: magic, version, size, seq, t_ns, fdm_packet,
  electrical speed[8] (rad/s), battery V, battery A, rc[16], flags, telemetry-valid bits.
- reply <- 9002, 200 bytes ``<IHHQq8f8f8f3f3fIIII3fIHHiiiBBBBI``: magic, version, size, seq echo,
  t_ns echo, motor[8], motorHz[8], notchHz[8], gyroADC[3], gyroADCf[3], armingDisableFlags,
  status, packetErrors, motorCount, attitude[3] (deg), flightModeFlags, battery 0.01 V (filtered,
  latest), current 0.01 A (filtered, latest), mAh drawn, failsafe phase, battery state, cell
  count, two reserved fields.

``--port-offset N`` adds N to every port.

The bridge's form (Machina's w1-s7-betaflight-bridge, plugins/core_autopilot/betaflight/packets.py),
also accepted: a version 0 state followed by an ``MBXT`` block of version 1 (``<4sHHIIffHH64s``,
92 bytes: magic, version, size, seq, flags, battery V, battery A, MSP command and length, payload),
answered by the version 0 reply followed by an ``MBXT`` reply block (``MBXT_REPLY``, 284 bytes), on
the AF_UNIX seqpacket socket of ``--lockstep-socket``.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass

STATE = struct.Struct("<18d")
RC = struct.Struct("<d16H")
MOTOR = struct.Struct("<4f")
LS_STATE = struct.Struct("<18d4d16HII")
LS_REPLY = struct.Struct("<d4f4f4f3f3fII")
V1_STATE = struct.Struct("<IHHQq18d8d2d16HII")
V1_REPLY = struct.Struct("<IHHQq8f8f8f3f3fIIII3fIHHiiiBBBBI")
MBXT_STATE = struct.Struct("<4sHHIIffHH64s")
MBXT_REPLY = struct.Struct("<4sHHI11I4f4h3ff3f3f3f4fhhHH128s")
MBXT_BATTERY, MBXT_C2_ATTITUDE, MBXT_MSP = 1, 2, 4
MAGIC = 0x3146424D  # "MBF1" in little-endian byte order
VERSION_1 = 1
MOTORS_V1 = 8
PORT_PWM, PORT_STATE, PORT_RC = 9002, 9003, 9004
TCP_UART1 = 5761  # MSP on UART1
GRAVITY = 9.80665
MOTOR_POLES = 14
ERPM_ZERO = 0x0FFF

FLAG_RC_FRESH = 1 << 0
FLAG_BATTERY = 1 << 1
FLAG_RC_LOST = 1 << 2

STATUS_ARMED = 1 << 0
STATUS_FAILSAFE = 1 << 1
STATUS_RX_RECEIVING = 1 << 2
STATUS_SEQUENCE_ERROR = 1 << 3
STATUS_TIME_ERROR = 1 << 4
STATUS_VERSION_ERROR = 1 << 5
STATUS_IMU_CLAMPED = 1 << 6
STATUS_BATTERY_CLAMPED = 1 << 7
STATUS_ERRORS = STATUS_SEQUENCE_ERROR | STATUS_TIME_ERROR | STATUS_VERSION_ERROR

# Betaflight's flightModeFlags (fc/runtime_config.h) and arming-disable flags used by the checks
ANGLE_MODE = 1 << 0
HORIZON_MODE = 1 << 1
FAILSAFE_MODE = 1 << 10
ARMING_DISABLED_BOOT_GRACE_TIME = 1 << 9


def addr(port: int, offset: int = 0) -> tuple[str, int]:
    return ("127.0.0.1", port + offset)


def fdm_fields(t, omega_flu, f_flu, quat_wxyz, vel, pos, yaw_sign=1.0, acc_sign=1.0):
    """The 18 doubles of ``fdm_packet`` for a body rate and a specific force in FLU axes.

    Betaflight's body axes are FLU: roll right, nose down and yaw counter-clockwise (seen from
    above) are positive. ``sitl.c`` maps roll = rpy[0], pitch = -rpy[1] and yaw = +rpy[2] (Gazebo
    bridge), and acc = -xyz, so the bridge sends gyro (wx, -wy, wz) and acc -f. ``yaw_sign=-1``
    is a negative control (the legacy bridges' yaw polarity), and so is ``acc_sign=-1`` (the
    accelerometer not negated).
    """
    wx, wy, wz = (float(v) for v in omega_flu)
    pressure = 101325.0 * (1.0 - 2.25577e-5 * float(pos[2])) ** 5.25588
    acc = tuple(-acc_sign * float(v) for v in f_flu)
    return (
        float(t),
        wx,
        -wy,
        yaw_sign * wz,
        *acc,
        *(float(v) for v in quat_wxyz),
        *(float(v) for v in vel),
        *(float(v) for v in pos),
        pressure,
    )


def channels(roll, pitch, throttle, yaw, aux1, aux2=1000.0, aux3=1000.0) -> tuple[int, ...]:
    """Sixteen RC channels in microseconds, AETR then AUX1 to AUX3; the spare ones sit at 1000."""
    sticks = (roll, pitch, throttle, yaw, aux1, aux2, aux3)
    return tuple(min(2000, max(1000, round(v))) for v in sticks) + (1000,) * 9


def erpm_from_omega(omega_rad_s: float, poles: int = MOTOR_POLES) -> float:
    """Electrical RPM of a motor turning at ``omega_rad_s``."""
    return omega_rad_s * 60.0 / (2.0 * math.pi) * poles / 2


def erpm_from_electrical(speed_rad_s: float) -> float:
    """Electrical RPM of an electrical angular speed, as the fork converts version 1's field."""
    return abs(speed_rad_s) * 60.0 / (2.0 * math.pi)


def erpm_encode(erpm: float) -> int:
    """Bidirectional-DShot telemetry value ``eeem mmmm mmmm`` (GCR period in microseconds).

    Mirrors ``lockstepInjectTelemetry`` in sitl.c.
    """
    if erpm <= 1000.0:
        return ERPM_ZERO
    period = math.floor(60e6 / erpm + 0.5)
    e = 0
    while (period >> e) >= 512 and e < 7:
        e += 1
    if (period >> e) >= 512:
        return ERPM_ZERO
    return (e << 9) | (period >> e)


def erpm_decode(raw: int) -> int | None:
    """eRPM of a telemetry value, as Betaflight's ``dshot_decode_eRPM_telemetry_value``."""
    if raw == ERPM_ZERO:
        return 0
    value = ((raw & 0x01FF) << ((raw & 0xFE00) >> 9)) & 0xFFFF
    if not value:
        return None
    return (1_000_000 * 60 // 100 + value // 2) // value * 100


def tick_ns(seq: int, rate_hz: int, t0_ns: int = 0) -> int:
    """C5's tick of sample ``seq`` at an integer rate: t0 + floor(seq * 1e9 / rate), integer ns."""
    return t0_ns + seq * 1_000_000_000 // rate_hz


def pack_v1(
    seq: int,
    t_ns: int,
    fdm: tuple[float, ...],
    electrical_speed=(),
    rc=(1000,) * 16,
    *,
    rc_fresh: bool = False,
    rc_lost: bool = False,
    battery: tuple[float, float] | None = None,
    telemetry_valid: int | None = None,
    magic: int = MAGIC,
    version: int = VERSION_1,
) -> bytes:
    """A version 1 state packet. ``telemetry_valid`` defaults to every ESC given a speed."""
    speeds = [float(v) for v in electrical_speed] + [0.0] * (MOTORS_V1 - len(electrical_speed))
    valid = (1 << len(electrical_speed)) - 1 if telemetry_valid is None else telemetry_valid
    flags = (FLAG_RC_FRESH if rc_fresh else 0) | (FLAG_RC_LOST if rc_lost else 0)
    volts, amps = 0.0, 0.0
    if battery is not None:
        flags |= FLAG_BATTERY
        volts, amps = battery
    return V1_STATE.pack(
        magic, version, V1_STATE.size, seq, t_ns, *fdm, *speeds, volts, amps, *rc, flags, valid
    )


@dataclass(frozen=True)
class ReplyV1:
    """A version 1 reply, unpacked."""

    seq: int
    t_ns: int
    motor: tuple[float, ...]
    motor_hz: tuple[float, ...]
    notch_hz: tuple[float, ...]
    gyro_dps: tuple[float, float, float]
    gyro_filtered_dps: tuple[float, float, float]
    arming_disable_flags: int
    status: int
    packet_errors: int
    motor_count: int
    attitude_deg: tuple[float, float, float]
    flight_mode_flags: int
    battery_cv: int
    battery_latest_cv: int
    amperage_ca: int
    amperage_latest_ca: int
    mah_drawn: int
    failsafe_phase: int
    battery_state: int
    battery_cells: int

    @property
    def armed(self) -> bool:
        return bool(self.status & STATUS_ARMED)

    @classmethod
    def unpack(cls, data: bytes) -> ReplyV1:
        if len(data) != V1_REPLY.size:
            raise ValueError(f"a version 1 reply is {V1_REPLY.size} bytes, not {len(data)}")
        f = V1_REPLY.unpack(data)
        if f[0] != MAGIC or f[1] != VERSION_1 or f[2] != V1_REPLY.size:
            raise ValueError(f"not a version 1 reply: magic {f[0]:#x}, version {f[1]}, size {f[2]}")
        return cls(
            seq=f[3],
            t_ns=f[4],
            motor=f[5:13],
            motor_hz=f[13:21],
            notch_hz=f[21:29],
            gyro_dps=f[29:32],
            gyro_filtered_dps=f[32:35],
            arming_disable_flags=f[35],
            status=f[36],
            packet_errors=f[37],
            motor_count=f[38],
            attitude_deg=f[39:42],
            flight_mode_flags=f[42],
            battery_cv=f[43],
            battery_latest_cv=f[44],
            amperage_ca=f[45],
            amperage_latest_ca=f[46],
            mah_drawn=f[47],
            failsafe_phase=f[48],
            battery_state=f[49],
            battery_cells=f[50],
        )
