"""Tests of the harness pieces that run without Betaflight (machina/run.sh pytest)."""

import math
import struct

import bf_packets as pk
import msp
import numpy as np
import pytest
from bf_pilot import ANGLE_STEPS, YAW_STEP, Pilot, euler_flu, qaxis, qmul
from bf_quad import SPIN_PROPS_IN, SPIN_PROPS_OUT, Quad, hover_command, pack_current


@pytest.mark.parametrize("erpm", [1_500.0, 9_000.0, 81_060.0, 250_000.0])
def test_erpm_round_trip_through_betaflight_decoder(erpm):
    raw = pk.erpm_encode(erpm)
    assert raw < 0x1000
    assert abs(pk.erpm_decode(raw) - erpm) <= 0.005 * erpm + 100


def test_erpm_below_threshold_reads_as_zero_and_a_zero_period_is_invalid():
    assert pk.erpm_encode(500.0) == pk.ERPM_ZERO
    assert pk.erpm_decode(pk.ERPM_ZERO) == 0
    assert pk.erpm_decode(0) is None  # the fork's frame for an ESC that did not answer


def test_electrical_speed_is_pole_pairs_times_the_rotor_speed():
    w = 800.0  # rad/s
    assert pk.erpm_from_electrical(7 * w) == pytest.approx(pk.erpm_from_omega(w, poles=14))
    assert pk.erpm_from_electrical(-7 * w) == pk.erpm_from_electrical(7 * w)


def test_packet_sizes_match_the_fork():
    assert pk.LS_STATE.size == 216 and pk.LS_REPLY.size == 88
    assert pk.V1_STATE.size == 288 and pk.V1_REPLY.size == 200
    assert struct.pack("<I", pk.MAGIC) == b"MBF1"


def test_v1_state_carries_seq_time_speeds_battery_and_flags():
    fdm = tuple(float(i) for i in range(18))
    data = pk.pack_v1(7, 875_000, fdm, (1.0, 2.0, 3.0, 4.0), rc_fresh=True, rc_lost=True, battery=(15.2, 12.5))
    f = pk.V1_STATE.unpack(data)
    assert f[:5] == (pk.MAGIC, 1, 288, 7, 875_000)
    assert f[5:23] == fdm
    assert f[23:31] == (1.0, 2.0, 3.0, 4.0, 0.0, 0.0, 0.0, 0.0)
    assert f[31:33] == (15.2, 12.5)
    assert f[-2] == pk.FLAG_RC_FRESH | pk.FLAG_RC_LOST | pk.FLAG_BATTERY
    assert f[-1] == 0b1111  # every ESC given a speed answered
    assert pk.V1_STATE.unpack(pk.pack_v1(0, 0, fdm))[-2] == 0


def test_v1_reply_round_trip():
    values = [pk.MAGIC, 1, 200, 9, 1_125_000] + [0.5] * 8 + [300.0] * 8 + [299.0] * 8
    values += [1.0, 2.0, 3.0, 1.5, 2.5, 3.5, 0x200, pk.STATUS_ARMED | pk.STATUS_RX_RECEIVING, 0, 4]
    values += [10.0, -5.0, 270.0, pk.ANGLE_MODE, 1600, 1598, 500, 510, 12, 0, 0, 4, 0, 0]
    r = pk.ReplyV1.unpack(pk.V1_REPLY.pack(*values))
    assert (r.seq, r.t_ns, r.motor_count, r.armed) == (9, 1_125_000, 4, True)
    assert r.attitude_deg == (10.0, -5.0, 270.0)
    assert (r.battery_cv, r.battery_latest_cv, r.amperage_ca, r.amperage_latest_ca, r.battery_cells) == (1600, 1598, 500, 510, 4)
    with pytest.raises(ValueError):
        pk.ReplyV1.unpack(pk.V1_REPLY.pack(*([0xDEADBEEF] + values[1:])))


@pytest.mark.parametrize(("rate", "k", "t_ns"), [(8000, 3, 375_000), (3200, 1, 312_500), (6664, 7, 1_050_420)])
def test_ticks_are_c5s_integer_ns(rate, k, t_ns):
    assert pk.tick_ns(k, rate) == t_ns
    assert pk.tick_ns(rate, rate) == 1_000_000_000


def test_fdm_fields_follow_gazebo_bridge_signs():
    args = (1.0, (0.1, 0.2, 0.3), (0.0, 0.0, 9.8), (1, 0, 0, 0), (0, 0, 0), (8.5, 47.4, 0.0))
    f = pk.fdm_fields(*args)
    assert len(pk.STATE.pack(*f)) == 144
    assert f[1:4] == (0.1, -0.2, 0.3)
    assert f[4:7] == (-0.0, -0.0, -9.8)
    assert f[17] == pytest.approx(101325.0)
    assert pk.fdm_fields(*args, yaw_sign=-1.0)[1:4] == (0.1, -0.2, -0.3)
    assert pk.fdm_fields(*args, acc_sign=-1.0)[4:7] == (0.0, 0.0, 9.8)


def spun_up(spin, z0=1.5, dt=1e-3):
    quad = Quad(spin, z0, dt=dt)
    u = np.full(4, hover_command())
    for _ in range(round(0.5 / dt)):
        quad.step(u)
    quad.held = False
    return quad, u


@pytest.mark.parametrize("dt", [1e-3, 1.0 / 8000])
def test_hover_command_holds_altitude_at_either_step(dt):
    quad, u = spun_up(SPIN_PROPS_IN, dt=dt)
    for _ in range(round(0.3 / dt)):
        quad.step(u)
    assert abs(quad.vel[2]) < 0.02
    assert np.abs(quad.omega).max() < 1e-6


@pytest.mark.parametrize(
    ("delta", "axis", "spin", "sign"),
    [
        ((-1, -1, 1, 1), 0, SPIN_PROPS_IN, 1),  # left motors up: roll right
        ((1, -1, 1, -1), 1, SPIN_PROPS_IN, 1),  # rear motors up: nose down
        ((1, -1, -1, 1), 2, SPIN_PROPS_IN, 1),  # props in, clockwise pair up: yaw left
        ((1, -1, -1, 1), 2, SPIN_PROPS_OUT, -1),  # mirrored rotors: yaw right
    ],
)
def test_motor_mix_signs_match_betaflight_quad_x(delta, axis, spin, sign):
    quad, u = spun_up(spin)
    u = u + 0.01 * np.array(delta, dtype=float)
    for _ in range(100):
        quad.step(u)
    w = quad.omega
    assert sign * w[axis] > 0.05
    assert np.abs(np.delete(w, axis)).max() < 0.1 * abs(w[axis])


def test_cradle_attitude_and_its_specific_force():
    q = qmul(qaxis(2, 0.5), qmul(qaxis(1, math.radians(15)), qaxis(0, math.radians(20))))
    quad = Quad(quat0=q)
    roll, pitch, yaw = euler_flu(quad.quat)
    assert (math.degrees(roll), math.degrees(pitch), yaw) == pytest.approx((20.0, 15.0, 0.5))
    # Nose down: gravity's reaction has a component along -x body; right wing down: along +y
    assert quad.f_body[0] < 0 and quad.f_body[1] > 0
    assert np.linalg.norm(quad.f_body) == pytest.approx(9.80665)


def test_pack_current_is_zero_at_rest_and_grows_with_throttle():
    assert pack_current(np.zeros(4), np.zeros(4)) == 0.0
    assert pack_current(np.full(4, 0.5), np.zeros(4)) > pack_current(np.full(4, 0.3), np.zeros(4)) > 0.0


def test_pilot_yaw_left_step_pushes_yaw_stick_left():
    quad, _ = spun_up(SPIN_PROPS_IN)
    _, _, throttle, yaw, aux1, aux2, aux3 = Pilot(YAW_STEP).sticks(6.1, quad)
    assert yaw == pytest.approx(1500.0 - 100.0)
    assert aux1 > 1700 and 1000 < throttle < 2000 and aux2 == aux3 == 1000


def test_pilot_angle_mode_commands_tilt_with_its_sign():
    quad, _ = spun_up(SPIN_PROPS_IN)
    pilot = Pilot(ANGLE_STEPS, mode="angle", shift=-2.0)
    roll, *_, aux2, aux3 = pilot.sticks(4.1, quad)  # roll +15 deg
    assert roll == pytest.approx(1500.0 + 15.0 * 500.0 / 60.0)
    assert aux2 > 1700 and aux3 == 1000
    _, pitch, *_ = pilot.sticks(7.1, quad)  # pitch -15 deg (nose up)
    assert pitch == pytest.approx(1500.0 - 15.0 * 500.0 / 60.0)


def test_msp_frames_and_replies():
    assert msp.frame(msp.MSP_STATUS) == b"$M<\x00ee"
    payload = struct.pack("<BHHhH", 160, 12, 0, 2000, 1480)
    assert msp.parse_analog(payload) == {"mah": 12, "amperage_ca": 2000, "voltage_cv": 1480}
    ids = bytes([0, 1, 2, 27])
    assert msp.box_active(ids, 0b0010, msp.BOX_ANGLE) is True
    assert msp.box_active(ids, 0b0010, msp.BOX_FAILSAFE) is False
    assert msp.box_active(ids, 0b0010, 46) is None
