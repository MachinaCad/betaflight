"""The fork's fast checks: each flies the SITL in lockstep and holds it to stated criteria.

    python checks.py --out /out [name ...]      (in the run image; machina/run.sh checks)

Checks: spike_v0, board_rate, esc_telemetry, signs, angle_horizon, attitude, sequence, extension,
ports, boot, determinism, bridge_form. Each writes ``<out>/checks/<name>.json`` with its criteria, the measured
values and pass or fail; the exit code is 1 if any check fails. They are the fast checks of
docs/research/rig/plan.md (track D): P1's full criteria (1,000 runs per scenario, a
pre-registered spread) run through the bridge (w1-s7-betaflight-bridge).
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import bf_packets as pk
import bf_probe as bp
import msp
import numpy as np
from bf_pilot import SCRIPTS, euler_flu, qaxis, qmul, segments

BOARD_HZ = 8000  # MPU-6000, ICM-426xx and the other InvenSense gyros (gyro_sync.c)
SHIFT = -2.0  # board-rate runs cut the DShot detection and fly 2 s earlier
# The probe's numbers (spikes/cl_p01c_betaflight/README.md, results.json), and the trajectory hash
# its own scripts give on this workstation (docs/research/rig/firmware/betaflight-2026.6.2.md)
SPIKE_ACRO = {"armed_at": 3.504, "notch_median_hz": 0.233, "notch_p99_hz": 6.835}
SPIKE_RATES = (198.6, 198.9, 200.5, 719.4)
SPIKE_ACRO_HASH = "bf3576e0c25850d03c97780c89225dd6910f9de119d440647e45a0fd00fc26e0"
GYRO_LSB = 2000.0 / 32768.0  # deg/s per count: the virtual gyro's GYRO_SCALE_2000DPS
SITL_GYRO_SCALE = 16.4  # counts per deg/s that sitl.c writes (GYRO_SCALE)
COL = {c: i for i, c in enumerate(bp.RCOLS)}
CHECKS = {}


def check(fn):
    CHECKS[fn.__name__] = fn
    return fn


class Result:
    def __init__(self, name: str):
        self.name, self.criteria, self.data = name, [], {}

    def expect(self, text: str, ok, value=None) -> bool:
        self.criteria.append({"criterion": text, "passed": bool(ok), "value": _plain(value)})
        return bool(ok)

    @property
    def passed(self) -> bool:
        return all(c["passed"] for c in self.criteria)

    def dump(self) -> dict:
        return {"check": self.name, "passed": self.passed, "criteria": self.criteria, "data": _plain(self.data)}


def _plain(v):
    if isinstance(v, dict):
        return {str(k): _plain(x) for k, x in v.items()}
    if isinstance(v, list | tuple):
        return [_plain(x) for x in v]
    if isinstance(v, np.generic):
        return v.item()
    if isinstance(v, np.ndarray):
        return v.tolist()
    return v


def board(**kw) -> bp.Flight:
    """A version 1 flight at the board's rate, the DShot detection cut, 2 s earlier."""
    return bp.Flight(**({"packet": "v1", "gyro_rate": BOARD_HZ, "shift": SHIFT, "dshot_detect_ms": 0} | kw))


def run(f: bp.Flight, work: Path, hooks=(), log=None):
    eeprom = bp.provision(f, work)
    return bp.fly(f, eeprom, work, hooks, log_copy=log)


def armed_rows(rc: np.ndarray) -> np.ndarray:
    return (rc[:, COL["status"]].astype(np.int64) & pk.STATUS_ARMED) != 0


# --------------------------------------------------------------------------------------------
# The spike, in the fork, on version 0 packets


@check
def spike_v0(r: Result, work: Path, opt) -> None:
    """The probe's acro run on the probe's packet at 1 kHz: its numbers, and its trajectory."""
    res, _, _, _ = run(bp.Flight(packet="v0", script="acro"), work)
    r.data = {k: res.get(k) for k in ("traj_sha256", "armed_at", "notch_err_hz", "segments", "speedup")}
    r.expect("no deadlock, all 11,000 steps", not res["deadlock"] and res["steps"] == 11000, res["steps"])
    r.expect("armed at 3.504 s", res["armed_at"] == SPIKE_ACRO["armed_at"], res["armed_at"])
    med, p99 = res["notch_err_hz"]
    r.expect("notch error median 0.233 Hz (+-0.001)", abs(med - 0.233) <= 0.001, med)
    r.expect("notch error p99 6.835 Hz (+-0.01)", abs(p99 - 6.835) <= 0.01, p99)
    achieved = [seg[3][i] for seg, i in zip(np.array(res["segments"], dtype=object)[[0, 1, 2, 4]], (0, 1, 2, 0))]
    r.expect("rates as the probe's: roll, pitch, yaw, flip within 0.1 deg/s",
             all(abs(a - b) <= 0.1 for a, b in zip(achieved, SPIKE_RATES)), achieved)
    r.data["same_hash_as_spike_scripts_here"] = res["traj_sha256"] == SPIKE_ACRO_HASH


# --------------------------------------------------------------------------------------------
# The gyro at the board's rate, and its exact timing


@check
def board_rate(r: Result, work: Path, opt) -> None:
    """8 kHz: one gyro sample per packet, read at its own tick, never held; the RPM notch above
    the 1 kHz loop's 480 Hz ceiling, tracking the rotor; at 1 kHz the same flight clamps at 480."""
    res, rec, rc, _ = run(board(script="acro"), work, log=Path(opt.out) / "board_rate_sitl.log")
    r.expect("no deadlock, every echo right", not res["deadlock"] and res["bad_echo"] == 0, res["bad_echo"])
    r.expect("no packet error", res["status_or"] & pk.STATUS_ERRORS == 0, hex(res["status_or"]))
    arm = armed_rows(rc)
    r.expect("armed and flew", arm.sum() > BOARD_HZ * 3, int(arm.sum()))
    # Timing: reply k's gyroADC is packet k's sample through the virtual gyro (int16 truncation,
    # GYRO_SCALE counts per deg/s) and the calibrated zero, a constant: exact at lag 0, not at lag 1.
    counts = np.trunc(rc[:, [COL["sent_x"], COL["sent_y"], COL["sent_z"]]] * SITL_GYRO_SCALE * (180.0 / math.pi))
    pred = counts * GYRO_LSB
    got = rc[:, [COL["gyro_x"], COL["gyro_y"], COL["gyro_z"]]]
    rows = np.nonzero(arm)[0]
    res0 = got[rows] - pred[rows]
    res1 = got[rows] - pred[rows - 1]
    off = np.median(res0, axis=0)
    err0 = np.abs(res0 - off).max()
    held = np.mean(np.abs(res1 - off).max(axis=1) > 1e-3)
    r.expect("every armed packet's gyroADC is that packet's sample (lag 0, within 0.001 deg/s)", err0 <= 1e-3, err0)
    # A held sample would show wherever consecutive samples differ, in this many packets:
    r.data["packets_where_a_held_sample_would_show"] = held
    r.expect("and that would show a held sample in > 95 % of packets", held > 0.95, held)
    # The firmware's rate scale against the true rate: sitl.c writes 16.4 counts per deg/s and the
    # virtual gyro reads 16.384 (2000 deg/s full scale), so with the residual above exactly zero the
    # firmware sees every rate 16.4 / 16.384 = 1.000977 times the true one, truncated to whole
    # counts first (a pull towards zero of up to one count, 0.061 deg/s).
    r.data["gyro_scale_firmware_over_true"] = SITL_GYRO_SCALE * GYRO_LSB
    true_deg = np.degrees(rc[rows][:, [COL["sent_x"], COL["sent_y"], COL["sent_z"]]]).ravel()
    small = np.abs(true_deg) < 1.0
    r.data["truncation_bias_deg_s"] = float(np.mean(np.abs((got[rows] - off).ravel()[small]) - np.abs(true_deg[small])))
    rotor_max = float(rec[:, 14:18].max() / (2 * math.pi))
    r.data |= {k: res.get(k) for k in ("notch_err_hz", "rotor_hz_range", "notch_hz_max", "speedup", "wall_s")}
    r.expect("rotors pass 500 Hz (the punch and flip of the acro run)", rotor_max > 500.0, rotor_max)
    r.expect("8 kHz: the notch passes 480 Hz", res["notch_hz_max"] > 500.0, res["notch_hz_max"])
    r.expect("8 kHz: notch error median below 0.5 Hz over 110 Hz to 0.47 of the loop rate",
             res["notch_err_hz"][0] < 0.5, res["notch_err_hz"])
    res1k, _, _, _ = run(dataclasses.replace(board(script="acro"), gyro_rate=1000), work)
    r.data["notch_hz_max_1khz"] = res1k["notch_hz_max"]
    r.expect("1 kHz: the same flight clamps the notch at 480 Hz", res1k["notch_hz_max"] <= 480.0 + 1e-3,
             res1k["notch_hz_max"])


@check
def esc_telemetry(r: Result, work: Path, opt) -> None:
    """eRPM from the ESC model: the notches follow the packet's electrical speeds; an ESC that
    stops answering leaves its last value in the firmware while the others track."""
    window = (6.0 + SHIFT, 6.15 + SHIFT)  # the punch's first 150 ms

    def drop_motor0(step: bp.Step, ctx: bp.Context) -> None:
        if window[0] <= step.t < window[1]:
            step.telemetry_valid = 0b1110

    res, rec, _, _ = run(board(script="punch"), work, hooks=(drop_motor0,))
    rate = BOARD_HZ
    a, b = round(window[0] * rate), round(window[1] * rate)
    rotor = rec[:, 14:18] / (2 * math.pi)
    motor_hz = rec[:, 22:26]
    rise = rotor[b - 1] - rotor[a]
    held = motor_hz[a:b, 0]
    r.data = {"rotor_rise_hz": rise, "motor0_hz_span_in_window": float(np.ptp(held)),
              "motor1_tracking_err_hz": float(abs(motor_hz[b - 1, 1] - rotor[b - 1, 1]))}
    r.expect("the rotors speed up by more than 100 Hz in the window", rise.min() > 100.0, rise)
    r.expect("motor 0, silent: the firmware's frequency moves less than 5 Hz", np.ptp(held) < 5.0, float(np.ptp(held)))
    r.expect("motors 1 to 3, answering: within 10 Hz of the rotor at the window's end",
             np.abs(motor_hz[b - 1, 1:] - rotor[b - 1, 1:]).max() < 10.0,
             np.abs(motor_hz[b - 1, 1:] - rotor[b - 1, 1:]))
    after = round((window[1] + 0.05) * rate)
    r.expect("motor 0 recovers within 50 ms of answering again (within 10 Hz)",
             abs(motor_hz[after, 0] - rotor[after, 0]) < 10.0, float(abs(motor_hz[after, 0] - rotor[after, 0])))


# --------------------------------------------------------------------------------------------
# Signs (C2)


def _rates(res):
    return [seg[3] for seg in res["segments"]]


@check
def signs(r: Result, work: Path, opt) -> None:
    """The probe's C2 sign tests at the board's rate on version 1, with both negative controls."""
    cases = {
        "yaw": board(script="yaw_step"),
        "mirror": board(script="yaw_step", mirrored=True),
        "chop": board(script="chop"),
        "neg_gyro": board(script="yaw_step", yaw_sign=-1.0),
        "neg_spin": board(script="yaw_step", spin_mismatch=True),
    }
    out = {}
    for name, f in cases.items():
        res, _, _, _ = run(f, work)
        out[name] = {"rates": _rates(res), "pairs": res["hover_u_cw_ccw"], "max_rate_deg": res["max_rate_deg"],
                     "final_z": res["final_pos"][2]}
    r.data = out
    for name in ("yaw", "mirror"):
        wz = out[name]["rates"][0][2]
        cw, ccw = out[name]["pairs"]
        r.expect(f"{name}: +200 deg/s yaw step achieved within 2 deg/s", abs(wz - 200.0) <= 2.0, wz)
        r.expect(f"{name}: rotor pairs equal in hover (within 0.001)", abs(cw - ccw) <= 1e-3, (cw, ccw))
    r.expect("chop: body rates below 1 deg/s", max(abs(x) for x in out["chop"]["rates"][0]) < 1.0, out["chop"]["rates"])
    for name in ("neg_gyro", "neg_spin"):
        cw, ccw = out[name]["pairs"]
        r.expect(f"{name}: diverges (pairs apart by > 0.3, or yaw rate > 1,000 deg/s)",
                 abs(cw - ccw) > 0.3 or max(out[name]["max_rate_deg"]) > 1000.0, (cw, ccw, out[name]["max_rate_deg"]))


def _wrap(deg):
    return (np.asarray(deg) + 180.0) % 360.0 - 180.0


@check
def angle_horizon(r: Result, work: Path, opt) -> None:
    """Angle mode: tilt commands of +-15 deg in roll and pitch are flown with their signs and
    sizes. Horizon mode: a brief +-5 deg deflection tilts the quad with the stick's sign, and with
    the stick centred the self-levelling halves the tilt within 0.3 s. In both, the firmware's
    attitude estimate follows
    the plant's; with the accelerometer not negated (a negative control) angle mode does not hold
    the commanded tilt."""
    out = {}
    cmd = [(0, 1.0), (0, -1.0), (1, 1.0), (1, -1.0)]
    for mode in ("angle", "horizon"):
        f = board(script=mode)
        res, rec, rc, _ = run(f, work)
        tilts = res["segments"]
        out[mode] = {"tilts": tilts, "disarmed_at": res["disarmed_at"], "final_z": res["final_pos"][2]}
        euler = np.degrees(np.array([euler_flu(q) for q in rec[:, 3:7]]))
        segs = segments(SCRIPTS[mode], f.shift)
        for i, (axis, sign) in enumerate(cmd):
            name = f"{mode}: {'roll' if axis == 0 else 'pitch'} {'+' if sign > 0 else '-'}"
            if mode == "angle":
                got = tilts[i][3][axis]
                r.expect(f"{name}15 deg flown with its sign, within 3 deg",
                         np.sign(got) == sign and abs(got - 15.0 * sign) <= 3.0, got)
                continue
            got = tilts[2 * i][3][axis]
            r.expect(f"{name}5 deg: tilts with the stick's sign", np.sign(got) == sign, got)
            k0 = round(segs[2 * i + 1][0] * BOARD_HZ)
            k1 = round(segs[2 * i + 1][1] * BOARD_HZ) - 1
            a0, a1 = euler[k0, axis], euler[k1, axis]
            r.expect(f"{name}5 deg: stick centred, self-levelling brings the tilt back by more than half in 0.3 s",
                     np.sign(a0) == sign and abs(a1) < 0.5 * abs(a0), (a0, a1))
        arm = armed_rows(rc)
        est = rc[arm][:, [COL["att_roll"], COL["att_pitch"]]]
        err = np.abs(_wrap(est - euler[arm][:, :2])).max(axis=0)
        out[mode]["estimate_max_err_deg"] = err
        r.expect(f"{mode}: the firmware's roll and pitch estimate within 3 deg of the plant's, armed",
                 err.max() <= 3.0, err)
        r.expect(f"{mode}: stays up", res["final_pos"][2] > 0.5 and res["disarmed_at"] is None, res["final_pos"][2])
    neg, _, _, _ = run(board(script="angle", acc_sign=-1.0), work)
    got = _rates(neg)[0][0] if neg.get("segments") else None
    out["neg_acc"] = {"tilts": _rates(neg), "final_z": neg.get("final_pos", [0, 0, 0])[2]}
    r.expect("negative control (acc not negated): roll +15 deg not held within 3 deg",
             got is None or abs(got - 15.0) > 3.0, got)
    r.data = out


@check
def attitude(r: Result, work: Path, opt) -> None:
    """The firmware's attitude estimate on the cradle (disarmed, 4 s) at fixed attitudes: roll
    (right wing down) and pitch (nose down) read back with C2's FLU signs; yaw is relative to the
    boot heading (no magnetometer fusion in this configuration)."""
    cases = {"level": (0, 0, 0), "roll+20": (20, 0, 0), "roll-20": (-20, 0, 0), "pitch+15": (0, 15, 0),
             "pitch-15": (0, -15, 0), "r20p15y30": (20, 15, 30)}
    out = {}
    for name, (roll, pitch, yaw) in cases.items():
        q = qmul(qaxis(2, math.radians(yaw)), qmul(qaxis(1, math.radians(pitch)), qaxis(0, math.radians(roll))))
        f = board(script="hover", hold=True, arm=False, quat0=tuple(q), t_end=4.0)
        res, rec, rc, _ = run(f, work)
        est = rc[-1, [COL["att_roll"], COL["att_pitch"], COL["att_yaw"]]]
        phys = np.degrees(euler_flu(rec[-1, 3:7]))
        out[name] = {"plant": phys, "firmware": est}
        r.expect(f"{name}: roll and pitch within 0.5 deg", np.abs(est[:2] - phys[:2]).max() <= 0.5, (est, phys))
    r.data = out


# --------------------------------------------------------------------------------------------
# Packet sequence integrity


@check
def sequence(r: Result, work: Path, opt) -> None:
    """A clean version 1 run has no packet error and every echo right; a gap, a repeat, an
    off-tick time and a datagram that is no state packet each set their own latched bit."""
    base = board(script="hover", hold=True, arm=False, t_end=0.5, record=False)
    res, _, rc, _ = run(base, work)
    r.expect("clean: every reply echoes its packet", not res["deadlock"] and res["bad_echo"] == 0, res["bad_echo"])
    r.expect("clean: no error bit, no bad packet", res["status_or"] & pk.STATUS_ERRORS == 0 and res["packet_errors"] == 0,
             (hex(res["status_or"]), res["packet_errors"]))
    seqs = rc[:, COL["seq"]].astype(np.int64)
    r.expect("clean: seq echoes 0, 1, 2, ... and t_ns its tick", np.array_equal(seqs, np.arange(len(seqs)))
             and all(int(t) == pk.tick_ns(int(k), BOARD_HZ) for k, t in zip(seqs, rc[:, COL["t_ns"]])), len(seqs))
    at = 1000

    def gap(step, ctx):
        if step.k >= at:
            step.seq += 1
            step.t_ns = pk.tick_ns(step.seq, BOARD_HZ)

    def repeat(step, ctx):
        if step.k == at:
            step.seq -= 1
            step.t_ns = pk.tick_ns(step.seq, BOARD_HZ)

    def off_tick(step, ctx):
        if step.k == at:
            step.t_ns += 1

    def junk(step, ctx):
        if step.k == at:
            packet = pk.pack_v1(step.seq, step.t_ns, (0.0,) * 18, magic=0xDEADBEEF)
            step.datagrams = [packet, None]  # the junk first, then the step's own packet

    faults = {"gap": (gap, pk.STATUS_SEQUENCE_ERROR), "repeat": (repeat, pk.STATUS_SEQUENCE_ERROR),
              "off_tick": (off_tick, pk.STATUS_TIME_ERROR), "junk": (junk, pk.STATUS_VERSION_ERROR)}
    for name, (hook, bit) in faults.items():
        res, _, rc, _ = run(base, work, hooks=(hook,))
        status = rc[:, COL["status"]].astype(np.int64)
        errors = status & pk.STATUS_ERRORS
        before, after = errors[:at], errors[at:]
        r.data[name] = {"status_or": hex(res["status_or"]), "packet_errors": res["packet_errors"]}
        r.expect(f"{name}: no deadlock", not res["deadlock"] and res["steps"] == len(rc), res["steps"])
        r.expect(f"{name}: clean before the fault, its bit ({bit:#x}) alone from the fault on, latched",
                 not before.any() and (after == bit).all(), (int(before.max()), sorted({int(x) for x in after})))




# --------------------------------------------------------------------------------------------
# The battery and status extension


@check
def extension(r: Result, work: Path, opt) -> None:
    """Pack voltage and current in: a step reaches the firmware's battery state within 1 %, and
    MSP reports what the reply carries; arming, angle mode and failsafe come back as MSP has them."""
    t_step, t_lost = 5.0, 9.0
    v0, a0, v1, a1 = 16.0, 5.0, 14.8, 20.0
    queries = {4.5: "before", 7.5: "after", 11.5: "failsafe"}
    msp_log: dict = {}

    def battery_and_rc(step: bp.Step, ctx: bp.Context) -> None:
        step.battery = (v0, a0) if step.t < t_step else (v1, a1)
        step.rc_lost = step.t >= t_lost
        if step.k == 0:
            ctx.data["msp"] = msp.Msp(ctx.msp_port)
        m = ctx.data["msp"]
        for tq, name in queries.items():
            if abs(step.t - tq) < 0.5 / BOARD_HZ:
                for cmd in (msp.MSP_BOXIDS, msp.MSP_STATUS, msp.MSP_ANALOG, msp.MSP_BATTERY_STATE, msp.MSP_ATTITUDE):
                    m.send(cmd)
                msp_log[name] = {"sent_k": step.k}
                time.sleep(0.05)  # the TCP thread delivers the request before virtual time moves on
        for name, entry in msp_log.items():
            if "got" not in entry:
                m.poll()
                if all(c in m.replies for c in (msp.MSP_STATUS, msp.MSP_ANALOG, msp.MSP_BATTERY_STATE, msp.MSP_BOXIDS)):
                    entry["got"] = {c: m.replies.pop(c) for c in list(m.replies)}
                    entry["got_k"] = step.k

    # Arm at 3.5 s, after the pack is detected (Betaflight detects it only disarmed, once its
    # filtered voltage is stable), fly angle mode, step the pack at 5 s, lose the link at 9 s.
    f = dataclasses.replace(board(script="hover", t_end=12.5, shift=0.0), set_lines=("set ibata_scale = 100",))
    f = dataclasses.replace(f, script="angle")
    res, rec, rc, ctx = run(f, work, hooks=(battery_and_rc,), log=Path(opt.out) / "extension_sitl.log")
    ctx.data["msp"].close()
    k_step = round(t_step * BOARD_HZ)
    latest_v = rc[:, COL["batt_latest_cv"]] / 100.0
    latest_a = rc[:, COL["amp_latest_ca"]] / 100.0
    cells = rc[:, COL["cells"]]
    first_v = int(np.argmax(np.abs(latest_v[k_step:] - v1) <= 0.01 * v1))
    first_a = int(np.argmax(np.abs(latest_a[k_step:] - a1) <= 0.01 * a1))
    r.data = {"latest_before": (latest_v[k_step - 1], latest_a[k_step - 1]),
              "latest_after": (latest_v[k_step + 800], latest_a[k_step + 800]),
              "packets_to_voltage": first_v, "packets_to_current": first_a,
              "cells": int(cells[k_step - 1]), "armed_at": res["armed_at"], "disarmed_at": res["disarmed_at"]}
    r.expect("before: voltage and current within 1 % of 16.0 V and 5.0 A",
             abs(latest_v[k_step - 1] - v0) <= 0.01 * v0 and abs(latest_a[k_step - 1] - a0) <= 0.01 * a0,
             (latest_v[k_step - 1], latest_a[k_step - 1]))
    r.expect("the pack detected as 4 cells", cells[k_step - 1] == 4, int(cells[k_step - 1]))
    r.expect("after: within 1 % of 14.8 V and 20.0 A by the battery tasks' next run (20 ms, 160 packets)",
             first_v <= 160 and first_a <= 160, (first_v, first_a))
    r.data["msp"] = {}
    for name, entry in msp_log.items():
        got = entry.get("got")
        if not r.expect(f"MSP answered ({name})", got is not None, entry.get("got_k")):
            continue
        status = msp.parse_status(got[msp.MSP_STATUS])
        analog = msp.parse_analog(got[msp.MSP_ANALOG])
        bstate = msp.parse_battery_state(got[msp.MSP_BATTERY_STATE])
        ids = got[msp.MSP_BOXIDS]
        window = rc[entry["sent_k"] : entry["got_k"] + 1]
        volts = set(window[:, COL["batt_cv"]].astype(int))
        amps = set(window[:, COL["amp_ca"]].astype(int))
        modes = set(window[:, COL["modes"]].astype(int))
        arming = set(window[:, COL["arming"]].astype(int))
        armed = {bool(int(s) & pk.STATUS_ARMED) for s in window[:, COL["status"]]}
        r.data["msp"][name] = {"analog": analog, "battery_state": bstate, "status": status,
                               "reply_volts": sorted(volts), "reply_amps": sorted(amps)}
        r.expect(f"{name}: MSP voltage equals the reply's (0.01 V)", analog["voltage_cv"] in volts
                 and bstate["voltage_cv"] in volts, (analog["voltage_cv"], sorted(volts)))
        r.expect(f"{name}: MSP current equals the reply's (0.01 A)", analog["amperage_ca"] in amps, (analog["amperage_ca"], sorted(amps)))
        r.expect(f"{name}: MSP arming-disable flags equal the reply's", status["arming_disable_flags"] in arming,
                 (status["arming_disable_flags"], sorted(arming)))
        for box, bit in ((msp.BOX_ANGLE, pk.ANGLE_MODE), (msp.BOX_FAILSAFE, pk.FAILSAFE_MODE)):
            mine = {bool(m & bit) for m in modes}
            theirs = msp.box_active(ids, status["box_flags"], box)
            r.expect(f"{name}: MSP box {box} equals the reply's mode bit {bit:#x}", theirs in mine, (theirs, sorted(mine)))
        r.expect(f"{name}: MSP ARM box equals the reply's armed bit",
                 msp.box_active(ids, status["box_flags"], msp.BOX_ARM) in armed, sorted(armed))
    fs = rc[:, COL["failsafe"]]
    k_lost = round(t_lost * BOARD_HZ)
    r.expect("the link lost: the firmware enters failsafe (phase leaves IDLE) and disarms",
             fs[k_lost:].max() > 0 and res["disarmed_at"] is not None and res["disarmed_at"] > t_lost,
             (int(fs[k_lost:].max()), res["disarmed_at"]))
    r.expect("angle mode reported while its switch is on", (rc[round(7 * BOARD_HZ), COL["modes"]].astype(int) & pk.ANGLE_MODE) != 0,
             int(rc[round(7 * BOARD_HZ), COL["modes"]]))


# --------------------------------------------------------------------------------------------
# Ports, boot, determinism


def _udp_bound(port: int) -> bool:
    rows = Path("/proc/net/udp").read_text().splitlines()[1:]
    return any(row.split()[1].endswith(f":{port:04X}") for row in rows)


@check
def ports(r: Result, work: Path, opt) -> None:
    """Two instances in one network namespace (offsets 0 and 100) fly at once, each as it flies
    alone; a third on a taken offset refuses to start."""
    f = bp.Flight(packet="v1", gyro_rate=1000, shift=SHIFT, dshot_detect_ms=0, script="acro", t_end=6.0)
    solo, _, _, _ = run(f, work)
    results = {}

    def fly(offset):
        results[offset] = run(dataclasses.replace(f, port_offset=offset), Path(tempfile.mkdtemp(dir=work)))[0]

    threads = [threading.Thread(target=fly, args=(o,)) for o in (0, 100)]
    for t in threads:
        t.start()
    t_end = time.monotonic() + 20.0
    while not all(_udp_bound(pk.PORT_STATE + o) for o in (0, 100)) and time.monotonic() < t_end:
        time.sleep(0.01)
    eeprom = bp.provision(f, work)
    d = Path(tempfile.mkdtemp(dir=work))
    (d / "eeprom.bin").write_bytes(eeprom)
    clash = subprocess.run([str(bp.ELF), *f.sitl_args()], cwd=d, capture_output=True, text=True, timeout=20)
    for t in threads:
        t.join()
    r.data = {o: {"traj": res["traj_sha256"], "replies": res["reply_sha256"]} for o, res in results.items()}
    r.data["solo"] = {"traj": solo["traj_sha256"], "replies": solo["reply_sha256"]}
    r.data["clash_exit"] = clash.returncode
    r.data["clash_stderr"] = clash.stderr.strip().splitlines()[-1:] if clash.stderr else []
    for o in (0, 100):
        r.expect(f"offset {o}: the same trajectory and replies as alone", results[o]["traj_sha256"] == solo["traj_sha256"]
                 and results[o]["reply_sha256"] == solo["reply_sha256"], results[o]["traj_sha256"][:12])
    r.expect("a third instance on offset 0 exits with a bind error", clash.returncode != 0
             and "cannot bind" in clash.stderr, clash.returncode)


@check
def boot(r: Result, work: Path, opt) -> None:
    """--dshot-detect-ms 0 clears the boot grace before 1 s; the default keeps it 3 s past motor
    enable, as the stock firmware does."""
    out = {}
    for name, ms in (("cut", 0), ("default", None)):
        f = board(script="hover", hold=True, arm=False, t_end=4.0, dshot_detect_ms=ms, record=False)
        _, _, rc, _ = run(f, work)
        flags = rc[:, COL["arming"]].astype(np.int64)
        clear = np.nonzero((flags & pk.ARMING_DISABLED_BOOT_GRACE_TIME) == 0)[0]
        out[name] = clear[0] / BOARD_HZ if clear.size else None
    r.data = out
    r.expect("cut: boot grace cleared before 1.0 s", out["cut"] is not None and out["cut"] < 1.0, out["cut"])
    r.expect("default: not before 3.0 s", out["default"] is None or out["default"] >= 3.0, out["default"])


@check
def determinism(r: Result, work: Path, opt) -> None:
    """Repeated identical-seed runs at the board's rate give one trajectory and bit-identical replies."""
    f = board(script="acro")
    eeprom = bp.provision(f, work)
    trajs, replies, speed = set(), set(), []
    for _ in range(opt.runs):
        res, _, _, _ = bp.fly(f, eeprom, work)
        trajs.add(res["traj_sha256"])
        replies.add(res["reply_sha256"])
        speed.append(res["speedup"])
        r.expect("run complete, no packet error", not res["deadlock"] and res["status_or"] & pk.STATUS_ERRORS == 0,
                 res["steps"])
    r.data = {"runs": opt.runs, "trajectories": len(trajs), "reply_streams": len(replies),
              "speedup_mean_min_max": [float(np.mean(speed)), min(speed), max(speed)]}
    r.expect(f"{opt.runs} runs: one trajectory", len(trajs) == 1, len(trajs))
    r.expect(f"{opt.runs} runs: one reply stream, bit for bit", len(replies) == 1, len(replies))


BRIDGE_CONFIG = """set pwr_on_arm_grace = 0
set small_angle = 180
set acc_calibration = 0,0,0,1
set runaway_takeoff_prevention = OFF
set motor_pwm_protocol = DSHOT600
set dshot_bidir = ON
set motor_poles = 14
set battery_meter = ADC
set current_meter = ADC
aux 0 0 0 1700 2100 0 0
aux 1 1 1 1700 2100 0 0
"""
"""The bridge's base configuration (plugins/core_autopilot/betaflight/backend.py BASE_CONFIG), the
parts this check needs: arming on AUX1, angle mode on AUX2, the battery meters on the ADC."""


def _bridge_link(work: Path, eeprom: bytes):
    d = Path(tempfile.mkdtemp(dir=work, prefix="bridge_"))
    (d / "eeprom.bin").write_bytes(eeprom)
    path = d / "bf.sock"
    proc = subprocess.Popen([str(bp.ELF), "--lockstep", "--lockstep-passes", "16", "--lockstep-socket", str(path)],
                            cwd=d, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    t_end = time.monotonic() + 20.0
    while True:
        s = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        try:
            s.connect(str(path))
            break
        except (FileNotFoundError, ConnectionRefusedError):
            s.close()
            if time.monotonic() > t_end or proc.poll() is not None:
                proc.kill()
                raise RuntimeError(f"no lockstep socket (exit {proc.poll()})") from None
            time.sleep(0.01)
    s.settimeout(5.0)
    return proc, s


def _bridge_state(k: int, q_c2, volts: float, amps: float, msp_cmd: int = 0, legacy: bool = False) -> bytes:
    """The bridge's packet k (1 kHz) at rest in C2 attitude q_c2 (FLU to ENU): gyro (wx, -wy, wz),
    accelerometer -(specific force), AUX1 armed from 3.5 s, AUX2 angle mode."""
    w, x, y, z = q_c2
    r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                  [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    f = r.T @ np.array([0.0, 0.0, pk.GRAVITY])
    t = k / 1000.0
    rc = [1500, 1500, 1000, 1500, 2000 if t >= 3.5 else 1000, 2000] + [1000] * 10
    data = pk.LS_STATE.pack(t, 0.0, 0.0, 0.0, *(-f), w, x, y, z, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 101325.0,
                            0.0, 0.0, 0.0, 0.0, *rc, pk.FLAG_RC_FRESH, 0)
    if legacy:
        return data
    flags = pk.MBXT_BATTERY | pk.MBXT_C2_ATTITUDE | (pk.MBXT_MSP if msp_cmd else 0)
    return data + pk.MBXT_STATE.pack(b"MBXT", 1, pk.MBXT_STATE.size, k, flags, volts, amps, msp_cmd, 0, b"")


@check
def bridge_form(r: Result, work: Path, opt) -> None:
    """The bridge's form (MBXT over --lockstep-socket), as Machina's merged Betaflight bridge sends
    it: every reply the legacy reply and an MBXT block, the time and seq echoed; a pack step read in
    the packet that carries it (battery state and MSP); at rest from boot in C2's attitude rolled
    20 deg (as the bridge's pre-roll rests), the estimate reads +20 deg;
    a legacy packet answered by the legacy reply; a closed socket ends the run (0), a packet of
    another size is refused (2)."""
    eeprom = _provision_text(BRIDGE_CONFIG, work)
    roll = (math.cos(math.radians(10.0)), math.sin(math.radians(10.0)), 0.0, 0.0)  # +20 deg about x (FLU)
    proc, s = _bridge_link(work, eeprom)
    bad_echo, sizes, armed_at, step_reply, msp_reply, att = 0, set(), None, None, None, None
    try:
        for k in range(5000):
            v, a = (14.8, 20.0) if k >= 4000 else (16.0, 5.0)
            s.send(_bridge_state(k, roll, v, a, msp_cmd=130 if k == 4000 else 0))
            data = s.recv(4096)
            sizes.add(len(data))
            rep = pk.LS_REPLY.unpack_from(data)
            ext = pk.MBXT_REPLY.unpack_from(data, pk.LS_REPLY.size)
            bad_echo += rep[0] != k / 1000.0 or ext[0] != b"MBXT" or ext[3] != k
            if armed_at is None and ext[4] & 1:
                armed_at = k / 1000.0
            if k == 4000:
                step_reply = {"vbat_cV": ext[10], "amperage_cA": ext[12]}
                cells, _, _, _, amps, _, volts = struct.unpack_from("<BHBHhBH", ext[44][: ext[42]])
                msp_reply = {"result": ext[41], "cells": cells, "volts": volts / 100.0, "amps": amps / 100.0}
            if k == 4999:
                att = [x / 10.0 for x in ext[19:22]]
        s.send(_bridge_state(5000, roll, 14.8, 20.0, legacy=True))
        legacy_size = len(s.recv(4096))
    finally:
        s.close()
    closed_exit = proc.wait(10)
    proc2, s2 = _bridge_link(work, eeprom)
    try:
        s2.send(b"\0" * 100)
        refused_exit = proc2.wait(10)
    finally:
        s2.close()
        if proc2.poll() is None:
            proc2.kill()
    r.data = {"reply_sizes": sorted(sizes), "armed_at": armed_at, "step_reply": step_reply, "msp": msp_reply,
              "attitude_deg": att, "legacy_reply_size": legacy_size, "closed_exit": closed_exit,
              "refused_exit": refused_exit}
    r.expect("every reply 88 + 284 bytes, MBXT, time and seq echoed", sizes == {372} and bad_echo == 0, bad_echo)
    r.expect("armed after AUX1 (3.5 s)", armed_at is not None and 3.5 <= armed_at < 5.0, armed_at)
    r.expect("the pack step in the packet that carries it: 14.80 V, 20.00 A",
             step_reply == {"vbat_cV": 1480, "amperage_cA": 2000}, step_reply)
    r.expect("MSP_BATTERY_STATE in that packet: 4 cells, 14.8 V and 20.0 A within 1 %",
             msp_reply is not None and msp_reply["result"] == 1 and msp_reply["cells"] == 4
             and abs(msp_reply["volts"] - 14.8) <= 0.148 and abs(msp_reply["amps"] - 20.0) <= 0.2, msp_reply)
    r.expect("C2 roll +20 deg, at rest from boot, reads +20 deg (within 1 deg), pitch 0", att is not None and abs(att[0] - 20.0) <= 1.0
             and abs(att[1]) <= 1.0, att)
    r.expect("a legacy packet is answered by the 88-byte legacy reply", legacy_size == 88, legacy_size)
    r.expect("a closed socket ends the run with status 0", closed_exit == 0, closed_exit)
    r.expect("a packet of another size is refused with status 2", refused_exit == 2, refused_exit)


def _provision_text(cli: str, work: Path) -> bytes:
    d = Path(tempfile.mkdtemp(dir=work, prefix="prov_"))
    (d / "cfg.txt").write_text(cli)
    out = subprocess.run([str(bp.ELF), "--config", "cfg.txt"], cwd=d, capture_output=True, text=True, timeout=60)
    bad = [ln for ln in out.stdout.splitlines() if "ERROR" in ln or "Invalid" in ln]
    if bad or not (d / "eeprom.bin").exists():
        raise RuntimeError(f"provisioning failed: {bad or out.stdout[-500:]}")
    return (d / "eeprom.bin").read_bytes()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("names", nargs="*", help=f"checks to run (default all): {', '.join(CHECKS)}")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--runs", type=int, default=10, help="determinism: identical-seed runs")
    opt = ap.parse_args()
    names = opt.names or list(CHECKS)
    out = opt.out / "checks"
    out.mkdir(parents=True, exist_ok=True)
    failed = []
    for name in names:
        r = Result(name)
        work = Path(tempfile.mkdtemp(prefix=f"chk_{name}_"))
        t0 = time.perf_counter()
        try:
            CHECKS[name](r, work, opt)
        except Exception as exc:  # a check that raises fails, with its reason
            r.expect(f"ran without error: {type(exc).__name__}: {exc}", False)
        r.data["wall_s"] = time.perf_counter() - t0
        (out / f"{name}.json").write_text(json.dumps(r.dump(), indent=1))
        print(f"{'PASS' if r.passed else 'FAIL'} {name} ({r.data['wall_s']:.0f} s)", flush=True)
        for c in r.criteria:
            if not c["passed"]:
                print(f"    failed: {c['criterion']}: {c['value']}", flush=True)
        if not r.passed:
            failed.append(name)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
