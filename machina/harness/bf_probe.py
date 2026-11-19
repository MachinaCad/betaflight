"""The fork's harness: provision the SITL, fly it in lockstep or paced, return one record per run.

Ported from Machina's probe P1c (spikes/cl_p01c_betaflight/bf_probe.py). With ``packet='v0'``
and the probe's settings it is the probe, step for step, and reproduces its trajectories bit for
bit. With ``packet='v1'`` it speaks the fork's version 1 packets: sequence numbers and integer-ns
ticks at the gyro's rate (the plant steps at the gyro's period, so every sample is the plant's
state at its own tick), the ESC model's electrical speeds, the pack's voltage and current, and the
reply's status. Runs inside the container (``run.sh``); each SITL needs its own ports, so
parallel runs use parallel containers or ``port_offset``.
"""

from __future__ import annotations

import argparse
import contextlib
import dataclasses
import hashlib
import json
import math
import os
import shutil
import socket
import struct
import subprocess
import tempfile
import time
from collections.abc import Callable
from pathlib import Path

import bf_packets as pk
import numpy as np
from bf_pilot import MODE_OF_SCRIPT, SCRIPTS, T_END, T_RELEASE, Pilot, euler_flu, segments, yaw_of
from bf_quad import DT, POLE_PAIRS, SPIN_PROPS_IN, SPIN_PROPS_OUT, Quad, pack_current

ELF = Path(os.environ.get("BF_ELF", "/cache/bin/betaflight_SITL.elf"))
CONFIG = """set pwr_on_arm_grace = 0
set small_angle = 180
set acc_calibration = 0,0,0,1
set runaway_takeoff_prevention = OFF
aux 0 0 0 1700 2100 0 0
set rates_type = ACTUAL
"""
CONFIG += "".join(
    f"set {axis}_{name} = {value}\n"
    for axis in ("roll", "pitch", "yaw")
    for name, value in (("rc_rate", 100), ("srate", 100), ("expo", 0))
)
LOCKSTEP_CONFIG = "set motor_pwm_protocol = DSHOT600\nset dshot_bidir = ON\nset motor_poles = 14\n"
# Version 1 runs add angle (AUX2) and horizon (AUX3) and the ADC battery meters.
V1_CONFIG = (
    "aux 1 1 1 1700 2100 0 0\naux 2 2 2 1700 2100 0 0\n"
    "set battery_meter = ADC\nset current_meter = ADC\n"
)
GYRO_NOISE = 0.002  # rad/s, one sigma
ACC_NOISE = 0.02  # m/s^2, one sigma
LON_LAT = (8.54, 47.37)
PACK_OCV = 16.0  # V, the stand-in pack's open-circuit voltage
PACK_R = 0.015  # ohm, its internal resistance
RC_PERIOD_NS = 4_000_000  # RC frames at 250 Hz
REPLY_TIMEOUT_S = 2.0
# Columns of a run's record: pos 0:3, quat 3:7, omega 7:10, u 10:14, rotor rad/s 14:18,
# notch centre 18:22 and the motor Hz 22:26 the RPM filter used.
REC = 26
# Version 1 columns kept per step: the reply's, then the gyro sample sent (rad/s, Betaflight's
# roll, pitch and yaw axes after sitl.c's mapping) and the pack's voltage and current sent.
RCOLS = (
    "gyro_x gyro_y gyro_z att_roll att_pitch att_yaw status modes failsafe arming "
    "batt_cv batt_latest_cv amp_ca amp_latest_ca cells seq t_ns packet_errors "
    "sent_x sent_y sent_z sent_v sent_a"
).split()


@dataclasses.dataclass
class Flight:
    """One run's settings. ``packet`` 'v0' is the probe's packet, 'v1' the fork's."""

    packet: str = "v1"
    gyro_rate: int = 1000
    script: str = "acro"
    shift: float = 0.0
    t_end: float | None = None
    seed: int = 1
    mirrored: bool = False
    spin_mismatch: bool = False
    yaw_sign: float = 1.0
    acc_sign: float = 1.0
    passes: int | None = None
    dshot_detect_ms: int | None = None
    port_offset: int = 0
    quat0: tuple[float, float, float, float] | None = None
    hold: bool = False
    arm: bool = True
    battery: bool = True
    esc_latency_steps: int = 0
    extra_cli: tuple[str, ...] = ()
    set_lines: tuple[str, ...] = ()
    record: bool = True

    @property
    def dt(self) -> float:
        return DT if self.gyro_rate == 1000 else 1.0 / self.gyro_rate

    @property
    def end(self) -> float:
        return T_END + self.shift if self.t_end is None else self.t_end

    @property
    def scheduler_passes(self) -> int:
        """Scheduler passes per packet: 16 at 1 kHz (the probe's), the same per ms at higher rates."""
        if self.passes is not None:
            return self.passes
        return 16 if self.gyro_rate == 1000 else max(2, math.ceil(16000 / self.gyro_rate))

    @property
    def mode(self) -> str:
        return MODE_OF_SCRIPT.get(self.script, "acro")

    def sitl_args(self) -> list[str]:
        args = ["--lockstep", "--lockstep-passes", str(self.scheduler_passes)]
        if self.gyro_rate != 1000:
            args += ["--gyro-rate", str(self.gyro_rate)]
        if self.dshot_detect_ms is not None:
            args += ["--dshot-detect-ms", str(self.dshot_detect_ms)]
        if self.port_offset:
            args += ["--port-offset", str(self.port_offset)]
        return args + list(self.extra_cli)

    def config(self) -> str:
        cfg = CONFIG + LOCKSTEP_CONFIG + (V1_CONFIG if self.packet == "v1" else "")
        cfg += "set yaw_motors_reversed = ON\n" if self.mirrored else ""
        return cfg + "".join(f"{line}\n" for line in self.set_lines)


@dataclasses.dataclass
class Step:
    """What a hook sees and may change before a version 1 packet goes out."""

    k: int
    t: float
    seq: int
    t_ns: int
    rc_lost: bool = False
    battery: tuple[float, float] | None = None
    telemetry_valid: int = 0xF
    datagrams: list[bytes | None] | None = None  # send these instead (faults); None: the packet


Hook = Callable[[Step, "Context"], None]


@dataclasses.dataclass
class Context:
    flight: Flight
    quad: Quad
    work: Path
    msp_port: int
    replies: list[pk.ReplyV1] = dataclasses.field(default_factory=list)
    last: pk.ReplyV1 | None = None
    data: dict = dataclasses.field(default_factory=dict)


def spin(f: Flight) -> tuple[float, ...]:
    """Physics rotor spin signs; ``spin_mismatch`` mirrors them but not the configuration."""
    return SPIN_PROPS_OUT if f.mirrored != f.spin_mismatch else SPIN_PROPS_IN


def provision(f: Flight, work: Path, elf: Path = ELF) -> bytes:
    """eeprom.bin written by ``--config``; the CLI saves and exits."""
    d = Path(tempfile.mkdtemp(dir=work, prefix="prov_"))
    (d / "cfg.txt").write_text(f.config())
    out = subprocess.run(
        [str(elf), "--config", "cfg.txt"], cwd=d, capture_output=True, text=True, timeout=60
    )
    bad = [ln for ln in out.stdout.splitlines() if "ERROR" in ln or "Invalid" in ln]
    if bad or not (d / "eeprom.bin").exists():
        raise RuntimeError(f"provisioning failed: {bad or out.stdout[-500:]}")
    return (d / "eeprom.bin").read_bytes()


def wait_bound(port: int, proc: subprocess.Popen, timeout: float = 10.0) -> None:
    suffix = f":{port:04X}"
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        if proc.poll() is not None:
            raise RuntimeError(f"SITL exited ({proc.returncode}) before binding its state port")
        rows = Path("/proc/net/udp").read_text().splitlines()[1:]
        if any(row.split()[1].endswith(suffix) for row in rows):
            return
        time.sleep(0.002)
    raise TimeoutError("SITL did not bind its state port")


@contextlib.contextmanager
def sitl(eeprom: bytes, args: list[str], work: Path, offset: int = 0, elf: Path = ELF, log_copy=None):
    d = Path(tempfile.mkdtemp(dir=work, prefix="run_"))
    (d / "eeprom.bin").write_bytes(eeprom)
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(pk.addr(pk.PORT_PWM, offset))
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    with open(d / "sitl.log", "w") as log:
        proc = subprocess.Popen([str(elf), *args], cwd=d, stdout=log, stderr=log)
        try:
            wait_bound(pk.PORT_STATE + offset, proc)
            yield rx, tx, d
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            if log_copy:
                shutil.copy(d / "sitl.log", log_copy)
            rx.close()
            tx.close()
            shutil.rmtree(d, ignore_errors=True)


def sense(quad: Quad, t: float, rng, f: Flight) -> tuple[float, ...]:
    omega = quad.omega + rng.normal(0.0, GYRO_NOISE, 3)
    force = quad.f_body + rng.normal(0.0, ACC_NOISE, 3)
    pos = (*LON_LAT, float(quad.pos[2]))
    return pk.fdm_fields(t, omega, force, quad.quat, quad.vel, pos, f.yaw_sign, f.acc_sign)


def record(rec, k: int, quad: Quad, u) -> None:
    rec[k, 0:3] = quad.pos
    rec[k, 3:7] = quad.quat
    rec[k, 7:10] = quad.omega
    rec[k, 10:14] = u
    rec[k, 14:18] = quad.w


def fly(
    f: Flight,
    eeprom: bytes,
    work: Path,
    hooks: tuple[Hook, ...] = (),
    log_copy=None,
    elf: Path = ELF,
) -> tuple[dict, np.ndarray, np.ndarray, Context]:
    """Fly one run. Returns its summary, its record (REC columns), the version 1 reply columns
    (RCOLS; empty for v0) and the context the hooks saw."""
    if f.packet == "v0":
        return _fly_v0(f, eeprom, work, log_copy, elf)
    return _fly_v1(f, eeprom, work, hooks, log_copy, elf)


def _fly_v0(f: Flight, eeprom: bytes, work: Path, log_copy, elf: Path):
    """The probe's lockstep loop, unchanged: 1 kHz, version 0 packets."""
    quad = Quad(spin(f))
    pilot = Pilot(SCRIPTS[f.script])
    rng = np.random.default_rng(f.seed)
    n = round(f.end / DT)
    rec = np.zeros((n, REC))
    u = np.zeros(4)
    ch = pk.channels(1500, 1500, 1000, 1500, 1000)
    res = {"deadlock": False, "steps": 0, "bad_echo": 0, "armed_at": None}
    reply_hash = hashlib.sha256()
    off = f.port_offset
    with sitl(eeprom, f.sitl_args(), work, off, elf, log_copy) as (rx, tx, _):
        rx.settimeout(REPLY_TIMEOUT_S)
        t0 = time.perf_counter()
        for k in range(n):
            t = k * DT
            quad.held = t < T_RELEASE
            rc_fresh = k % 4 == 0
            if rc_fresh:
                ch = pk.channels(*pilot.sticks(t, quad)[:5])
            fdm = sense(quad, t, rng, f)
            erpm = [pk.erpm_from_omega(w) for w in quad.w]
            tx.sendto(pk.LS_STATE.pack(*fdm, *erpm, *ch, int(rc_fresh), 0), pk.addr(pk.PORT_STATE, off))
            try:
                data = rx.recv(256)
                reply = pk.LS_REPLY.unpack(data)
            except (TimeoutError, struct.error):
                res["deadlock"] = True
                break
            reply_hash.update(data)
            res["bad_echo"] += int(reply[0] != t)
            u = np.array(reply[1:5])
            rec[k, 18:22] = reply[9:13]
            rec[k, 22:26] = reply[5:9]
            if reply[-1] and res["armed_at"] is None:
                res["armed_at"] = t
            elif not reply[-1] and res["armed_at"] is not None:
                res.setdefault("disarmed_at", t)
            record(rec, k, quad, u)
            quad.step(u)
            res["steps"] = k + 1
        res["wall_s"] = time.perf_counter() - t0
    res["reply_sha256"] = reply_hash.hexdigest()
    return summarise(f, res, rec), rec, np.zeros((0, len(RCOLS))), None


def _fly_v1(f: Flight, eeprom: bytes, work: Path, hooks, log_copy, elf: Path):
    rate = f.gyro_rate
    quad = Quad(spin(f), dt=f.dt, quat0=f.quat0)
    pilot = Pilot(SCRIPTS[f.script], shift=f.shift, mode=f.mode, arm=f.arm)
    t_release = T_RELEASE + f.shift
    rng = np.random.default_rng(f.seed)
    n = round(f.end * rate)
    rec = np.zeros((n, REC)) if f.record else np.zeros((0, REC))
    rcols = np.zeros((n, len(RCOLS)))
    u = np.zeros(4)
    ch = pk.channels(1500, 1500, 1000, 1500, 1000)
    lag = [np.zeros(4)] * (f.esc_latency_steps + 1)
    res = {"deadlock": False, "steps": 0, "bad_echo": 0, "armed_at": None, "status_or": 0}
    reply_hash = hashlib.sha256()
    off = f.port_offset
    next_rc = 0
    with sitl(eeprom, f.sitl_args(), work, off, elf, log_copy) as (rx, tx, d):
        ctx = Context(f, quad, d, pk.TCP_UART1 + off)
        rx.settimeout(REPLY_TIMEOUT_S)
        t0 = time.perf_counter()
        for k in range(n):
            t_ns = pk.tick_ns(k, rate)
            t = t_ns * 1e-9
            quad.held = f.hold or t < t_release
            rc_fresh = t_ns >= next_rc
            if rc_fresh:
                next_rc += RC_PERIOD_NS
                ch = pk.channels(*pilot.sticks(t, quad))
            fdm = sense(quad, t, rng, f)
            lag = [*lag[1:], quad.w * POLE_PAIRS]
            current = pack_current(u, quad.w)
            step = Step(k, t, k, t_ns, battery=(PACK_OCV - PACK_R * current, current) if f.battery else None)
            for hook in hooks:
                hook(step, ctx)
            packet = pk.pack_v1(
                step.seq,
                step.t_ns,
                fdm,
                lag[0],
                ch,
                rc_fresh=rc_fresh,
                rc_lost=step.rc_lost,
                battery=step.battery,
                telemetry_valid=step.telemetry_valid,
            )
            for datagram in [packet] if step.datagrams is None else step.datagrams:
                tx.sendto(packet if datagram is None else datagram, pk.addr(pk.PORT_STATE, off))
            try:
                data = rx.recv(512)
                reply = pk.ReplyV1.unpack(data)
            except (TimeoutError, ValueError):
                res["deadlock"] = True
                break
            reply_hash.update(data)
            ctx.last = reply
            res["bad_echo"] += int((reply.seq, reply.t_ns) != (step.seq, step.t_ns))
            res["status_or"] |= reply.status
            u = np.array(reply.motor[:4])
            rcols[k] = (
                *reply.gyro_dps,
                *reply.attitude_deg,
                reply.status,
                reply.flight_mode_flags,
                reply.failsafe_phase,
                reply.arming_disable_flags,
                reply.battery_cv,
                reply.battery_latest_cv,
                reply.amperage_ca,
                reply.amperage_latest_ca,
                reply.battery_cells,
                reply.seq,
                reply.t_ns,
                reply.packet_errors,
                fdm[1],
                -fdm[2],
                fdm[3],
                *(step.battery if step.battery else (math.nan, math.nan)),
            )
            if reply.armed and res["armed_at"] is None:
                res["armed_at"] = t
            elif not reply.armed and res["armed_at"] is not None:
                res.setdefault("disarmed_at", t)
            if f.record:
                rec[k, 18:22] = reply.notch_hz[:4]
                rec[k, 22:26] = reply.motor_hz[:4]
                record(rec, k, quad, u)
            quad.step(u)
            res["steps"] = k + 1
        res["wall_s"] = time.perf_counter() - t0
    res["reply_sha256"] = reply_hash.hexdigest()
    res["packet_errors"] = int(rcols[res["steps"] - 1, RCOLS.index("packet_errors")]) if res["steps"] else 0
    return summarise(f, res, rec), rec, rcols[: res["steps"]], ctx


def summarise(f: Flight, res: dict, rec: np.ndarray) -> dict:
    k = res["steps"]
    dt = f.dt
    out = {
        "packet": f.packet,
        "gyro_rate": f.gyro_rate,
        "script": f.script,
        "mode": f.mode,
        "mirrored": f.mirrored,
        "yaw_sign": f.yaw_sign,
        "acc_sign": f.acc_sign,
        "spin_mismatch": f.spin_mismatch,
        "passes": f.scheduler_passes,
        "seed": f.seed,
        "steps": k,
        "deadlock": res["deadlock"],
        "wall_s": res.get("wall_s", 0.0),
        "speedup": k * dt / res["wall_s"] if res.get("wall_s") else 0.0,
        "armed_at": res["armed_at"],
        "disarmed_at": res.get("disarmed_at"),
        "bad_echo": res["bad_echo"],
        "reply_sha256": res["reply_sha256"],
        "status_or": res.get("status_or", 0),
        "packet_errors": res.get("packet_errors", 0),
    }
    if len(rec) and k:
        out |= {
            "final_pos": rec[k - 1, 0:3].tolist(),
            "fell": bool(rec[k - 1, 2] < 0.5),
            "traj_sha256": hashlib.sha256(rec[:k, :18].tobytes()).hexdigest(),
            "max_rate_deg": np.degrees(np.abs(rec[:k, 7:10]).max(axis=0)).round(1).tolist(),
            "final_yaw_deg": round(math.degrees(yaw_of(rec[k - 1, 3:7])), 2),
            "segments": segment_rates(f, rec[:k]),
            "hover_u_cw_ccw": hover_balance(f, rec[:k]),
        }
        out |= rpm_tracking(rec[:k], f.gyro_rate)
    return out


def segment_rates(f: Flight, rec: np.ndarray) -> list:
    """Commanded and achieved body rates (deg/s, FLU), or tilt (deg) in angle and horizon modes,
    over the second half of each segment."""
    out = []
    for start, end, cmd, _ in segments(SCRIPTS[f.script], f.shift):
        a, b = round(start / f.dt), min(round(end / f.dt), len(rec))
        if b - a < 2:
            continue
        half = rec[(a + b) // 2 : b]
        if f.mode == "acro":
            achieved = np.degrees(half[:, 7:10]).mean(axis=0)
        else:
            achieved = np.degrees(np.array([euler_flu(q) for q in half[:, 3:7]])).mean(axis=0)
        out.append([start, end, list(cmd), achieved.round(2).tolist()])
    return out


def hover_balance(f: Flight, rec: np.ndarray) -> list[float] | None:
    """Mean command of the clockwise and of the counter-clockwise rotor pair in steady hover.

    Zero yaw torque needs equal pair speeds, so a correct yaw sign holds the pairs equal.
    """
    script = segments(SCRIPTS[f.script], f.shift)
    a = round((T_RELEASE + f.shift + 1.0) / f.dt)
    b = min(round((script[0][0] if script else f.end) / f.dt), len(rec))
    if b <= a:
        return None
    s = np.asarray(spin(f))
    u = rec[a:b, 10:14]
    return [float(u[:, s < 0].mean()), float(u[:, s > 0].mean())]


def rpm_tracking(rec: np.ndarray, gyro_rate: int) -> dict:
    """Notch centre and filtered motor frequency against the rotor frequency fed as eRPM.

    Only samples with the rotor between 110 Hz and 0.47 of the loop rate count: the notch is
    clamped to [rpm_filter_min_hz, 0.48 * loop rate] and fades in above the minimum.
    """
    f = rec[:, 14:18] / (2.0 * np.pi)
    notch, motor_hz = rec[:, 18:22], rec[:, 22:26]
    top = 0.47 * gyro_rate
    ok = (f > 110.0) & (f < top) & (notch > 0.0)
    if not ok.any():
        return {"rpm_samples": 0}
    e_notch = np.abs(notch - f)[ok]
    e_motor = np.abs(motor_hz - f)[ok]
    return {
        "rpm_samples": int(ok.sum()),
        "notch_err_hz": [float(np.median(e_notch)), float(np.percentile(e_notch, 99))],
        "motor_hz_err_hz": [float(np.median(e_motor)), float(np.percentile(e_motor, 99))],
        "rotor_hz_range": [float(f[ok].min()), float(f[ok].max())],
        "notch_hz_max": float(notch.max()),
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--packet", choices=("v0", "v1"), default="v1")
    ap.add_argument("--gyro-rate", type=int, default=1000)
    ap.add_argument("--script", choices=sorted(SCRIPTS), default="acro")
    ap.add_argument("--shift", type=float, default=0.0)
    ap.add_argument("--runs", type=int, default=1)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--seed-step", type=int, default=0)
    ap.add_argument("--mirrored", action="store_true")
    ap.add_argument("--yaw-sign", type=float, default=1.0)
    ap.add_argument("--acc-sign", type=float, default=1.0)
    ap.add_argument("--spin-mismatch", action="store_true")
    ap.add_argument("--passes", type=int)
    ap.add_argument("--dshot-detect-ms", type=int)
    ap.add_argument("--port-offset", type=int, default=0)
    ap.add_argument("--t-end", type=float)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--save", type=Path, help="save each run's record as <save>_<i>.npy")
    opt = ap.parse_args()
    work = Path(tempfile.mkdtemp(prefix="fw1_"))
    base = Flight(
        packet=opt.packet,
        gyro_rate=opt.gyro_rate,
        script=opt.script,
        shift=opt.shift,
        t_end=opt.t_end,
        mirrored=opt.mirrored,
        yaw_sign=opt.yaw_sign,
        acc_sign=opt.acc_sign,
        spin_mismatch=opt.spin_mismatch,
        passes=opt.passes,
        dshot_detect_ms=opt.dshot_detect_ms,
        port_offset=opt.port_offset,
    )
    eeprom = provision(base, work)
    opt.out.parent.mkdir(parents=True, exist_ok=True)
    with open(opt.out, "a") as out:
        for i in range(opt.runs):
            f = dataclasses.replace(base, seed=opt.seed + i * opt.seed_step)
            res, rec, _, _ = fly(f, eeprom, work)
            res["run"] = i
            out.write(json.dumps(res) + "\n")
            out.flush()
            if opt.save:
                np.save(f"{opt.save}_{i}.npy", rec[: res["steps"]])
    shutil.rmtree(work, ignore_errors=True)


if __name__ == "__main__":
    main()
