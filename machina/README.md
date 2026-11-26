# Machina's Betaflight fork

This branch, `machina-2026.6.2`, is Betaflight 2026.6.2 (tag `2026.6.2`,
`e0b7bb01b17b21351057e9ead2d1ab39dd44fa16`) with the changes Machina needs to fly the firmware in
its closed-loop simulation: the SITL target in lockstep with Machina's physics, at the gyro rate of
the board it stands for, with the electrical speeds of Machina's ESC models as bidirectional-DShot
telemetry and the pack's voltage and current through the firmware's own ADC meters. Flight code is
unchanged: every change is in the simulator platform (`src/platform/SIMULATOR/`), in the virtual
sensors, or behind `SIMULATOR_BUILD`.

Machina is engineering software for designing and verifying drones; its Betaflight bridge
(`plugins/core_autopilot/betaflight/`, task `w1-s7-betaflight-bridge`) runs this SITL as a separate
process in a container and speaks its lockstep packets. It never links or imports Betaflight code.

## What the fork changes, and why

| Change | Why | Tested by |
|---|---|---|
| `--lockstep`: the simulator owns the clock; each state packet sets virtual time, the main loop runs a fixed number of scheduler passes (`--lockstep-passes`), replies and blocks for the next packet | Stock SITL runs on the wall clock: no two runs are the same trajectory, and it cannot run faster than real time or wait for a slow physics step | `checks.py spike_v0`, `determinism` |
| DShot output with bidirectional telemetry in the SITL target; each ESC's speed is encoded as an ESC encodes it (GCR period, `eeem mmmm mmmm`) for Betaflight's own decoder | The RPM filter, the firmware's main defence against motor noise, runs only on DShot telemetry | `board_rate`, `esc_telemetry` |
| `rpmFilterGetNotchHz()` in simulator builds | So a simulator can check that the notches follow the speeds it feeds in | `board_rate` |
| `--gyro-rate <Hz>`: the virtual gyro at a board's rate (3200, 6400, 6664, 8000, 9000 Hz, with each one's accelerometer rate); in lockstep the realtime tasks run once per state packet, when the virtual gyro holds a sample it has not read | Stock SITL samples at a fixed 1 kHz (`gyro_init.c`), so the PID loop, the filters and the RPM notch ceiling (0.48 of the loop rate) were a 1 kHz board's; a time test in frozen virtual time cannot place a 312.5 us period | `sensor_gyro_unittest`, `board_rate` |
| `--port-offset N`: every UDP and TCP port moves by N; server sockets bind exclusively | Several instances can share one network namespace, and a clash fails loudly instead of splitting packets | `ports` |
| `--dshot-detect-ms <ms>`: the ESCs' protocol detection time that arming waits for (3000 ms by default, as stock) | A simulated ESC is ready when its model says; every run spent its first 3 s unable to arm | `boot` |
| Lockstep packet version 1: magic, version, size, a sequence number and the tick in integer ns; eight ESC electrical speeds (rad/s) with a bit per ESC that answered; the pack's voltage (V) and current (A); a flag for a lost receiver link. The reply echoes seq and t_ns and carries the motors, the motor and notch frequencies, the gyro, the attitude estimate, the arming-disable and flight-mode flags, the failsafe phase, the battery as the firmware reads it, and status bits | D3's sequence integrity (a gap or a repeat is an error) and exact sensor timing; eRPM from Machina's ESC model rather than the ideal rotor speed; the bridge card's battery and status extension | `sequence`, `extension`, `esc_telemetry` |
| A virtual ADC (`USE_ADC` in the SITL target) | The pack's voltage and current reach the firmware through its own ADC meters and calibration, filters and cell-count detection | `extension` |
| Version 0, the 216-byte packet of Machina's probe P1c, is still accepted and answered as before | Older bridges and the probe's evidence stay valid | `spike_v0` |
| The bridge's form, beside version 1: `--lockstep-socket <path>` (an AF_UNIX seqpacket connection instead of UDP; a closed peer ends the run with 0, a packet of another size is refused with 2), and version 0 followed by an `MBXT` block of version 1 (the sequence number echoed, the pack's voltage and current, C2's attitude quaternion, one MSP request in; the arming, mode, failsafe and battery state, the attitude estimate, the accelerometer, setpoints, PID sums, the mixer's normalised FLU input and the MSP response out). With `MBXT` the battery meters take the pack's values as their samples, unfiltered, from the packet that changes them | Machina's merged bridge (`w1-s7-betaflight-bridge`) speaks this form (its `patches/0002-machina-extension.patch`); with it the bridge builds this fork unchanged | `bridge_form`, and the bridge's own tests (`tests/cl_betaflight`) |

The packet layouts are in `src/platform/SIMULATOR/sitl.c` (`lockstepStatePacket_t`,
`lockstepReplyPacket_t`, `lockstepStateV1_t`, `lockstepReplyV1_t`, `machinaStateExt_t`,
`machinaReplyExt_t`) and, for Python, in `machina/harness/bf_packets.py`. Axes follow the Gazebo bridge (`ENABLE_GAZEBO_BRIDGE` 1): the
simulator sends the gyro as (wx, -wy, wz) and the accelerometer as minus the specific force, in
FLU body axes. In version 1 the reply's status bits are: 0 armed, 1 failsafe active, 2 RX
receiving, 3 sequence error, 4 time error, 5 version error (3 to 5 latch), 6 a rate or force beyond
the virtual sensors' range, 7 a voltage or current beyond the virtual ADC's.

For the battery, set `battery_meter = ADC` and `current_meter = ADC` (the defaults stay `NONE`) and
the board's calibration (`vbat_scale`, `vbat_divider`, `vbat_multiplier`, `ibata_scale`,
`ibata_offset`); the fork converts the packet's values with that calibration, so the firmware reads
them back within one ADC count.

## Build and test

Rootless Podman is enough; every build and run is in a container with no network, 6 GB, 4 CPUs,
the highest OOM score and a timeout. Outputs go to `$MACHINA_CACHE/betaflight-fork/`
(`~/.cache/machina` by default).

```sh
git submodule update --init -- src/config lib/modules/dronecan/libcanard
machina/build.sh image        # the run image (Machina's P1c image) and the test image
machina/build.sh sitl         # obj/main/betaflight_SITL.elf, copied to the cache
machina/build.sh unit sensor_gyro_unittest scheduler_unittest sitl_gyro_unittest
machina/run.sh pytest         # the harness's own tests
machina/run.sh checks         # the fast checks: spike_v0 board_rate esc_telemetry signs
                              # angle_horizon attitude sequence extension ports boot determinism
                              # bridge_form
```

`machina/run.sh probe <out.jsonl> --runs 1000 ...` flies cohorts with `machina/harness/bf_probe.py`.
The harness (`machina/harness/`) is ported from Machina's probe P1c: a MuJoCo quad, a scripted
pilot (acro, angle, horizon), the packet codecs, an MSP client, and `checks.py`.

## How Machina takes a release

This fork is published at <https://github.com/MachinaCad/betaflight>, with this branch as its
default.

A release is a tag on this fork, `machina/<upstream tag>-m<n>`, on a commit of this branch, and a
tag never moves. Each tag starts as a candidate. Machina's bridge pins the fork's URL, the tag and
its commit hash in its `build.sh`, builds the SITL from that source in its own container, and runs
its conformance and P1 tests on it. The candidate is qualified when P1's criteria pass through the
bridge: 1,000 runs per scenario, no deadlock, sequence integrity, exact sensor timing, and a spread
within a pre-registered bound. Machina's evidence document records the verdict, and a candidate
that fails is followed by `-m<n+1>`. The first candidate is `machina/2026.6.2-m1`, on `e5a3894a7`,
qualified at local scale on Nov 20.

## Licence and source

Betaflight is free software under the GNU General Public License, version 3 or later (`LICENSE`).
This fork and every change on this branch are under the same licence, as a derivative of
Betaflight; the harness in `machina/` (Python and shell, written by Machina for this fork) is
GPL-3.0-or-later too. The submodules keep their own licences (`src/config`: GPL-3.0;
`lib/modules/dronecan/libcanard`: MIT).

Written offer of source. Machina builds this firmware from source on its users' own computers and
does not distribute its binaries. Should Machina distribute a binary built from this fork, in an
image, an installer or otherwise, it will accompany it with the complete corresponding source, or
with a written offer, valid for at least three years and for as long as Machina offers spare parts
or support for that product, to give anyone who possesses the binary the complete corresponding
source on a durable medium customarily used for software interchange, for no more than the cost of
physically performing the distribution, or from a network server at no charge, as section 6 of the
GPL requires. The source of every Machina tag is this repository at that tag, with its submodules.
Requests: an issue on this repository, <https://github.com/MachinaCad/betaflight/issues>.
