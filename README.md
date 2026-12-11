# hunter-se-dora-node

(Renamed from `agilex-hunter-dora-node` on 2026-11-30; the Python package stays `agilex_hunter_node`.)

AgileX Hunter SE (front-wheel Ackermann) for [Dora Nav](https://github.com/dora-rs/dora-nav): a robot
package that plugs into Dora Nav from outside its source tree. Dora Nav provides planning, localization, control and
the safety gate; this package provides what is specific to the Hunter:

| Part | Where |
| --- | --- |
| Client: AgileX CAN protocol V2 codec, SocketCAN transport, steering geometry (importable without dora) | `agilex_hunter_node/client/` |
| Dora Nav chassis adapter node (Dora Nav `docs/CHASSIS_CONTRACT.md` v1: `cmd_vel` / `arm` / `estop` / `tick` in, `state` out) | `agilex_hunter_node/chassis_node.py`, started by `nodes/chassis.py` or `agilex-hunter-chassis` |
| Hardware double for Dora Nav's conformance L1 (vcan0 only) | `agilex_hunter_node/double/`, started by `nodes/fake_base.py` |
| Robot profile and conformance kit | `robots/agilex_hunter_se/` |
| Driver description (paths relative to this package) | `robots/_drivers/agilex_hunter_v2.yaml` |
| Site: the test room on the Xavier (absolute map paths, this machine's) | `sites/agilex_hunter_lab_20261127/` |
| Wheels-off bench without dora | `tools/hunter_bench.py` |
| Package manifest (format 1.0: the interface versions it requires, the Dora Nav commits it was accepted with) | `dora_nav_package.yaml` |

The Hunter's lidar (RoboSense Helios-16P) and IMU (WitMotion HWT9073-485) drivers are Dora Nav's own, reused.

**Status (2026-12-01):** **L4 on the real car** with this package from a workspace and a read-only Dora Nav `52fc39e`: A', an arc, the U-turn D (67.6 s), C and B reached within 6.1–8.7 cm, e-stop and release; the report has 0 FAIL and 0 SKIP (Dora Nav `docs/superpowers/reports/2026-12-01-hunter-r4-report_l4.json`). `kit.yaml` claims 4.

Earlier: accepted 2026-11-29 with Dora Nav `aefa432` mounted read-only: render, conformance L0-L2 (52 PASS) and a supervised real-car run (preflight, arm, a 0.9 m goal reached in 4.8 s within ~7 cm, disarm) on the Xavier.

**2026-11-30:** paired with Dora Nav `1df5cae` (`dora_nav_package.yaml`): the profile now uses `obstacles.self_filter_margin` (aefa432 rejects it), the lidar sits at 0.799 m, and Dora Nav adds the Ackermann cusp replans, start escape and `carrot_extend`. With that Dora Nav, Dora Nav's in-tree `hunter_se` (same values as this package) reached D (U-turn), C and B twice in a row on the real car.

**2026-11-30 (Dora Nav R3, core `f032f23`):** checked from workspaces on the Xavier: L0-L2 67 PASS, the Hunter scenarios through `run.py scenario --package` (same results as Dora Nav's in-tree `hunter_se` on that core within the run-to-run spread), boot and stop from a workspace, rollback to the in-tree entry and back (`verified` in `dora_nav_package.yaml`). The real-car L4 with this package (estop / release included) is still to do (R4).

## Install

```bash
git clone https://github.com/dorobot-org/hunter-se-dora-node.git
pip install -e "hunter-se-dora-node[dev]"      # optional: nodes/*.py run from the clone without installing
```

dora itself (`dora-rs` 1.1.0, the version Dora Nav pins) comes with Dora Nav's environment; `.[runtime]` pins it too.

## Use with Dora Nav

**Needs a Dora Nav with interface versions** (`contracts/versions.yaml`, R1, 2026-11-30 or later). `dora_nav_package.yaml`
(manifest format 1.0) declares what this package needs: robot profile `>=1.5,<2` (its `dora:` block), driver
description `>=1.0,<2`, chassis contract `>=1.1,<2` (the optional `rc`), sensor formats XYZITRR and IMU_JSON. Dora Nav
checks them before it reads any file here and names both versions when they do not match. A Dora Nav from before R1
does not check: `aefa432` fails on the profile instead (`obstacles.self_filter_margin: unknown field`); `1df5cae`
reads it (it was checked with it) but without any version check. The `verified` list records the Dora Nav commits
this package was accepted with.

Dora Nav is only read; everything generated goes into a workspace outside both trees. From the Dora Nav checkout:

```bash
P=<path to this package>; W=<workspace>; N=$PWD
python3 tools/profile/render.py --robot agilex_hunter_se --site agilex_hunter_lab_20261127 --package $P --workspace $W
python3 tools/conformance/run.py check --robot agilex_hunter_se --site agilex_hunter_lab_20261127 --level 2 --package $P --workspace $W
cd $W/apps/hunter                   # on the car; first `dora stop` / `dora destroy` any other daemon
DORA_ZENOH_CONFIG_OVERLAY=$PWD/gen/zenoh-overlay.json5 dora up
python3 $N/apps/common/daemon_overlay.py $PWD/gen/zenoh-overlay.json5 && \
  dora start hunter-nav.gen.yml --name hunter-nav --detach   # only with the overlay; disarmed until an explicit arm
cd $N && python3 tools/conformance/run.py live preflight --robot agilex_hunter_se --package $P --workspace $W
```

The profile's `dora:` block holds P4B's Dora delivery settings: a 64 MiB shared-memory pool for `rslidar` and
`super_lio`, and zenoh's real-time queue at 16. The pools are in the rendered dataflow. The zenoh queue is in
`gen/zenoh-overlay.json5`, which Dora passes to the nodes only from the daemon's environment. Dora Nav's
`autostart.sh` hands it over and checks it. A daemon started by hand needs it as above; without it the nodes
still run, but on zenoh's default queue of 2. The pools live in `/dev/shm`, so in a container check that `/dev/shm`
is large enough for them (Docker's default is 64 MB).

L1 needs `vcan0`; L2 needs the Studio nav-bridge build (`STUDIO_BRIDGE_DIR`); `live` steps on the real car each need
the operator's go (Dora Nav `docs/INTEGRATION.md`).

### Boot from a workspace (Dora Nav R2 or later)

Dora Nav's boot scripts start this package's dataflow from a workspace (Dora Nav `apps/common/README.md`):

```bash
ROBOT=agilex_hunter_se SITE=agilex_hunter_lab_20261127 NAV_APPS_DIR=hunter NAV_WORKSPACE=$W NAV_PACKAGE=$P \
  bash apps/common/autostart.sh                 # in the Xavier's container add NAV_ENV_SH=/home/demo/dora_nav_x/scripts/env.sh
NAV_APPS_DIR=hunter NAV_WORKSPACE=$W bash apps/common/autostop.sh
```

Checked 2026-11-30 in the Xavier's container with a copy of this package whose chassis is on `vcan0` (lidar on `lo`, no
IMU): `hunter-nav` Running with 15 nodes from the workspace, the adapter listening only, then stopped; `can0` untouched.
On the car (`can0`), starting it is the operator's call. The way back to Dora Nav's in-tree `hunter_se` is in that
README ("回滚").

## The base, as measured on the car (2026-11-28, Xavier, candleLight gs_usb `can0`, 500 kbit/s)

- Protocol **V2** (not agx_sdk's V1). The base sends 0x211 (system state), 0x221 (motion), 0x251-0x253 (motor
  speed: 0x251 the steering motor, 0x252 / 0x253 the rear wheels, opposite signs) and 0x311 at 50 Hz, 0x261-0x263 at
  10 Hz, 0x361 / 0x362 at 2 Hz; no 0x241. The node sends 0x421 (control mode: 1 CAN command, 0 standby) and 0x111
  (motion) every 20 ms while armed.
- 0x111 bytes 0-1: linear velocity, mm/s; bytes 6-7: **steering angle of the inner front wheel**, 0.001 rad, + left.
  0x221 reports the same quantities. Evidence: at an inner angle of 0.282 rad the car drove R ~2.17 m
  (= 0.55 / tan(0.282) + 0.52 / 2 = 2.16), and full lock 0.312 gives 1.96 m (the spec's 1.9 m). So the node turns the
  centre (bicycle) angle the planner means into `inner = atan(tan c / (1 - T tan|c| / 2L))`, capped at
  `max_inner_steer` 0.30; the profile's `max_steering_angle` is the centre angle for that cap (0.26359, R 2.04 m; 0.2636 would be inner 0.3000092, over the cap).
  Wheelbase L 0.55 m, front track T 0.52 m (user).
- 0x211 `control_mode`: 0 standby, 1 CAN command, **2 while the remote control has taken over** (ugv_sdk names 2
  UART and 3 RC; the node treats 2 and 3 as remote control: arm refused `rc_mode`, armed -> `rc_override`).
  `vehicle_state` 1 = e-stop pressed.
- After 0x421#01 the base reports control_mode 1 within 20 ms. Without fresh 0x111 the node sends zeros after
  `cmd_timeout_s` 0.5 s; the wheels stop ~0.3 s later.
- At 0.05-0.1 m/s the rear motors run unevenly (feedback jumps 10-100 mm/s around the right mean); starting from
  rest takes ~0.5 s.


## Behaviour

As `tools/conformance/selftest/minimal_ackermann_driver.py` (the Ackermann reference) and the Tracer node: boots
disarmed; arm refused when stopping, e-stopped, no base frame within `base_silent_s`, remote control, e-stop or fault
on the base, or battery below `min_battery_v`; armed it disarms itself on `base_silent`, `rc_override`, `base_fault`
and `base_not_in_can_mode`; every stop is zeros for `stop_hold_s`, then 0x421#00 standby. `|v| < 1e-6` -> v 0,
steer 0 (no turning in place); reverse capped at `max_reverse`. `state` carries `control_mode` raw and the
contract's optional `rc` (true for control_mode 2 or 3, the remote control; left out before the first 0x211),
which Dora Nav Studio shows as "RC" and L1 checks (`C2.rc_flag`, `C7.rc_override`).

## Tests

```bash
python3 -m pytest -q          # client, adapter logic and the double; no dora, no CAN needed
```

## License

Apache-2.0.
## P1 offline execution feedback (not connected to the robot runtime)

`agilex_hunter_node.execution` contains pure Python observation and source-time
primitives plus a deterministic JSONL replay tool. It does not open CAN, vcan,
serial, network sockets, or Dora graphs. It does not arm the base, send motion,
or implement a task/stop-evidence state machine. The existing chassis entry point,
robot profile and capability declarations are unchanged. In particular, this is
not a fix to the running driver's shared system/motion freshness or optimistic arm.

All CLI output is explicitly simulated, disarmed and `local_reset_ready=false`.
Missing yaw measurement is unknown, not zero; raw CAN `w` and steering-derived yaw
are not accepted as measured IMU yaw. The library's hardware-mode snapshots remain
invalid with no path to enable physical execution in this phase.

Run the small **synthetic** fixture from the package root (Python >=3.10):

```bash
python3 - <<'PY'
import json
from pathlib import Path
roles = ('system', 'linear_motion', 'yaw_motion')
config = {
    'feedback': {
        'robot_id': 'hunter', 'resource': 'base', 'boot_id': 'boot-test',
        'driver_instance': 'driver-1', 'backend_instance': 'backend-1',
        'gate_instance': 'gate-1', 'source_id': 'chassis', 'simulated': True,
        'sources': {r: {'source_id': r, 'source_instance': r + '-1',
                        'max_age_ns': 100, 'max_gap_ns': 30, 'error_bound': 0}
                    for r in roles},
        'queue_capacity': 8,
    },
    'clock_segments': [], 'imu_frame': 'imu',
    'base_rotation': [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
}
Path('/tmp/hunter-p1-example.json').write_text(json.dumps(config))
PY
python3 -m agilex_hunter_node.execution.replay \
  --input tests/fixtures/execution_feedback_v2.jsonl \
  --config /tmp/hunter-p1-example.json \
  --output /tmp/hunter-p1-output.jsonl
python3 -m pytest -q tests
```

The 100/30 ns durations, zero measurement errors, identity rotation and fixed
instance IDs above are test values, **not hardware defaults or calibration**.
pytest >=8 is required for tests, not replay; no new runtime dependency is needed.
Output is replaced atomically only after the whole file succeeds. Invalid schema,
duplicate JSON keys, non-finite JSON constants and backwards processing clocks
return exit code 2 with a line number where applicable; an existing output survives.

Each input event has `kind` and nondecreasing virtual `now_ns`. CAN events contain
`capture_seq`, standard `can_id`, `flags:0`, exactly eight `data_hex` bytes and either
`source_time` or all of `receipt_realtime_ns/mapping_id/latency_bound_ns`. SourceTime
has only `clock_domain/value_ns/uncertainty_ns`. `null` means unknown and never gets
replaced with the current time. Missing capture sequences produce explicit invalid
coverage; no downsampling occurs. IMU events have the `payload` shown in the fixture,
measured rad/s in the configured frame, and their own source instance/sequence.
`tick`, `loss` (role or null), and `invalidate_mapping` (mapping_id) exercise silence,
missing observations and clock discontinuity. No control fields are accepted.

Clock segments explicitly name mapping_id/boot_id, inclusive realtime_min_ns and
realtime_max_ns, and offset_low_ns/offset_high_ns for monotonic minus realtime.
They represent independently confirmed intervals; two wall-clock readings alone
do not establish one. Unknown sample-to-receive latency invalidates sample time.
Invalidated mapping IDs cannot be reused, including for queued old frames.

P2 must supply actual IMU/localization provenance and validated axis transforms.
P3 must integrate ancillary CAN timestamps, receive-loss detection, per-observation
publication, bind/rearm/fence and health protocols, strict Nav wiring and consumer
capability negotiation. The optional `execution.measurement_error` metadata records
measurement bounds separately from speed magnitudes; P3 must validate and account
for them exactly once. P1 advertises no execution capabilities. Physical timing,
measurement accuracy and local confirmation still require device evidence. AIEP
implementation remains paused.


## Opt-in SDK execution /2 (offline validation)

> **Experimental / 实验性：** the execution /2 interface in this package (`nav-exec/2`, `execution_v2.schema.json`) is a working draft used by an early ARP (Agentic Robot Protocol) prototype. It may change without notice and is not a published ARP specification.
>
> 此处的 execution /2 接口（`nav-exec/2`、`execution_v2.schema.json`）是 ARP（智能体机器人协议）早期原型所用的工作草案，可能随时变更，不是已发布的 ARP 规范。

`nodes/chassis.py` selects the new serialized execution runtime only when the config has an `execution` object. Existing deployment commands and legacy configs retain their behavior. The private runtime has separate epoch arming, task motion permission and health expiry; queued frames carry single-use permissions checked immediately before a nonblocking write. A fresh system observation after the successful mode request confirms arming.

The driver declaration advertises the implemented /2 software interfaces: `execution.feedback/2`, `execution.arm_ack/2`, `execution.command_fence/2`, `execution.mode/1`. These declarations do **not** admit hardware execution. The production /2 entry point currently rejects `simulated:false` before any Dora/device setup. Simulation uses explicit synthetic feedback; tests inject a fake transport and fake Dora ABI. The SocketCAN recvmsg adapter and realtime/monotonic bracket mapper are tested with constructed bytes, never a real CAN/vcan socket.

The generated execution config contains authority bounds, per-role feedback policy, an immutable source manifest/local template, measured IMU frame/rotation and clock mapping limits. Source process instances are discovered during source startup, never copied from a prior deployment. `confirmation:simulated_test` is permitted only in simulation; no approved local physical confirmation channel exists yet. Offline unit results do not validate a physical watchdog, braking distance or stop thresholds. AIEP remains paused.
