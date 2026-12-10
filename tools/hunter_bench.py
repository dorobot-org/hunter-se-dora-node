#!/usr/bin/env python3
"""Wheels-off-ground bench for the Hunter SE through HunterCore (hunter_driver.py), no Dora.

  listen  read only, prints the base state every 0.5 s for --secs (sends nothing)
  run     the step sequence below at 50 Hz; Ctrl-C at any time = the driver's stop sequence (zeros, then standby)

Every received and sent frame goes to --log (jsonl). Per step it prints the commanded (v, steer) and the base's
0x221 feedback (v, steer) and the 0x251-0x253 rpm. --steer is the CENTRE angle (as cmd_vel implies); 0x111 / 0x221
carry the INNER front wheel angle, so the feedback steer is larger than --steer on the inner side.

`run` drives the real base: only with the wheels off the ground, the remote in hand, and the user's go. Used on
2026-11-28 (docs/superpowers/plans/2026-11-26-hunter-se-progress.md, "实车测试").
  python3 modules/chassis/hunter_dora/tools/hunter_bench.py listen --port can0
"""
import argparse
import json
import math
import os
import signal
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from agilex_hunter_node import chassis_node as hd  # noqa: E402
from agilex_hunter_node.client import agilex_v2 as ag  # noqa: E402

ALL_IDS = (ag.SYSTEM_STATE_ID, ag.MOTION_STATE_ID, ag.ODOMETRY_ID, 0x251, 0x252, 0x253, 0x261, 0x262, 0x263)


def steps(v, steer):
    # (name, seconds, v, steer or None (= no cmd_vel: the command goes stale))
    return [
        ("hold_zero", 2.0, 0.0, 0.0),
        ("forward", 3.0, v, 0.0),
        ("zero", 2.0, 0.0, 0.0),
        ("reverse", 3.0, -v, 0.0),
        ("zero", 2.0, 0.0, 0.0),
        ("left", 3.0, v, steer),
        ("right", 3.0, v, -steer),
        ("zero", 2.0, 0.0, 0.0),
        ("fwd_then_stale", 2.0, v, 0.0),
        ("stale_cmd", 2.0, None, None),
    ]


class Bench:
    def __init__(self, a):
        self.cfg = hd.check_config({"port": a.port, "max_v": a.max_v, "max_reverse": a.max_v,
                                    "wheelbase": a.wheelbase, "max_steering_angle": a.max_steer,
                                    "min_battery_v": a.min_battery_v})
        self.core = hd.HunterCore(self.cfg)
        self.sock = hd.open_can(a.port, ALL_IDS)
        self.send_raw = hd.Sender(self.sock)
        self.log = open(a.log, "a", buffering=1)
        self.t0 = time.monotonic()
        self.rpm = {}
        self.odo = None

    def w(self, **kv):
        kv["t"] = round(time.monotonic() - self.t0, 4)
        self.log.write(json.dumps(kv) + "\n")

    def send(self, frames):
        for cid, data in frames:
            self.w(dir="tx", id=hex(cid), data=bytes(data).hex())
        self.send_raw(frames)

    def poll(self):
        t = time.monotonic()
        fr = hd.drain(self.sock)
        for cid, data in fr:
            self.w(dir="rx", id=hex(cid), data=bytes(data).hex())
            if cid in (0x251, 0x252, 0x253):
                self.rpm[cid] = ag.decode_act_hs(data)["rpm"]
            elif cid == ag.ODOMETRY_ID:
                self.odo = ag.decode_odometry(data)
        return fr, t

    def feed(self):
        fr, t = self.poll()
        for cid, data in fr:
            self.core.on_frame(cid, data, t)
        return t

    def status(self):
        b = self.core.base
        return ("mode %-9s reason %-22s ctrl %2d veh %2d err 0x%04x bat %.1f V | fb v %+.3f steer %+.3f | rpm %s"
                % (self.core.mode, self.core.reason, b["control_mode"], b["vehicle_state"], b["error_code"],
                   b["battery_v"], b["v"], b["steer"], [self.rpm.get(i) for i in (0x251, 0x252, 0x253)]))


def cmd_for(v, steer, L):
    # cmd_vel (v, w) that HunterCore turns back into (v, steer)
    return {"linear": {"x": v}, "angular": {"z": (v * math.tan(steer) / L) if v else 0.0}}


def listen(b, secs):
    end = time.monotonic() + secs
    nxt = 0.0
    while time.monotonic() < end:
        t = b.feed()
        if t >= nxt:
            print(b.status(), flush=True)
            nxt = t + 0.5
        time.sleep(hd.TICK_S)


def run(b, a):
    stop = {"flag": False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(flag=True))
    signal.signal(signal.SIGTERM, lambda *_: stop.update(flag=True))
    listen(b, 1.0)
    t = b.feed()
    b.send(b.core.on_arm(t, {"arm": True}))
    b.w(ev="arm", mode=b.core.mode, reason=b.core.reason)
    if b.core.mode != "armed":
        print("arm refused: %s" % b.core.reason)
        return 1
    print("armed")
    seq = steps(a.v, a.steer)
    aborted = None
    for name, secs, v, steer in seq:
        if stop["flag"] or b.core.mode != "armed":
            break
        print("--- %s %.1fs cmd v %s steer %s" % (name, secs, v, steer), flush=True)
        b.w(ev="step", name=name, v=v, steer=steer)
        t_end = time.monotonic() + secs
        acc = []
        nxt = 0.0
        while time.monotonic() < t_end and not stop["flag"]:
            t = b.feed()
            if v is not None:
                b.core.on_cmd_vel(t, cmd_for(v, steer, a.wheelbase))
            frames, _ = b.core.tick(t)
            b.send(frames)
            if b.core.mode != "armed":
                aborted = b.core.reason
                break
            acc.append((b.core.last_cmd, b.core.base["v"], b.core.base["steer"]))
            if t >= nxt:
                print("  sent v %+.3f steer %+.3f | %s" % (b.core.last_cmd + (b.status(),)), flush=True)
                nxt = t + 0.5
            time.sleep(hd.TICK_S)
        if acc:
            tail = acc[len(acc) // 2:]
            print("  [%s] second half: fb v %+.3f steer %+.3f" % (
                name, sum(x[1] for x in tail) / len(tail), sum(x[2] for x in tail) / len(tail)), flush=True)
        if aborted:
            print("driver disarmed itself: %s" % aborted)
            break
    if stop["flag"]:
        print("Ctrl-C: stopping")
    if b.core.mode == "armed":
        b.send(b.core.on_arm(time.monotonic(), {"arm": False}))
    sent = hd.run_stop_sequence(b.core, time.monotonic, time.sleep, lambda: b.feed() and [], b.send)
    b.w(ev="stopped", frames=len(sent), reason=b.core.reason)
    print("stopped: %d stop frames, reason %s" % (len(sent), b.core.reason))
    listen(b, 2.0)
    return 0 if not aborted else 3


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("what", choices=("listen", "run"))
    p.add_argument("--port", default="can0")
    p.add_argument("--secs", type=float, default=5.0)
    p.add_argument("--v", type=float, default=0.05, help="m/s (default 0.05)")
    p.add_argument("--steer", type=float, default=0.15, help="rad (default 0.15, about 8.6 deg)")
    p.add_argument("--max-v", type=float, default=0.10)
    p.add_argument("--wheelbase", type=float, default=0.55)
    p.add_argument("--max-steer", type=float, default=0.26359, help="rad, centre angle (the profile's)")
    p.add_argument("--min-battery-v", type=float, default=22.0)
    p.add_argument("--log", default="hunter_bench_%s.jsonl" % time.strftime("%Y%m%d_%H%M%S"), help="jsonl log (default: in the current directory)")
    a = p.parse_args()
    if a.v > a.max_v or abs(a.steer) > a.max_steer:
        p.error("--v / --steer above the caps")
    b = Bench(a)
    print("log %s" % a.log)
    if a.what == "listen":
        listen(b, a.secs)
        return 0
    return run(b, a)


if __name__ == "__main__":
    sys.exit(main())
