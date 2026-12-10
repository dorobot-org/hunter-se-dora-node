#!/usr/bin/env python3
"""agilex_hunter_node.chassis_node -- the Dora Nav chassis adapter for the AgileX Hunter SE (CAN protocol V2), after
Dora Nav's docs/CHASSIS_CONTRACT.md v1 (Ackermann section).

Driver agilex_hunter_v2 (robots/_drivers/agilex_hunter_v2.yaml of this package), robot robots/agilex_hunter_se. dora
starts it through nodes/chassis.py (or the agilex-hunter-chassis entry point); run with the venv python.
Structure follows Dora Nav's tools/conformance/selftest/minimal_ackermann_driver.py; the arm / stop checks follow
Dora Nav's modules/chassis/tracer_dora_node (same AgileX V2 base protocol).

HunterCore: pure logic, explicit times, (can_id, data) frames in and out; no I/O.
  disarmed  sends nothing (boot)
  arm       refused when stopping / estop / no base frame within base_silent_s / control_mode 2 or 3 (RC; the Hunter SE reports 2) /
            vehicle_state != 0 or error_code != 0 / battery < min_battery_v; else one 0x421#01 -> armed
  armed     every tick one 0x111: latest cmd_vel (if <= cmd_timeout_s old and base feedback <= link_fresh_s old)
            converted to (v, steer), else zeros. Disarms on base_silent, rc_override, base_fault, and
            base_not_in_can_mode (control_mode != 1 for can_mode_grace_s after arming)
  stopping  zeros for stop_hold_s, then 0x421#00, then silence
state       {"mode","armed","estop","reason","control_mode","vehicle_state","error_code","battery_v","rc"?}: control_mode
            raw; rc (contract v1, optional) = control_mode 2 or 3 (remote control), left out before the first 0x211
cmd_vel -> (v, steer): steer = clamp(atan(L w / v), +-max_steering_angle); v = clamp(v, -max_reverse, max_v);
            |v| < 1e-6 -> (0, 0)
on the wire: the Hunter's 0x111 / 0x221 steering angle is the INNER front wheel's (2026-11-28: driving at 0.282 rad
            gave R 2.17 m = L / tan(0.282) + T/2; full lock 0.312 -> 1.96 m = the 1.9 m spec). The centre angle above
            is sent as inner = atan(tan(c) / (1 - T tan|c| / (2 L))) (sign kept), capped at max_inner_steer
            (track_width T 0.52 m, user 2026-11-28; max_inner_steer 0.30, full lock 0.312)
"""
import json
import math
import os
import signal
import struct
import sys
import time
import traceback

from .client import agilex_v2 as ag
from .client.can_bus import Sender, drain, open_can  # noqa: F401  (re-exported)
from .client.steering import center_to_inner, inner_to_center  # noqa: F401  (re-exported)

TICK_S = 0.02
STATE_PERIOD_S = 0.2
STOP_SLACK_S = 0.3
V_EPS = 1e-6
_EPS = 1e-9

ZERO = (ag.MOTION_CMD_ID, ag.encode_motion_cmd(0.0, 0.0))
STANDBY = (ag.CTRL_MODE_ID, ag.encode_ctrl_mode(ag.CONTROL_STANDBY))
COMMAND_MODE = (ag.CTRL_MODE_ID, ag.encode_ctrl_mode(ag.CONTROL_CAN))
KINEMATICS = ("max_v", "max_reverse", "wheelbase", "max_steering_angle")


def _num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def check_config(cfg, where="config"):
    if not isinstance(cfg.get("port"), str) or not cfg["port"]:
        raise ValueError("%s: port must be a CAN interface name" % where)
    for k in KINEMATICS:
        if not _num(cfg.get(k)):
            raise ValueError("%s: %s must be a number" % (where, k))
    if cfg["wheelbase"] <= 0 or not 0 < cfg["max_steering_angle"] < math.pi / 2 or cfg["max_reverse"] < 0 \
            or cfg["max_v"] < 0:
        raise ValueError("%s: want wheelbase > 0, 0 < max_steering_angle < pi/2, max_v >= 0, max_reverse >= 0" % where)
    if float(cfg.get("cmd_timeout_s", 0.5)) > 0.5:
        raise ValueError("%s: cmd_timeout_s must be <= 0.5 (contract)" % where)
    return cfg


def _clamp(x, lo, hi):
    return max(lo, min(hi, x))


class HunterCore:
    def __init__(self, cfg):
        self.cmd_timeout_s = float(cfg.get("cmd_timeout_s", 0.5))
        self.stop_hold_s = float(cfg.get("stop_hold_s", 0.5))
        self.max_v, self.max_reverse = float(cfg["max_v"]), float(cfg["max_reverse"])
        self.wheelbase = float(cfg["wheelbase"])
        self.max_steer = float(cfg["max_steering_angle"])
        self.track = float(cfg.get("track_width", 0.52))
        self.max_inner = float(cfg.get("max_inner_steer", 0.30))
        self.min_battery_v = float(cfg.get("min_battery_v", 22.0))
        self.base_silent_s = float(cfg.get("base_silent_s", 1.0))
        self.link_fresh_s = float(cfg.get("link_fresh_s", 0.15))
        self.can_mode_grace_s = float(cfg.get("can_mode_grace_s", 0.5))
        self.mode, self.reason = "disarmed", "boot"
        self.estop = False
        self.standby_pending = False
        self.armed_since = self.stop_since = None
        self.cmd_t, self.cmd_v, self.cmd_w = None, 0.0, 0.0
        self.base_t = None          # last 0x211 / 0x221
        self.sys_t = None           # last 0x211
        self.base = {"vehicle_state": -1, "control_mode": -1, "error_code": 0, "battery_v": 0.0,
                     "v": 0.0, "w": 0.0, "steer": 0.0}
        self.last_cmd = (0.0, 0.0)  # (v, centre steer) of the last 0x111
        self._last_key = self._last_state_t = None

    def convert(self, v, w):
        if abs(v) < V_EPS:
            return 0.0, 0.0
        steer = _clamp(math.atan(self.wheelbase * w / v), -self.max_steer, self.max_steer)
        return _clamp(v, -self.max_reverse, self.max_v), steer

    def wire_steer(self, center):
        """The 0x111 steering value (inner front wheel, rad) for a centre angle."""
        i = center_to_inner(center, self.wheelbase, self.track)
        return _clamp(i, -self.max_inner, self.max_inner)

    def on_frame(self, can_id, data, t):
        try:
            if can_id == ag.SYSTEM_STATE_ID:
                s = ag.decode_system_state(data)
                for k in ("vehicle_state", "control_mode", "error_code", "battery_v"):
                    self.base[k] = s[k]
                self.base_t = self.sys_t = t
            elif can_id == ag.MOTION_STATE_ID:
                self.base.update(ag.decode_motion_state(data))
                self.base_t = t
        except (struct.error, ValueError, IndexError):
            pass

    def on_cmd_vel(self, t, msg):
        lin, ang = msg.get("linear", {}), msg.get("angular", {})
        if not isinstance(lin, dict) or not isinstance(ang, dict):
            return []
        v, w = lin.get("x", 0.0), ang.get("z", 0.0)
        if _num(v) and _num(w):
            self.cmd_t, self.cmd_v, self.cmd_w = t, float(v), float(w)
        return []

    def on_arm(self, t, msg):
        arm = msg.get("arm") if isinstance(msg, dict) else None
        if not isinstance(arm, bool):
            return []
        if not arm:
            self._begin_stop(t, "disarm")
            return []
        if self.mode == "armed":
            return []
        if self.mode == "stopping":
            return self._refuse("stopping")
        if self.estop:
            return self._refuse("estop")
        b = self.base
        if self.sys_t is None or t - self.base_t > self.base_silent_s:
            return self._refuse("no_base_state")
        if b["control_mode"] in ag.RC_MODES:
            return self._refuse("rc_mode")
        if b["vehicle_state"] != 0 or b["error_code"] != 0:
            return self._refuse("base_fault")
        if b["battery_v"] < self.min_battery_v:
            return self._refuse("low_battery")
        self.mode, self.reason, self.armed_since, self.standby_pending = "armed", "armed", t, False
        return [COMMAND_MODE]

    def on_estop(self, t, msg):
        on = msg.get("estop") if isinstance(msg, dict) else None
        if not isinstance(on, bool):
            on = True
        self.estop = on
        if on:
            self._begin_stop(t, "estop")
        return []

    def on_upstream_lost(self, t):
        self._begin_stop(t, "upstream_lost")

    def on_stop(self, t):
        self._begin_stop(t, "shutdown")
        return self.mode == "stopping"

    def tick(self, t):
        frames = []
        b = self.base
        live = self.base_t is not None and t - self.base_t <= self.link_fresh_s + _EPS
        if self.mode == "armed":
            heard = self.base_t if self.base_t is not None else self.armed_since
            if t - heard > self.base_silent_s:
                self._begin_stop(t, "base_silent")
                self.standby_pending = True
            elif b["control_mode"] in ag.RC_MODES:
                self._begin_stop(t, "rc_override")
            elif b["vehicle_state"] != 0 or b["error_code"] != 0:
                self._begin_stop(t, "base_fault")
            elif live and b["control_mode"] != ag.CONTROL_CAN and t - self.armed_since > self.can_mode_grace_s + _EPS:
                self._begin_stop(t, "base_not_in_can_mode")
        if self.mode == "armed":
            fresh = live and self.cmd_t is not None and t - self.cmd_t <= self.cmd_timeout_s + _EPS
            v, steer = self.convert(self.cmd_v, self.cmd_w) if fresh else (0.0, 0.0)
            self.last_cmd = (v, steer)
            frames.append((ag.MOTION_CMD_ID, ag.encode_motion_cmd(v, self.wire_steer(steer))))
        elif self.mode == "stopping":
            if t - self.stop_since < self.stop_hold_s - _EPS:
                self.last_cmd = (0.0, 0.0)
                frames.append(ZERO)
            else:
                frames.append(STANDBY)
                if live:
                    self.standby_pending = False
                self.mode = "disarmed"
        elif self.standby_pending and live:
            self.standby_pending = False
            if b["control_mode"] == ag.CONTROL_CAN:
                frames.append(STANDBY)
        return frames, self._state(t)

    def final_frames(self, t):
        if self.mode == "disarmed":
            return []
        self.mode, self.reason, self.stop_since = "disarmed", "shutdown", t
        return [ZERO, ZERO, ZERO, STANDBY]

    def _refuse(self, why):
        self.reason = "arm_refused:" + why
        return []

    def _begin_stop(self, t, why):
        if self.mode != "armed":
            return
        self.mode, self.reason, self.stop_since = "stopping", why, t

    def _state(self, t):
        b = self.base
        key = (self.mode, self.reason, b["control_mode"], b["vehicle_state"], b["error_code"], self.estop)
        due = self._last_state_t is None or key != self._last_key or t - self._last_state_t >= STATE_PERIOD_S - _EPS
        if not due:
            return None
        self._last_key, self._last_state_t = key, t
        out = {"mode": self.mode, "armed": self.mode == "armed", "estop": self.estop, "reason": self.reason,
               "control_mode": b["control_mode"], "vehicle_state": b["vehicle_state"],
               "error_code": b["error_code"], "battery_v": b["battery_v"]}
        if b["control_mode"] >= 0:      # rc (contract v1, optional): unknown before the base's first 0x211
            out["rc"] = b["control_mode"] in ag.RC_MODES
        return out


def run_stop_sequence(core, now, sleep, poll, send):
    sent = []
    t = now()
    if not core.on_stop(t):
        return sent
    t_end = t + core.stop_hold_s + STOP_SLACK_S
    while core.mode == "stopping" and now() < t_end:
        t = now()
        for cid, data in poll():
            core.on_frame(cid, data, t)
        frames, _ = core.tick(t)
        send(frames)
        sent += frames
        if core.mode != "stopping":
            break
        sleep(TICK_S)
    last = core.final_frames(now())
    send(last)
    return sent + last


def value_json(value):
    try:
        arr = value.to_numpy(zero_copy_only=False)
        if str(arr.dtype) != "uint8":
            return None
        b = bytes(arr)
        return json.loads(b.decode("utf-8")) if b else None
    except Exception:
        return None


def main(argv=None):
    argv = sys.argv if argv is None else argv
    if len(argv) < 2:
        print("usage: agilex-hunter-chassis <config.json>", file=sys.stderr)
        return 2
    try:
        with open(argv[1]) as f:
            cfg = json.load(f)
        if 'execution' in cfg:
            from .execution.runtime import run_node
            return run_node(cfg['execution'])
        cfg = check_config(cfg, argv[1])
        sock = open_can(cfg["port"])
    except (OSError, ValueError) as e:
        print("agilex_hunter: %s" % e, file=sys.stderr)
        return 2

    import numpy as np
    import pyarrow as pa
    from dora import Node

    core = HunterCore(cfg)
    send = Sender(sock)
    flag = {"signal": False}

    def on_signal(*_):
        flag["signal"] = True
    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    print("agilex_hunter: %s on %s; disarmed (listening only)" % (argv[1], cfg["port"]))
    why = "stream_end"
    try:
        node = Node()
        for ev in node:
            if flag["signal"]:
                why = "signal"
                break
            typ, t = ev["type"], time.monotonic()
            if typ == "STOP":
                why = "stop"
                break
            if typ in ("INPUT_CLOSED", "NODE_FAILED"):
                core.on_upstream_lost(t)
                continue
            if typ != "INPUT":
                continue
            iid = ev["id"]
            if iid == "tick":
                for cid, data in drain(sock):
                    core.on_frame(cid, data, t)
                frames, state = core.tick(t)
                send(frames)
                if state is not None:
                    state["timestamp"] = time.time()
                    node.send_output("state", pa.array(np.frombuffer(json.dumps(state).encode(), np.uint8)))
            elif iid == "estop":
                send(core.on_estop(t, value_json(ev["value"])))
            elif iid in ("cmd_vel", "arm"):
                msg = value_json(ev["value"])
                if isinstance(msg, dict):
                    send(getattr(core, "on_" + iid)(t, msg))
        if flag["signal"]:
            why = "signal"
        sent = run_stop_sequence(core, time.monotonic, time.sleep, lambda: drain(sock), send)
        print("agilex_hunter: stopped (%s), %d stop frames, %d send failures" % (why, len(sent), send.failed))
        return 0
    except BaseException:
        traceback.print_exc()
        raise
    finally:
        sock.close()


if __name__ == "__main__":
    sys.exit(main())
