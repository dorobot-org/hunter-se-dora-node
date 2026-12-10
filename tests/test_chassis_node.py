import math
import os
import sys

from agilex_hunter_node import chassis_node as hd  # noqa: E402
from agilex_hunter_node.client import agilex_v2 as ag  # noqa: E402

CFG = {"port": "vcan0", "max_v": 0.3, "max_reverse": 0.2, "wheelbase": 0.55, "max_steering_angle": 0.2637,
       "track_width": 0.52, "max_inner_steer": 0.30}


def sysf(cm=0, vs=0, err=0, bat=26.5):
    return ag.SYSTEM_STATE_ID, ag.encode_system_state(vs, cm, bat, err, 1)


def armed_core(t=0.0):
    c = hd.HunterCore(CFG)
    c.on_frame(*sysf(), t)
    assert c.on_arm(t, {"arm": True}) == [hd.COMMAND_MODE]
    c.on_frame(*sysf(cm=1), t)
    return c


def sent(frames):
    return [ag.decode_motion_cmd(d) for cid, d in frames if cid == ag.MOTION_CMD_ID]


def test_codec_matches_bench_bytes():
    # 2026-11-28 bench: 0x221 0000000000000138 = steer +0.312 (front wheels left); 0x211 0000010900000050
    assert ag.decode_motion_state(bytes.fromhex("0000000000000138"))["steer"] == 0.312
    s = ag.decode_system_state(bytes.fromhex("0000010900000050"))
    assert (s["vehicle_state"], s["control_mode"], s["battery_v"], s["error_code"]) == (0, 0, 26.5, 0)
    assert ag.encode_motion_cmd(0.05, -0.15).hex() == "003200000000ff6a"
    assert ag.encode_ctrl_mode(1).hex() == "0100000000000000"


def test_convert_caps_and_no_turn_in_place():
    c = hd.HunterCore(CFG)
    assert c.convert(0.0, 0.5) == (0.0, 0.0)
    v, s = c.convert(0.1, 10.0)
    assert v == 0.1 and s == CFG["max_steering_angle"]
    v, s = c.convert(-1.0, 0.0)
    assert v == -0.2
    v, s = c.convert(0.2, 0.2 * math.tan(0.1) / 0.55)
    assert abs(s - 0.1) < 1e-9
    v, s = c.convert(-0.1, -0.1 * math.tan(0.1) / 0.55)   # reversing keeps the curvature sign
    assert abs(s - 0.1) < 1e-9


def test_arm_refusals():
    for frame, why in ((sysf(cm=3), "rc_mode"), (sysf(cm=2), "rc_mode"), (sysf(vs=1), "base_fault"), (sysf(err=2), "base_fault"),
                       (sysf(bat=20.0), "low_battery")):
        c = hd.HunterCore(CFG)
        c.on_frame(*frame, 0.0)
        assert c.on_arm(0.0, {"arm": True}) == []
        assert c.reason == "arm_refused:" + why
    c = hd.HunterCore(CFG)
    c.on_arm(0.0, {"arm": True})
    assert c.reason == "arm_refused:no_base_state"


def test_command_timeout_sends_zero():
    c = armed_core()
    c.on_cmd_vel(0.0, {"linear": {"x": 0.1}})
    c.on_frame(*sysf(cm=1), 0.1)
    assert sent(c.tick(0.1)[0]) == [(0.1, 0.0)]
    c.on_frame(*sysf(cm=1), 0.6)
    assert sent(c.tick(0.6)[0]) == [(0.0, 0.0)]


def test_rc_override_and_fault_disarm_then_standby():
    for frame, why in ((sysf(cm=3), "rc_override"), (sysf(cm=2), "rc_override"), (sysf(cm=1, err=1), "base_fault")):
        c = armed_core()
        c.on_frame(*frame, 0.1)
        frames, st = c.tick(0.1)
        assert c.mode == "stopping" and c.reason == why and sent(frames) == [(0.0, 0.0)]
        c.on_frame(*frame, 0.7)
        frames, st = c.tick(0.7)
        assert frames == [hd.STANDBY] and c.mode == "disarmed" and st["armed"] is False


def test_base_not_in_can_mode():
    c = hd.HunterCore(CFG)
    c.on_frame(*sysf(), 0.0)
    c.on_arm(0.0, {"arm": True})
    c.on_frame(*sysf(cm=0), 0.4)
    c.tick(0.4)
    assert c.mode == "armed"
    c.on_frame(*sysf(cm=0), 0.6)
    c.tick(0.6)
    assert c.reason == "base_not_in_can_mode"


def test_base_silent_and_bad_estop():
    c = armed_core()
    c.tick(1.2)
    assert c.reason == "base_silent"
    c = armed_core()
    c.on_estop(0.0, None)
    assert c.estop and c.mode == "stopping"


def test_inner_wheel_on_the_wire():
    # measured 2026-11-28: inner 0.282 -> R 2.17 m; inner 0.312 (full lock) -> ~1.96 m (spec 1.9)
    L, T = 0.55, 0.52
    assert abs(L / math.tan(hd.inner_to_center(0.282, L, T)) - 2.158) < 0.005
    for c in (-0.25, -0.1, 0.0, 0.05, 0.2):
        assert abs(hd.inner_to_center(hd.center_to_inner(c, L, T), L, T) - c) < 1e-12
    c = armed_core()
    c.on_cmd_vel(0.0, {"linear": {"x": 0.2}, "angular": {"z": 10.0}})   # far beyond the cap
    c.on_frame(*sysf(cm=1), 0.02)
    (v, wire), = sent(c.tick(0.02)[0])
    assert v == 0.2 and wire == 0.3                     # inner capped at max_inner_steer
    assert c.last_cmd[1] == CFG["max_steering_angle"]   # centre angle capped by the profile
    c.on_cmd_vel(0.04, {"linear": {"x": -0.2}, "angular": {"z": 10.0}})
    c.on_frame(*sysf(cm=1), 0.04)
    (v, wire), = sent(c.tick(0.04)[0])
    assert v == -0.2 and wire == -0.3                   # reversing: curvature sign kept, inner wheel the other way


def test_state_rc_flag():
    """rc (Dora Nav contract v1, optional): true for control_mode 2 (the Hunter SE's remote) or 3, false otherwise,
    left out before the first 0x211; control_mode stays raw (as Dora Nav's in-tree hunter_dora)."""
    c = hd.HunterCore(CFG)
    _, st = c.tick(0.0)
    assert st["control_mode"] == -1 and "rc" not in st
    for t, cm, rc in ((0.1, 0, False), (0.4, 1, False), (0.7, 2, True), (1.0, 3, True), (1.3, 0, False)):
        c.on_frame(*sysf(cm=cm), t)
        _, st = c.tick(t)
        assert st["control_mode"] == cm and st["rc"] is rc, (cm, st)
