"""The hunter_v2 double's logic (fake_hunter_base.FakeHunterBase): run from the repository root,
python3 -m pytest -q modules/chassis/hunter_dora/double/tests"""
import os
import sys

from agilex_hunter_node import chassis_node as hd  # noqa: E402
from agilex_hunter_node.client import agilex_v2 as ag  # noqa: E402
from agilex_hunter_node.double.fake_hunter_base import FakeHunterBase  # noqa: E402


def test_fake_base_reports_motion_and_modes():
    b = FakeHunterBase()
    assert b.on_frame(ag.CTRL_MODE_ID, ag.encode_ctrl_mode(1), 0) == [{"kind": "mode", "mode": "command"}]
    ev = b.on_frame(ag.MOTION_CMD_ID, ag.encode_motion_cmd(0.1, -0.3), 0)
    assert ev[0]["v"] == 0.1 and abs(ev[0]["steer"] - hd.inner_to_center(-0.3, 0.55, 0.52)) < 1e-12
    b.on_command({"cmd": "event", "name": "rc_override", "on": True}, 0)
    out = dict(b.periodic(0.0))
    assert ag.decode_system_state(out[ag.SYSTEM_STATE_ID])["control_mode"] == 2



def test_fake_base_events_and_not_ready():
    b = FakeHunterBase()
    b.on_command({"cmd": "event", "name": "base_fault", "on": True}, 0)
    assert ag.decode_system_state(dict(b.periodic(0.0))[ag.SYSTEM_STATE_ID])["error_code"] == 1
    b.on_command({"cmd": "not_ready", "name": "low_battery", "on": True}, 0)
    assert ag.decode_system_state(dict(b.periodic(1.0))[ag.SYSTEM_STATE_ID])["battery_v"] == 20.0
    b.on_command({"cmd": "event", "name": "base_silent", "on": True}, 0)
    assert b.periodic(2.0) == []
    assert b.on_command({"cmd": "quit"}, 0) == [{"kind": "ack", "cmd": "quit"}] and b.quit
