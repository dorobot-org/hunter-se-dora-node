"""AgileX CAN protocol V2 codec for the Hunter SE (as ugv_sdk src/protocol_v2, big-endian, all frames dlc 8).

Byte layouts checked on the car (2026-11-28, Xavier, can0 500 kbit/s): see hunter_driver.py and the README.

  0x111  motion command   >hhhh  linear (mm/s), angular (0.001 rad/s, 0 on Hunter), lateral (0), steering (0.001 rad)
  0x421  control mode     B..    0 standby, 1 CAN command
  0x211  system state     >BBHHBB vehicle_state (0 ok, 1 e-stop, 2 exception), control_mode (0 standby, 1 CAN,
                                  2 UART, 3 RC), battery (0.1 V), error_code, reserved, count
  0x221  motion state     >hhhh  linear (mm/s), angular, lateral, steering (0.001 rad)
"""
import math
import struct

MOTION_CMD_ID = 0x111
CTRL_MODE_ID = 0x421
SYSTEM_STATE_ID = 0x211
MOTION_STATE_ID = 0x221
ODOMETRY_ID = 0x311
ACT_HS_IDS = (0x251, 0x252, 0x253)

CONTROL_STANDBY, CONTROL_CAN, CONTROL_UART, CONTROL_RC = 0, 1, 2, 3
# The Hunter SE reports 2 (not ugv_sdk's 3) while the remote has taken over (seen 2026-11-28, RC takeover on the
# ground): both count as remote control.
RC_MODES = (2, 3)
CONTROL_RC_HUNTER = 2

_CMD = struct.Struct(">hhhh")
_SYS = struct.Struct(">BBHHBB")
_ODO = struct.Struct(">ii")
_HS = struct.Struct(">hhi")
_FRAME = struct.Struct("=IB3x8s")


def _i16(x):
    if not math.isfinite(x):
        raise ValueError("not a finite number: %r" % (x,))
    return max(-32768, min(32767, int(round(x))))


def encode_motion_cmd(v, steer):
    return _CMD.pack(_i16(v * 1000), 0, 0, _i16(steer * 1000))


def decode_motion_cmd(data):
    v, w, lat, s = _CMD.unpack(bytes(data)[:8])
    return v / 1000.0, s / 1000.0


def encode_ctrl_mode(mode):
    return bytes([mode & 0xFF]) + bytes(7)


def decode_system_state(data):
    vs, cm, bat, err, _r, cnt = _SYS.unpack(bytes(data)[:8])
    return {"vehicle_state": vs, "control_mode": cm, "battery_v": bat / 10.0, "error_code": err, "count": cnt}


def encode_system_state(vs, cm, battery_v, err, cnt):
    return _SYS.pack(vs, cm, int(round(battery_v * 10)), err, 0, cnt & 0xFF)


def decode_motion_state(data):
    v, w, lat, s = _CMD.unpack(bytes(data)[:8])
    return {"v": v / 1000.0, "w": w / 1000.0, "steer": s / 1000.0}


def encode_motion_state(v, w, steer):
    return _CMD.pack(_i16(v * 1000), _i16(w * 1000), 0, _i16(steer * 1000))


def decode_odometry(data):
    l, r = _ODO.unpack(bytes(data)[:8])
    return {"left_m": l / 1000.0, "right_m": r / 1000.0}


def decode_act_hs(data):
    rpm, cur, pulses = _HS.unpack(bytes(data)[:8])
    return {"rpm": rpm, "current_a": cur / 10.0, "pulses": pulses}


def pack_frame(can_id, data):
    data = bytes(data)
    return _FRAME.pack(can_id, len(data), data.ljust(8, b"\0"))


def unpack_frame(raw):
    can_id, dlc, data = _FRAME.unpack(raw[:16])
    return can_id & 0x1FFFFFFF, data[:dlc]
