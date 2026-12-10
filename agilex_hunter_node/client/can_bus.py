"""SocketCAN transport for the Hunter SE base (AgileX CAN protocol V2): open a filtered raw socket, drain received
frames, send frames counting failures. No dora; usable alone (client-only scripts, the bench tool)."""
import struct
import sys

from . import agilex_v2 as ag

DRAIN_MAX = 1000


def open_can(port, ids=(ag.SYSTEM_STATE_ID, ag.MOTION_STATE_ID)):
    import socket
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    mask = socket.CAN_EFF_FLAG | socket.CAN_SFF_MASK
    sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                    b"".join(struct.pack("=II", i, mask) for i in ids))
    sock.bind((port,))
    sock.setblocking(False)
    return sock


def drain(sock):
    out = []
    for _ in range(DRAIN_MAX):
        try:
            raw = sock.recv(16)
        except (BlockingIOError, InterruptedError):
            break
        if len(raw) >= 16:
            out.append(ag.unpack_frame(raw))
    return out


class Sender:
    def __init__(self, sock):
        self.sock, self.failed = sock, 0

    def __call__(self, frames):
        for cid, data in frames:
            try:
                self.sock.send(ag.pack_frame(cid, data))
            except OSError as e:
                self.failed += 1
                if self.failed in (1, 100, 10000):
                    print("agilex_hunter: CAN send failed (%d so far): %s" % (self.failed, e), file=sys.stderr)


class ExecutionSocketTransport:
    """Injected nonblocking socket only; construction never opens a device.

    The caller configures SO_TIMESTAMPNS and CAN filters before injecting it.
    This adapter is not hardware admission and is not selected by /2 run_node.
    """
    def __init__(self,sock,clock,mapper,*,max_frames):
        if type(max_frames) is not int or not 0<max_frames<=65536:raise ValueError('bounded receive')
        self.sock,self.clock,self.mapper,self.max_frames=sock,clock,mapper,max_frames

    def recv(self):
        from ..execution.socketcan_time import ReceivedFrame,parse_ancillary
        raw_frames=[]
        for _ in range(self.max_frames+1):
            try:raw,ancillary,flags,_=self.sock.recvmsg(16,128)
            except (BlockingIOError,InterruptedError):break
            if len(raw)!=16:raise ValueError('CAN frame size')
            cid,dlc=struct.unpack_from('=IB',raw)
            if dlc!=8:raise ValueError('CAN frame length')
            raw_frames.append((cid,bytes(raw[8:16]),None if flags else parse_ancillary(ancillary)))
        before=self.clock.monotonic_ns();realtime=self.clock.realtime_ns();after=self.clock.monotonic_ns()
        segment=self.mapper.observe_bracket(before,realtime,after)
        return [ReceivedFrame(cid & 0x7ff,data,stamp,segment,cid & ~0x7ff) for cid,data,stamp in raw_frames]

    def send(self,frame):
        raw=ag.pack_frame(frame.can_id,frame.data)
        if self.sock.send(raw)!=len(raw):raise OSError('incomplete CAN write')

    def close(self):self.sock.close()
