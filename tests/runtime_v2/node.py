"""One shared Node wraps the unchanged Hunter runtime. Faults only drop/delay bytes."""
from copy import deepcopy
from contextlib import contextmanager
import argparse
import json
import os
from pathlib import Path
import threading
import time
from agilex_hunter_node.execution.runtime import run_node
from .plant import PlantTransport


def wire(value):
    if isinstance(value,(bytes,bytearray)):return bytes(value)
    return bytes(value.to_numpy(zero_copy_only=False))


class CpuSplit:
    """Test-only diagnostics (P4B shakedown 6: the chassis thread ran near a full core). The thread's CPU time by
    activity, one JSON line per full second: Dora receive, Dora send, trace writes, the runtime's handling per input
    port, and the rest (this proxy's own work). Written as cpu_split.json next to the node's test trace, which trace
    evidence (*.jsonl) never reads; no acceptance criterion uses it. The partial last second is not written."""
    def __init__(self,path,*,clock=time.monotonic_ns,cpu=time.thread_time_ns):
        self.clock,self.cpu=clock,cpu;self.stream=open(path,'a');self._window(clock())
    def _window(self,now):self.start=now;self.cpu0=self.cpu();self.acc={};self.n={}
    def add(self,key,ns):self.acc[key]=self.acc.get(key,0)+ns
    def count(self,key):self.n[key]=self.n.get(key,0)+1
    def inner(self):return self.acc.get('dora_send',0)+self.acc.get('record',0)
    def maybe_flush(self):
        now=self.clock()
        if now-self.start<1_000_000_000:return
        total=self.cpu()-self.cpu0;cpu=dict(self.acc);cpu['other']=total-sum(cpu.values())
        self.stream.write(json.dumps(dict(kind='cpu_split',at_ns=now,wall_ns=now-self.start,thread_cpu_ns=total,cpu_ns=cpu,events=self.n))+'\n')
        self.stream.flush();self._window(now)
    def close(self):self.stream.close()


class NoSplit:
    @staticmethod
    def cpu():return 0
    def add(self,key,ns):pass
    def count(self,key):pass
    def inner(self):return 0
    def maybe_flush(self):pass
    def close(self):pass


class NodeProxy:
    def __init__(self,node,faults,record,*,clock,trigger_path=None,split=None):
        allowed={'drop_fence_operation','delay_fence_operation','delay_fence_ns','drop_ack_operation'}
        if not isinstance(faults,dict) or set(faults)-allowed:raise ValueError('unsupported test fault')
        if 'delay_fence_operation' in faults and (type(faults.get('delay_fence_ns')) is not int or faults['delay_fence_ns']<=0):raise ValueError('bounded positive delay required')
        self.node,self.faults,self.clock=node,deepcopy(faults),clock
        self.split=split or NoSplit()
        def timed_record(event,_record=record,_split=self.split):
            c=_split.cpu();_record(event);_split.add('record',_split.cpu()-c)
        self.record=timed_record if split else record
        self.trigger_path=Path(trigger_path) if trigger_path else None;self.trigger_loaded=False;self.trigger_action=None
        self.used=set();self.delayed=[];self.owner=threading.get_ident()

    def _owner(self):
        if threading.get_ident()!=self.owner:raise RuntimeError('shared Dora context must stay on owner thread')

    def __iter__(self):
        for event in self._events():
            split=self.split;c=split.cpu();inner=split.inner()
            yield event
            split.add('handle:'+(event['id'] if event['type']=='INPUT' else event['type']),split.cpu()-c-(split.inner()-inner))
            split.count(event['id'] if event['type']=='INPUT' else event['type']);split.maybe_flush()

    def _received(self):
        source=iter(self.node);split=self.split
        while True:
            c=split.cpu()
            try:event=next(source)
            except StopIteration:return
            split.add('dora_recv',split.cpu()-c)
            yield event

    def _events(self):
        for event in self._received():
            self._owner();now=self.clock.monotonic_ns()
            if event["type"]!="INPUT":self.record(dict(kind="lifecycle",event_type=event["type"],at_ns=now))
            ready=[p for p in self.delayed if p[0]<=now];self.delayed=[p for p in self.delayed if p[0]>now]
            for _,old in ready:
                self.record(dict(kind='deliver_delayed',at_ns=now,port=old['id'],wire_hex=wire(old['value']).hex()))
                yield old
            if event['type']=='INPUT' and event['id']!='tick':
                raw=wire(event['value']);self.record(dict(kind='receive',at_ns=now,port=event['id'],wire_hex=raw.hex()))
                try:m=json.loads(raw)
                except (ValueError,TypeError):m={}
                if event['id']=='cmd_vel' and isinstance(m,dict) and m.get('kind') in ('revoke','retire'):
                    operation=m.get('request',{}).get('operation_id')
                    if self.trigger_path and not self.trigger_loaded and self.trigger_path.is_file():
                        trigger=json.loads(self.trigger_path.read_text())
                        if set(trigger)!={'action'} or trigger['action'] not in ('drop_fence','drop_ack'):raise ValueError('invalid test trigger')
                        self.trigger_action=trigger['action'];self.trigger_loaded=True
                    if self.trigger_action and m['kind']=='retire':
                        self.faults[self.trigger_action+'_operation']=operation;self.trigger_action=None
                    for action in ('drop_fence','delay_fence'):
                        if action not in self.used and operation is not None and operation==self.faults.get(action+'_operation'):
                            self.used.add(action)
                            if action=='delay_fence':self.delayed.append((now+self.faults['delay_fence_ns'],event))
                            self.record(dict(kind='intentional_drop' if action=='drop_fence' else 'intentional_delay',at_ns=now,port=event['id'],wire_hex=raw.hex()))
                            break
                    else:
                        yield event
                    continue
            yield event

    def send_output(self,port,value):
        self._owner();raw=wire(value);now=self.clock.monotonic_ns()
        try:m=json.loads(raw)
        except (ValueError,TypeError):m={}
        if port=='state' and isinstance(m,dict) and m.get('kind')=='feedback':
            operation=((m.get('authorization') or {}).get('last_fence') or {}).get('request',{}).get('operation_id')
            if 'drop_ack' not in self.used and operation is not None and operation==self.faults.get('drop_ack_operation'):
                self.used.add('drop_ack');self.record(dict(kind='intentional_drop',at_ns=now,port=port,wire_hex=raw.hex()));return
        c=self.split.cpu();self.node.send_output(port,value);self.split.add('dora_send',self.split.cpu()-c);self.split.count('send:'+port)
        self.record(dict(kind='output',at_ns=now,port=port,wire_hex=raw.hex()))


@contextmanager
def observe_runtime(clock,record):
    # Test process only: execute the original authority transition, then observe it.
    from agilex_hunter_node.execution import runtime as module
    original=module.DriverAuthority
    class ObservedAuthority(original):
        def _stop(self,reason):
            previous=self._state;now=clock.monotonic_ns()
            expired=now>=self._health_until
            super()._stop(reason)
            if previous!=self._state:
                record(dict(kind='authority_transition',at_ns=now,previous=previous,current=self._state,reason=reason,
                    mechanism='health_deadline' if reason=='authority_expired' and expired else reason))
        def _late_motion(self,m,now):
            super()._late_motion(m,now)
            issued,until=int(m['issued_at_ns']),int(m['valid_until_ns'])
            record(dict(kind='late_command',at_ns=now,cmd_seq=m['cmd_seq'],task_id=m['task_id'],backend_goal_id=m['backend_goal_id'],
                issued_at_ns=m['issued_at_ns'],valid_until_ns=m['valid_until_ns'],late_ns=now-until,age_ns=now-issued))
    module.DriverAuthority=ObservedAuthority
    try:yield
    finally:module.DriverAuthority=original


class HostClock:
    def __init__(self):self.boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    monotonic_ns=staticmethod(time.monotonic_ns)


def run_fixture(config_path,fault_path,*,node_factory=None,clock=None,record=None):
    config=json.loads(Path(config_path).read_text());faults=json.loads(Path(fault_path).read_text())
    if config['execution']['authority']['simulated'] is not True or config['plant']['simulated'] is not True:raise ValueError('simulation fixture required')
    limit=config.get('trace_limit_bytes',16*1024*1024)
    if type(limit) is not int or not 0<limit<=256*1024*1024:raise ValueError('trace capacity must be 1..256MiB')
    clock=clock or HostClock();stream=None;split=None
    if record is None:
        stream=Path(config['trace_path']).open('x');used=[0];overflow=[False]
        def record(event):
            if overflow[0]:return
            line=json.dumps(event,allow_nan=False)+'\n';used[0]+=len(line.encode())
            if used[0]>limit:
                stream.write('{"kind":"trace_incomplete","reason":"capacity"}\n');stream.flush();overflow[0]=True;return
            stream.write(line);stream.flush()
    try:
        real=node_factory is None
        if node_factory is None:
            from dora import Node
            node_factory=Node
        import numpy as np
        import pyarrow as pa
        trace=os.environ.get('NAV_TEST_TRACE_PATH')
        if trace and real:
            try:split=CpuSplit(Path(trace).parent/'cpu_split.json')
            except OSError:split=None                  # diagnostics never stop the node
        proxy=NodeProxy(node_factory(),faults,record,clock=clock,trigger_path=config.get("fault_trigger"),split=split)
        def transport(c,mapper):
            def truth(value):proxy.send_output('plant_truth',pa.array(np.frombuffer(json.dumps(value,allow_nan=False).encode(),np.uint8)))
            return PlantTransport(c,mapper,config['plant'],truth,record)
        with observe_runtime(clock,record):
            return run_node(config['execution'],node_factory=lambda:proxy,transport_factory=transport,clock=clock)
    finally:
        if stream:stream.close()
        if split:split.close()


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--config',required=True);parser.add_argument('--faults',required=True)
    args=parser.parse_args();raise SystemExit(run_fixture(args.config,args.faults))
