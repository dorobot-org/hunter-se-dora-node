import json
from pathlib import Path
import sys
import types
import pytest
from ..test_execution_runtime import Clock,digest
from .test_plant import runtime_config,plant_config,no_devices
from .node import NodeProxy,run_fixture


class Raw(bytes):dtype='uint8'
class Value:
    def __init__(self,wire):self.wire=Raw(wire)
    def to_numpy(self,zero_copy_only=False):return self.wire


def test_shared_node_and_fence_drop_preserve_bytes():
    clock=Clock();records=[];sent=[]
    fence=b'{"kind":"revoke", "request":{"operation_id":"drop"}}'
    old=b'{"kind":"revoke", "request":{"operation_id":"delay"},"original":7}'
    class Node:
        def __iter__(self):
            yield dict(type='INPUT',id='cmd_vel',value=Value(fence))
            yield dict(type='INPUT',id='cmd_vel',value=Value(old))
            clock.now=20
            yield dict(type='INPUT',id='tick')
        def send_output(self,port,value):sent.append((port,value))
    proxy=NodeProxy(Node(),dict(drop_fence_operation='drop',delay_fence_operation='delay',delay_fence_ns=10,drop_ack_operation='ack'),records.append,clock=clock)
    events=list(proxy)
    assert len(events)==2 and events[0]['value'].wire==old and events[1]['id']=='tick'
    ack=Value(b'{"kind":"feedback","authorization":{"last_fence":{"request":{"operation_id":"ack"}}}}')
    proxy.send_output('state',ack);proxy.send_output('state',ack)
    assert sent==[('state',ack)]
    assert sum(e['kind']=='intentional_drop' for e in records)==2


def test_fixture_shares_one_node_with_truth_emitter(tmp_path,monkeypatch):
    from collections import deque
    cfg=runtime_config();local=cfg['source_binding'];clock=Clock();output=[];count=[]
    base=dict(protocol='source.binding/v1',graph_id='nav',boot_id='boot',manifest_sha256=digest(local['manifest']),challenge_id='challenge')
    events=deque([dict(type='INPUT',id='source_control',value=Value(json.dumps(dict(base,kind='challenge',deadline_ns='1000')).encode()))])
    class Node:
        def __init__(self):count.append(True)
        def __iter__(self):
            while events:
                e=events.popleft()
                if e['type']=='INPUT' and e['id']=='tick':clock.now+=10_000_000
                yield e
        def send_output(self,port,value):
            wire=bytes(value);m=json.loads(wire);output.append((port,m))
            if port=='source_reply':
                if m['kind']=='hello':
                    roster=dict(chassis=m['source_instance'],system=m['source_instance'],linear_motion=m['source_instance'],nav='nav',gate='gate',yaw_motion='imu')
                    response=dict(base,kind='install',roster=roster,roster_sha256=digest(roster))
                elif m['kind']=='installed':response=dict(base,kind='activate',roster_sha256=m['roster_sha256'])
                else:
                    events.append(dict(type='INPUT',id='tick'));events.append(dict(type='STOP'));return
                events.append(dict(type='INPUT',id='source_control',value=Value(json.dumps(response).encode())))
    monkeypatch.setitem(sys.modules,'numpy',types.SimpleNamespace(frombuffer=lambda b,dtype:b,uint8='uint8'))
    monkeypatch.setitem(sys.modules,'pyarrow',types.SimpleNamespace(array=lambda b:b))
    path=tmp_path/'fixture.json';path.write_text(json.dumps(dict(execution=cfg,plant=plant_config())))
    fault=tmp_path/'fault.json';fault.write_text('{}')
    assert run_fixture(path,fault,node_factory=Node,clock=clock,record=lambda e:None)==0
    assert count==[True] and any(p=='plant_truth' and m['simulated'] for p,m in output)
    assert not any(p=='state' and m.get('armed') for p,m in output)


def test_file_trigger_drops_next_retire_only(tmp_path):
    trigger=tmp_path/'fault.trigger';trigger.write_text(json.dumps(dict(action='drop_fence')))
    clock=Clock();records=[]
    initial=Value(b'{"kind":"revoke","request":{"operation_id":"startup"}}')
    retirement=Value(b'{"kind":"retire","request":{"operation_id":"task-stop"}}')
    events=[dict(type='INPUT',id='cmd_vel',value=v) for v in (initial,retirement,retirement)]
    proxy=NodeProxy(iter(events),{},records.append,clock=clock,trigger_path=trigger)
    assert [e['value'] for e in proxy]==[initial,retirement]
    drops=[e for e in records if e['kind']=='intentional_drop']
    assert len(drops)==1 and bytes.fromhex(drops[0]['wire_hex'])==retirement.wire


def test_runtime_observer_records_actual_authority_expiry_and_restores_class():
    from .node import observe_runtime
    from agilex_hunter_node.execution import runtime as module
    original=module.DriverAuthority;clock=Clock();records=[]
    with observe_runtime(clock,records.append):
        assert issubclass(module.DriverAuthority,original)
        cfg=runtime_config()['authority'];cfg['boot_id']='boot'
        authority=module.DriverAuthority(cfg,'instance',clock.monotonic_ns)
        authority._state='armed';clock.now=2
        authority.tick(clock.now)
        assert authority.authorization()['state']=='disarmed'
    assert module.DriverAuthority is original
    assert any(e.get('mechanism')=='health_deadline' for e in records)


def test_trace_capacity_is_explicit_and_bounded(tmp_path):
    cfg=dict(execution=runtime_config(),plant=plant_config(),trace_path=str(tmp_path/'trace'),trace_limit_bytes=0)
    path=tmp_path/'config.json';path.write_text(json.dumps(cfg));fault=tmp_path/'fault.json';fault.write_text('{}')
    with pytest.raises(ValueError,match='trace capacity'):
        run_fixture(path,fault,node_factory=lambda:pytest.fail('must reject before node'),clock=Clock())


def test_runtime_observer_records_late_motion_after_the_real_handling():
    # Late motion only stops output (user decision 2026-12-04); P4A evidence must
    # still show each one, with its lateness, so the rate is visible per attempt.
    from .node import observe_runtime
    from agilex_hunter_node.execution import runtime as module
    clock=Clock();records=[];m=dict(cmd_seq='7',task_id='t',backend_goal_id='g',issued_at_ns='10',valid_until_ns='40')
    with observe_runtime(clock,records.append):
        cfg=runtime_config()['authority'];cfg['boot_id']='boot'
        authority=module.DriverAuthority(cfg,'instance',clock.monotonic_ns)
        authority._active=dict(m);authority._late_motion(m,55)
        assert authority._active is None
    (event,)=[e for e in records if e['kind']=='late_command']
    assert event==dict(kind='late_command',at_ns=55,cmd_seq='7',task_id='t',backend_goal_id='g',issued_at_ns='10',valid_until_ns='40',late_ns=15,age_ns=45)


def test_cpu_split_attributes_the_thread_cpu_once_per_second(tmp_path):
    # P4B shakedown 6 diagnostics: the chassis thread runs near a full core; split its CPU by activity. Test-only file
    # cpu_split.json (trace evidence reads *.jsonl only).
    from .node import CpuSplit
    wall=[0];cpu=[0]
    def spend(ns):cpu[0]+=ns
    path=tmp_path/'cpu_split.json'
    split=CpuSplit(path,clock=lambda:wall[0],cpu=lambda:cpu[0])
    records=[]
    class Node:
        def __iter__(self):
            for i,port in enumerate(('feedback_imu','tick','feedback_imu')):
                spend(10)                                   # Dora receive
                wall[0]=(i+1)*600_000_000
                yield dict(type='INPUT',id=port,value=Value(b'{}'))
        def send_output(self,port,value):spend(7)
    def record(event):spend(3);records.append(event)
    proxy=NodeProxy(Node(),{},record,clock=types.SimpleNamespace(monotonic_ns=lambda:wall[0]),split=split)
    for event in proxy:
        spend(100 if event['id']=='tick' else 40)          # the runtime's handling
        proxy.send_output('state',Value(b'{}'))
    split.close()
    # one full window (events 1-2, flushed after the tick's handling); the partial last window is not written
    (line,)=[json.loads(l) for l in path.read_text().splitlines()]
    assert line['kind']=='cpu_split' and line['wall_ns']==1_200_000_000
    c=line['cpu_ns']
    assert (c['dora_recv'],c['dora_send'],c['handle:feedback_imu'],c['handle:tick'],c['other'])==(20,14,40,100,0)
    assert c['record']==3*3 and line['thread_cpu_ns']==sum(c.values())==183  # receive(imu) + output x2
    assert line['events']=={'feedback_imu':1,'tick':1,'send:state':2}
