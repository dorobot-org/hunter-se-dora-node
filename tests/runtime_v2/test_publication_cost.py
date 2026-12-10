"""Publication cost and output equivalence for the /2 runtime hot path.

P4A Orin runtime evidence: the chassis node could not keep up with its frozen
input rates, so Dora's fair scheduler starved `cmd_vel` and motion commands
expired in the node queue. These tests pin the per-publication validation
count (deterministic, not a timing budget) and every runtime output for a
scenario that crosses binding, arming, motion, fences and disarm.
"""
from collections import Counter
import copy
import hashlib
import json
import secrets
import uuid
import pytest
from agilex_hunter_node.execution import authority as authority_module
from agilex_hunter_node.execution import runtime as runtime_module
from agilex_hunter_node.execution import wire
from agilex_hunter_node.execution.runtime import ExecutionRuntime
from ..test_execution_runtime import Clock,activate,message
from .plant import PlantTransport
from .test_plant import MS,motion,no_devices,plant_config,runtime_config  # noqa: F401 (autouse fixture)


def imu(seq,t,z=0.):
    return dict(source_id='yaw_motion',source_instance='imu',seq=str(seq),source_timestamp=dict(clock_domain='boot',value_ns=str(t),uncertainty_ns='0'),
                simulated=True,valid=True,frame='imu',angular_velocity_unit='rad/s',angular_velocity=dict(x=0.,y=0.,z=z))


class PerSamplePublication(ExecutionRuntime):
    """19f8103's feedback publication, one per checked sample: the reference the batched publication is compared to."""
    def _publish_measurements(self,now):
        for snapshot in self.collector.drain():
            self._last_measurement=snapshot
            if self.authority.binding is None:continue
            value=self._flatten(snapshot)
            value['sample_seq']=str(runtime_module.uint(self._publication_seq+1))
            self.authority.on_feedback(value,now)
            self._publish_overlay(now,force=True)

    def _publish_overlay(self,now,force=False,due=False):
        if self._last_measurement is None or self.authority.binding is None:return
        value=self._flatten(self._last_measurement)
        if not force and value==self._last_publication:return
        seq=runtime_module.uint(self._publication_seq+1)
        message=runtime_module.validated('DriverFeedback',dict(value,sample_seq=str(seq)))
        self._last_publication=value;self._publication_seq=seq
        self.emitter('state',message)


def build(monkeypatch,cls=ExecutionRuntime):
    monkeypatch.setattr(uuid,'uuid4',lambda:uuid.UUID(int=7))
    monkeypatch.setattr(secrets,'token_hex',lambda n=16:'ab'*n)
    clock=Clock();outputs=[];truth=[];records=[]
    class Detached:
        def close(self):pass
    r=cls(runtime_config(),clock,Detached(),lambda p,v:outputs.append((p,copy.deepcopy(v))))
    plant=PlantTransport(clock,r.mapper,plant_config(),truth.append,records.append);r.transport=plant
    b=activate(r)
    return r,clock,plant,outputs,truth,records,b


def arm(r,clock,b):
    clock.now=1
    request=dict(binding=b,simulated=True,kind='revoke',operation_id='stop',control_epoch='1',stop_revision='0')
    r.on_event('cmd_vel',message(b,'revoke',request=request,fence_seq='1'))
    r.on_event('cmd_vel',message(b,'health',sequence='1',issued_at_ns='1',valid_until_ns=str(1500*MS)))
    r.tick();r.on_event('feedback_imu',imu(1,1))
    clock.now=10*MS
    attempt=dict(binding=b,simulated=True,attempt_id='arm',expected_epoch='1',new_epoch='2',stop_revision='0',reason='test',
                 D_driver=str(500*MS),D_gate=str(750*MS),D_relay=str(1000*MS),D_provider=str(1250*MS))
    r.on_event('arm',message(b,'prepare_arm',attempt=attempt,fence_seq='1'))
    clock.now=50*MS+1;r.tick()
    assert r.authority.authorization()['state']=='armed'


def test_feedback_publication_validates_each_message_once(monkeypatch):
    r,clock,plant,outputs,truth,records,b=build(monkeypatch);arm(r,clock,b)
    calls=Counter();original=authority_module.validated
    def counting(kind,value):
        calls[kind]+=1
        return original(kind,value)
    for module in (runtime_module,authority_module):monkeypatch.setattr(module,'validated',counting)
    checked=Counter();on_feedback=r.authority.on_feedback
    def counted(value,now):
        checked['sample']+=1
        return on_feedback(value,now)
    r.authority.on_feedback=counted
    outputs.clear();clock.now=60*MS
    r.on_event('feedback_imu',imu(2,59*MS))
    assert checked['sample']==1 and not outputs           # checked at once, published with the tick
    clock.now=61*MS;r.tick()
    published=[v for p,v in outputs if p=='state' and v['kind']=='feedback']
    assert len(published)==1
    # One authority input check per sample plus one publication check per message.
    assert calls['DriverFeedback']==checked['sample']+len(published),calls
    assert calls['Authorization']==0,calls
    r.close()


def scenario(monkeypatch,cls):
    r,clock,plant,outputs,truth,records,b=build(monkeypatch,cls);arm(r,clock,b)
    seq=1
    for t in range(51,301):
        clock.now=t*MS
        if t==51:r.on_event('cmd_vel',motion(b))
        if t==61:r.on_event('cmd_vel',message(b,'idle_zero'))
        if t==121:r.on_event('cmd_vel',dict(motion(b,.1,.04,seq=2),issued_at_ns=str(121*MS),valid_until_ns=str(321*MS)))
        if t==201:r.on_event('cmd_vel',message(b,'health',sequence='2',issued_at_ns=str(201*MS),valid_until_ns=str(1600*MS)))
        if t==251:
            request=dict(binding=b,simulated=True,kind='revoke',operation_id='late-stop',control_epoch='2',stop_revision='0')
            r.on_event('cmd_vel',message(b,'revoke',request=request,fence_seq='2'))
        if t%20==5:seq+=1;r.on_event('feedback_imu',imu(seq,t*MS-1,z=.01))
        if t%10==0:r.tick()
    clock.now=1700*MS;r.tick()                      # health deadline: authority-only change
    clock.now=1710*MS;r.on_event('cmd_vel',b'{"kind":')  # malformed input path
    r.close()
    assert r.authority.authorization()['state']=='disarmed'
    assert any(p=='state' and v.get('armed') for p,v in outputs)
    assert any(e['kind']=='send' and e['permit']['kind']=='motion' for e in records)
    evidence=json.dumps(dict(outputs=outputs,truth=truth,records=records),sort_keys=True,separators=(',',':'),allow_nan=False)
    return outputs,truth,records,(len(outputs),hashlib.sha256(evidence.encode()).hexdigest())


def feedback_parts(outputs):
    feedback=[v for p,v in outputs if p=='state' and v.get('kind')=='feedback']
    return feedback,[(p,v) for p,v in outputs if not (p=='state' and v.get('kind')=='feedback')]


def test_runtime_outputs_are_unchanged_across_arm_motion_fence_and_disarm(monkeypatch):
    # The reference is 19f8103's per-sample publication, characterized there before the single-validation change.
    old_outputs,old_truth,old_records,old=scenario(monkeypatch,PerSamplePublication)
    assert old==(40,'a9f3a2a985a8719b70647c232943813b801fa8d6f240e6c891af45a7f4518c4e')
    outputs,truth,records,new=scenario(monkeypatch,ExecutionRuntime)
    # Batched publication (user decision 2026-12-05) changes only which feedback states are published: the authority
    # saw the same samples (same CAN sends, same plant) and every other output is the same.
    assert (truth,records)==(old_truth,old_records)
    (old_feedback,old_rest),(batched,rest)=feedback_parts(old_outputs),feedback_parts(outputs)
    assert rest==old_rest
    strip=lambda m:{k:v for k,v in m.items() if k!='sample_seq'}
    remaining=iter([strip(m) for m in old_feedback])
    assert all(strip(m) in remaining for m in batched)                  # a subsequence of the per-sample states
    assert [int(m['sample_seq']) for m in batched]==list(range(1,len(batched)+1))
    for role in ('system','linear_motion','yaw_motion'):                 # no source sample hidden from the gate
        assert {m['sources'][role]['seq'] for m in batched}=={m['sources'][role]['seq'] for m in old_feedback},role
    assert len(batched)<len(old_feedback)
    assert new==(35,'7fde6a5b56197e7751a4fb345e512ebc4df7dc99736eafba969011fb5902d286')


def reference_validated(kind,value):
    return json.loads(wire.encode_message(kind,value))


def outcome(f,kind,value):
    try:return ('ok',f(kind,copy.deepcopy(value)))
    except Exception as error:return ('error',type(error),str(error))


def corpus(monkeypatch):
    r,clock,plant,outputs,truth,records,b=build(monkeypatch);arm(r,clock,b)
    clock.now=60*MS;r.on_event('feedback_imu',imu(2,59*MS))
    feedback=[v for p,v in outputs if p=='state' and v['kind']=='feedback'][-1]
    assert feedback['armed'] and feedback['valid']
    command=motion(b)
    def mutate(value,path,new):
        value=copy.deepcopy(value);target=value
        for key in path[:-1]:target=target[key]
        if new is KeyError:del target[path[-1]]
        else:target[path[-1]]=new
        return value
    cases=[('DriverFeedback',feedback),('DriverCommand',command),('DriverCommand',message(b,'idle_zero'))]
    for path,new in [(('armed',),not feedback['armed']),(('sample_seq',),'01'),(('sample_seq',),7),(('linear_speed_m_s',),float('nan')),
                     (('reason',),'\ud800'),(('extra',),1),(('valid',),KeyError),(('sources',),[]),(('authorization','state'),'maybe'),
                     (('sources','system','source_timestamp','value_ns'),str(2**64)),(('reason',),'x'*70000),(('sources',),(1,2))]:
        cases.append(('DriverFeedback',mutate(feedback,path,new)))
    for path,new in [(('vx',),True),(('cmd_seq',),'-1'),(('binding','robot_id'),'bad id'),(('kind',),'teleport'),(('valid_until_ns',),'1')]:
        cases.append(('DriverCommand',mutate(command,path,new)))
    nested=copy.deepcopy(feedback);deep=nested['sources']
    for _ in range(70):deep['n']={};deep=deep['n']
    cases.append(('DriverFeedback',nested))
    r.close();return cases


def test_validated_is_the_reference_codec_result_for_valid_and_invalid_messages(monkeypatch):
    cases=corpus(monkeypatch)
    assert sum(outcome(reference_validated,k,v)[0]=='ok' for k,v in cases)==3 and len(cases)>20
    for kind,value in cases:
        assert outcome(authority_module.validated,kind,value)==outcome(reference_validated,kind,value),(kind,value.get('kind'))


def test_validated_walks_the_value_once_and_never_reparses_its_own_bytes(monkeypatch):
    # Orin P4A diagnostics 7-9: the chassis process still ran its frozen 100 Hz
    # plant tick at 60-66 Hz. Each DriverFeedback validation walked the value twice
    # and parsed its own canonical bytes twice; the checks stay, the repeats go.
    feedback=next(v for k,v in corpus(monkeypatch) if k=='DriverFeedback')
    # P4B shakedown 6: the walk is compiled_schema.tree (wire._tree's checks with exact-type fast paths).
    from agilex_hunter_node.execution import compiled_schema
    walks=Counter();original_tree,original_loads,original_walk=wire._tree,wire.strict_loads,compiled_schema.tree
    def tree(value,depth=0):
        if depth==0:walks['tree']+=1
        return original_tree(value,depth)
    def walk(value,depth=0):
        if depth==0:walks['walk']+=1
        return original_walk(value,depth)
    def strict(raw):walks['strict_loads']+=1;return original_loads(raw)
    monkeypatch.setattr(wire,'_tree',tree);monkeypatch.setattr(wire,'strict_loads',strict);monkeypatch.setattr(compiled_schema,'tree',walk)
    authority_module.validated('DriverFeedback',feedback)
    assert walks==Counter(walk=1),walks


def test_feedback_hot_path_copies_without_generic_deepcopy(monkeypatch):
    # Orin P4A diagnostics 7-9: copy.deepcopy was ~21% of chassis CPU on the frozen-rate
    # loop. JSON trees are copied by a plain tree copy; outputs stay byte-identical (above).
    from agilex_hunter_node.execution import feedback as feedback_module
    r,clock,plant,outputs,truth,records,b=build(monkeypatch);arm(r,clock,b)
    calls=Counter();original=copy.deepcopy
    def counting(value,memo=None):
        calls['deepcopy']+=1
        return original(value,memo)
    for module in (runtime_module,authority_module,feedback_module):
        if hasattr(module,'deepcopy'):monkeypatch.setattr(module,'deepcopy',counting)
    outputs.clear()
    for t in range(60,120):
        clock.now=t*MS
        if t%5==0:r.on_event('feedback_imu',imu(t,t*MS-1))
        if t%10==0:r.tick()
    assert [v for p,v in outputs if p=='state' and v['kind']=='feedback']
    assert calls==Counter(),calls
    r.close()


def test_tree_copy_equals_deepcopy_and_shares_nothing():
    from agilex_hunter_node.execution.tree import tree_copy
    value=dict(a=[1,2.5,dict(b=None,c=True)],d='x',e={},f=[])
    out=tree_copy(value)
    assert out==copy.deepcopy(value) and list(out)==list(value)
    out['a'][2]['b']=1;out['e']['z']=0
    assert value==dict(a=[1,2.5,dict(b=None,c=True)],d='x',e={},f=[])


def test_each_emit_builds_its_snapshot_once_unless_a_reset_intervenes(monkeypatch):
    from agilex_hunter_node.execution.feedback import FeedbackCollector
    r,clock,plant,outputs,truth,records,b=build(monkeypatch);arm(r,clock,b)
    calls=Counter();snap,emit=FeedbackCollector._snapshot,FeedbackCollector._emit
    def counting_snapshot(self):calls['snapshot']+=1;return snap(self)
    def counting_emit(self,**k):calls['emit']+=1;return emit(self,**k)
    monkeypatch.setattr(FeedbackCollector,'_snapshot',counting_snapshot);monkeypatch.setattr(FeedbackCollector,'_emit',counting_emit)
    for t in range(60,120):
        clock.now=t*MS
        if t%5==0:r.on_event('feedback_imu',imu(t,t*MS-1))
        if t%10==0:r.tick()
    assert calls['emit'] and calls['snapshot']==calls['emit'],calls
    r.close()


# P4B shakedown 6 (user decision 2026-12-05): with the regular 100 Hz simulated IMU the chassis process ran at 106% of a
# core; two DriverFeedback validations were ~2/3 of each feedback_imu. The schema is compiled once into the same checks.
VECTORS=json.loads((__import__('pathlib').Path(__file__).parents[1]/'fixtures'/'execution_v2.json').read_text())


def vector_values():
    for v in VECTORS:
        try:yield v['kind'],wire.strict_loads(v['raw'])
        except ValueError:pass                      # duplicate keys / non-finite: not representable as a value


def mutations(value):
    """Every field deleted, one extra field, and each leaf replaced by values of other JSON types and shapes."""
    if isinstance(value,dict):
        yield dict(value,zz_extra=1)
        for k in value:
            yield {a:b for a,b in value.items() if a!=k}
            for m in mutations(value[k]):yield dict(value,**{k:m})
    elif isinstance(value,list):
        for i,item in enumerate(value):
            for m in mutations(item):yield value[:i]+[m]+value[i+1:]
    else:
        for other in (None,True,False,0,1,-1,1.5,'','0','01','x y','a'*129,'f'*64,str(2**64),[],{}):
            if not (type(other) is type(value) and other==value):yield other


def test_validated_matches_the_codec_on_every_normative_vector():
    cases=list(vector_values())
    assert len(cases)>=60 and {k for k,_ in cases}>={'DriverFeedback','DriverCommand','HealthPulse','FenceContext','StopEnvelope'}
    for kind,value in cases:
        assert outcome(authority_module.validated,kind,value)==outcome(reference_validated,kind,value),kind


def test_validated_matches_the_codec_on_mutations_of_every_field():
    n=0
    for v in VECTORS:
        if not v['valid']:continue
        kind,value=v['kind'],wire.strict_loads(v['raw'])
        for m in mutations(value):
            n+=1;assert outcome(authority_module.validated,kind,m)==outcome(reference_validated,kind,m),(kind,m)
    assert n>5000,n


def test_validated_does_not_interpret_the_schema_per_message(monkeypatch):
    cases=[(k,v) for k,v in corpus(monkeypatch) if outcome(reference_validated,k,v)[0]=='ok']
    want=[reference_validated(k,v) for k,v in cases]
    def interpreter(rule,value):raise AssertionError('per-message schema interpretation')
    monkeypatch.setattr(wire,'_validate',interpreter)
    assert [authority_module.validated(k,v) for k,v in cases]==want


def tricky_values():
    import enum
    class S(str):pass
    class D(dict):pass
    class L(list):pass
    class I(enum.IntEnum):A=1
    deep=leaf=[];
    for _ in range(63):leaf.append([]);leaf=leaf[0]
    deep64=dict(k=deep)                                    # 64 levels: allowed
    deep65=[deep64];deep_key={};node=deep_key
    for _ in range(64):node['k']={};node=node['k']
    yield from [None,True,False,0,-1,1.5,float('nan'),float('inf'),-float('inf'),'x','\ud800',S('s'),S('\ud800'),D(a=1),L([1]),I.A,(1,),b'x',
                {1:2},{S('k'):1},{'k':'\ud800'},{'\ud800':1},{'a':[1,{'b':float('nan')}]},{'a':(1,)},[None,True,{'x':[1.5,'y']}],
                deep64,deep65,deep_key,{'a':D(b=L([S('c'),I.A]))},{'k':float('nan'),1:2},[float('inf'),'\ud800'],10**400,{'a':10**400}]


def test_compiled_tree_walk_matches_the_codec_walk():
    from agilex_hunter_node.execution import compiled_schema
    def run(f,value):
        try:f(value);return ('ok',)
        except Exception as error:return ('error',type(error),str(error))
    for value in tricky_values():
        assert run(compiled_schema.tree,value)==run(wire._tree,value),repr(value)[:80]
    for kind,value in vector_values():
        assert run(compiled_schema.tree,value)==run(wire._tree,value),kind
