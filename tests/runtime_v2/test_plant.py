import copy
import json
import math
import pytest
from agilex_hunter_node.execution.runtime import ExecutionRuntime
from agilex_hunter_node.client import agilex_v2 as ag
from ..test_execution_runtime import config,Clock,activate,message
from .plant import PlantTransport

MS=1_000_000


def plant_config():
    return dict(run_id='plant-test',simulated=True,wheelbase=.55,track_width=.52,pose=dict(x=0.,y=0.,yaw=0.),battery_v=24.,
                system_period_ns=50*MS,linear_period_ns=20*MS,truth_period_ns=10*MS,tick_timeout_ns=500*MS,substep_ns=10*MS,realtime_offset_ns=1000)


def runtime_config():
    cfg=config()
    cfg['authority'].update(wheelbase=.55,track_width=.52,max_v=.3,max_reverse=.2,max_angular=.14720142987523394,max_steering_angle=.26359,max_inner_steer=.3,
                            nonce_ttl_ns=1000*MS,command_max_age_ns=200*MS,send_guard_ns=2*MS,health_max_ttl_ns=1500*MS,feedback_max_age_ns=500*MS)
    for role in cfg['feedback']['sources'].values():role.update(max_age_ns=500*MS,max_gap_ns=150*MS)
    cfg['clock']['max_segments']=128
    return cfg


@pytest.fixture(autouse=True)
def no_devices(monkeypatch):
    import socket
    from agilex_hunter_node.client import can_bus
    def forbidden(*a,**k):raise AssertionError('device or socket used')
    monkeypatch.setattr(socket,'socket',forbidden);monkeypatch.setattr(can_bus,'open_can',forbidden)


def armed_runtime(options=None):
    clock=Clock();events=[];truth=[];records=[]
    class Detached:
        def close(self):pass
    r=ExecutionRuntime(runtime_config(),clock,Detached(),lambda p,v:events.append((p,copy.deepcopy(v))))
    plant=PlantTransport(clock,r.mapper,dict(plant_config(),**(options or {})),truth.append,records.append);r.transport=plant
    b=activate(r);clock.now=1
    request=dict(binding=b,simulated=True,kind='revoke',operation_id='stop',control_epoch='1',stop_revision='0')
    r.on_event('cmd_vel',message(b,'revoke',request=request,fence_seq='1'))
    r.on_event('cmd_vel',message(b,'health',sequence='1',issued_at_ns='1',valid_until_ns=str(1500*MS)))
    r.tick()
    r.on_event('feedback_imu',dict(source_id='yaw_motion',source_instance='imu',seq='1',source_timestamp=dict(clock_domain='boot',value_ns='1',uncertainty_ns='0'),simulated=True,valid=True,frame='imu',angular_velocity_unit='rad/s',angular_velocity=dict(x=0.,y=0.,z=0.)))
    clock.now=10*MS
    attempt=dict(binding=b,simulated=True,attempt_id='arm',expected_epoch='1',new_epoch='2',stop_revision='0',reason='test',D_driver=str(500*MS),D_gate=str(750*MS),D_relay=str(1000*MS),D_provider=str(1250*MS))
    r.on_event('arm',message(b,'prepare_arm',attempt=attempt,fence_seq='1'))
    assert r.authority.authorization()['state']=='arming'
    clock.now=50*MS+1;r.tick()
    assert r.authority.authorization()['state']=='armed'
    return r,clock,plant,truth,records,b


def motion(b,v=.15,w=.07,seq=1):
    return message(b,'motion',control_epoch='2',task_id='task',backend_goal_id='goal',fence_seq='1',cmd_seq=str(seq),issued_at_ns=str(51*MS),valid_until_ns=str(251*MS),hard_deadline_ns=str(1000*MS),gate_lease_ns=str(500*MS),vx=v,wz=w)


def test_only_successful_send_moves_plant():
    r,c,p,truth,records,b=armed_runtime();c.now=51*MS
    r.authority.on_command(motion(b),c.now);frame=r.authority.next_send(c.now)
    c.now=61*MS;p.recv();assert p.pose['x']==0
    assert r.send_candidate(frame)
    c.now=71*MS;r.tick()
    assert p.pose['x']==pytest.approx(.0015,abs=1e-8)
    assert p.pose['yaw']==pytest.approx(.0007,abs=3e-6)
    sends=[e for e in records if e['kind']=='send' and e['permit']['kind']=='motion']
    assert len(sends)==1 and sends[0]['at_ns']==61*MS
    assert sends[0]['permit']['message']['valid_until_ns']==str(251*MS)
    r.close()


@pytest.mark.parametrize('v,w,x,yaw',[(.15,.07,.0015,.0007),(-.1,-.045,-.001,-.00045)])
def test_inner_angle_round_trip_and_reverse(v,w,x,yaw):
    r,c,p,truth,records,b=armed_runtime();c.now=51*MS;r.on_event('cmd_vel',motion(b,v,w))
    c.now=61*MS;r.tick()
    assert p.pose['x']==pytest.approx(x,abs=1e-8)
    assert p.pose['yaw']==pytest.approx(yaw,abs=3e-6)
    assert truth[-1]['simulated'] is True and truth[-1]['source_timestamp']['clock_domain']=='boot'
    assert truth[-1]['yaw_rate']==pytest.approx(w,abs=.0003)
    r.close()


def test_independent_linear_clipping_is_rejected_by_real_authority():
    r,c,p,truth,records,b=armed_runtime();c.now=51*MS;r.on_event('cmd_vel',motion(b,.15,.14))
    assert r.authority.authorization()['state']=='disarmed'
    assert not any(e['kind']=='send' and e['permit']['kind']=='motion' for e in records)
    r.close()


def test_idle_does_not_renew_permit():
    r,c,p,truth,records,b=armed_runtime();c.now=51*MS;r.on_event('cmd_vel',motion(b))
    c.now=61*MS;r.on_event('cmd_vel',message(b,'idle_zero'));position=copy.deepcopy(p.pose)
    c.now=71*MS;r.tick();assert p.pose==position
    assert len([e for e in records if e['kind']=='send' and e['permit']['kind']=='motion'])==1
    c.now=1500*MS;r.tick();assert r.authority.authorization()['state']=='disarmed'
    r.close()


def test_tick_gap_invalidates_without_extrapolating_forever():
    r,c,p,truth,records,b=armed_runtime();c.now=51*MS;r.on_event('cmd_vel',motion(b))
    position=copy.deepcopy(p.pose);c.now=600*MS;p.recv()
    assert p.pose==position and truth[-1]['valid'] is False
    c.now=610*MS;p.recv();assert truth[-1]['valid'] is False and p.pose==position
    r.close()


def test_resume_rejects_expired_queued_frame():
    r,c,p,truth,records,b=armed_runtime();c.now=51*MS
    r.authority.on_command(motion(b),c.now);frame=r.authority.next_send(c.now)
    c.now=252*MS;assert not r.send_candidate(frame)
    p.recv();assert p.pose['x']==0 and not any(e['kind']=='send' and e['permit']['kind']=='motion' for e in records)
    r.close()


def test_feedback_roles_have_independent_actual_sample_rates():
    r,c,p,truth,records,b=armed_runtime();records.clear()
    for t in range(60,111,10):c.now=t*MS;r.tick()
    samples=[e for e in records if e['kind']=='sample']
    system=[e for e in samples if e['role']=='system'];linear=[e for e in samples if e['role']=='linear_motion']
    assert len(system)==1 and len(linear)==2
    assert all(b['at_ns']>a['at_ns'] for a,b in zip(linear,linear[1:]))
    assert all(t['seq']==str(i+1) for i,t in enumerate(truth))
    r.close()


def test_final_heading_disturbance_changes_truth_once():
    r,c,p,truth,records,b=armed_runtime()
    p.cfg['heading_disturbance']=dict(goal=[0.,0.],within_m=.1,yaw_delta=.04)
    c.now+=10*MS;p.recv();assert truth[-1]['pose']['yaw']==pytest.approx(.04)
    c.now+=10*MS;p.recv();assert truth[-1]['pose']['yaw']==pytest.approx(.04)
    assert len([e for e in records if e['kind']=='plant_disturbance'])==1


def test_advancing_clock_samples_are_validated_after_acquisition():
    r,c,p,truth,records,b=armed_runtime();c.now=110*MS
    def advance():c.now+=1;return c.now
    c.monotonic_ns=advance
    r.tick()
    assert r._last_measurement['valid'],r._last_measurement


def test_first_acquisition_after_valid_handshake_does_not_count_as_tick_gap():
    from agilex_hunter_node.execution.socketcan_time import TimestampMapper
    clock=Clock();mapper=TimestampMapper('boot',latency_bound_ns=0,max_bracket_ns=1000,max_segments=128)
    plant=PlantTransport(clock,mapper,plant_config(),lambda v:None,lambda e:None)
    clock.now=600*MS;assert plant.recv() and plant.valid
    clock.now+=501*MS;assert plant.recv()==[] and not plant.valid


def test_send_check_to_transport_gap_cannot_carry_motion_past_its_permit():
    # Orin P4A diagnostic 3 (cmd_seq 57): the driver checked the permit, then the
    # transport stamped the frame 20 us after valid_until. The send guard makes the
    # pre-send check require more permit than the check-to-write gap.
    r,c,p,truth,records,b=armed_runtime();c.now=51*MS
    late=message(b,'motion',control_epoch='2',task_id='task',backend_goal_id='goal',fence_seq='1',cmd_seq='1',issued_at_ns=str(51*MS),
                 valid_until_ns=str(51*MS+30_000),hard_deadline_ns=str(1000*MS),gate_lease_ns=str(500*MS),vx=.15,wz=.07)
    r.authority.on_command(late,c.now);c.now=51*MS+10_000
    original=p.send
    def gap(frame):c.now+=20_000;return original(frame)
    p.send=gap
    frame=r.authority.next_send(c.now)
    if frame is not None:r.send_candidate(frame)
    sends=[e for e in records if e['kind']=='send' and e['permit']['kind']=='motion']
    assert all(e['at_ns']<int(e['permit']['message']['valid_until_ns']) for e in sends) and not sends


# P4B plant options (design §19.5): bounded acceleration and a rate-limited heading pulse; P4A defaults unchanged.
ACCEL=dict(accel_limits=dict(linear_m_s2=.5,yaw_rate_rad_s2=.5))
PULSE=dict(goal=[0.,0.],within_m=.1,yaw_delta=.04,duration_ns=800*MS)


def drive(p,c,until_ns,step=10*MS):
    while c.now<until_ns:c.now+=step;p.recv()


def test_linear_step_is_rate_limited():
    r,c,p,truth,records,b=armed_runtime(ACCEL);c.now=51*MS
    r.authority.on_command(motion(b,v=.15,w=0.),c.now);frame=r.authority.next_send(c.now)
    c.now=61*MS;assert r.send_candidate(frame)
    drive(p,c,61*MS+150*MS)
    assert p.v==pytest.approx(.075,abs=1e-9)
    drive(p,c,61*MS+310*MS)
    assert p.v==pytest.approx(.15,abs=1e-12)
    rates=[(b2['v']-b1['v'])/((int(b2['source_timestamp']['value_ns'])-int(b1['source_timestamp']['value_ns']))*1e-9) for b1,b2 in zip(truth,truth[1:])]
    assert max(abs(x) for x in rates)<=.5+1e-9
    r.close()


def test_truth_accel_matches_velocity_change():
    r,c,p,truth,records,b=armed_runtime(ACCEL);c.now=51*MS
    r.authority.on_command(motion(b,v=.15,w=.07),c.now);frame=r.authority.next_send(c.now)
    c.now=61*MS;assert r.send_candidate(frame)
    drive(p,c,61*MS+400*MS)
    moving=[t for t in truth if t['v']]
    assert len(moving)>20
    for t1,t2 in zip(truth,truth[1:]):
        dt=(int(t2['source_timestamp']['value_ns'])-int(t1['source_timestamp']['value_ns']))*1e-9
        assert t2['accel']['linear_m_s2']==pytest.approx((t2['v']-t1['v'])/dt,abs=1e-9)
        assert t2['accel']['yaw_rad_s2']==pytest.approx((t2['yaw_rate']-t1['yaw_rate'])/dt,abs=1e-9)
        assert abs(t2['accel']['yaw_rad_s2'])<=.5+1e-9
    r.close()


def test_heading_pulse_integrates_to_yaw_delta():
    r,c,p,truth,records,b=armed_runtime(dict(ACCEL,heading_pulse=PULSE))
    frames=[];start=c.now
    while c.now<start+1000*MS:c.now+=10*MS;frames+=p.recv()
    assert p.pose['yaw']==pytest.approx(.04,abs=1e-9)
    assert max(t['yaw_rate'] for t in truth)==pytest.approx(.1,abs=2e-3)
    assert max(abs(t['accel']['yaw_rad_s2']) for t in truth)<=.5
    # wheel odometry (the motion-state frame) does not see the disturbance; the IMU truth does
    assert all(ag.decode_motion_state(f.data)['w']==0 for f in frames if f.can_id==ag.MOTION_STATE_ID)
    assert [e['kind'] for e in records].count('plant_disturbance')==1
    r.close()


def test_defaults_unchanged_without_options():
    r,c,p,truth,records,b=armed_runtime();c.now=51*MS
    r.authority.on_command(motion(b,v=.15,w=0.),c.now);frame=r.authority.next_send(c.now)
    c.now=61*MS;assert r.send_candidate(frame)
    assert p.v==.15
    c.now+=10*MS;p.recv()
    assert 'accel' not in truth[-1]
    r.close()


@pytest.mark.parametrize('options',[
    dict(ACCEL,heading_pulse=dict(PULSE,duration_ns=400*MS)),          # 2*pi*.04/.4^2 = 1.57 rad/s^2 > .5
    dict(heading_pulse=PULSE),                                            # a pulse needs the acceleration bound
    dict(ACCEL,heading_pulse=PULSE,heading_disturbance=dict(goal=[0.,0.],within_m=.1,yaw_delta=.04)),
    dict(accel_limits=dict(linear_m_s2=0.,yaw_rate_rad_s2=.5)),
])
def test_invalid_plant_options_are_refused(options):
    with pytest.raises(ValueError):
        PlantTransport(Clock(),None,dict(plant_config(),**options),lambda t:None,lambda r:None)
