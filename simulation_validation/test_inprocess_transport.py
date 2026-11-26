"""Process-local transport tests with real ROS serialization, no physics claims."""
import pytest
import threading

from simulation_validation.inprocess_transport import InProcessTransport
from simulation_validation.transport import UnavailableBoundary


@pytest.fixture
def bus():
    value=InProcessTransport({'/sensor/rate':5},1_000_000_000).install()
    try:yield value
    finally:value.close()


def test_queued_source_stamp_and_payload_do_not_refresh(bus):
    from sensor_msgs.msg import JointState
    seen=[]
    with bus.node('/sensor'):
        pub=bus.rospy.Publisher('/joints',JointState)
    with bus.node('/consumer'):
        bus.rospy.Subscriber('/joints',JointState,
            lambda message:seen.append((message,bus.rospy.get_name())))
    message=JointState();message.header.stamp=bus.rospy.Time(1,12)
    message.position=[.3];pub.publish(message);message.position[0]=999.
    bus.advance(1_500_000_000,run_timers=False);bus.drain()
    assert seen[0][0].header.stamp.to_nsec()==1_000_000_012
    assert seen[0][0].position==(.3,)
    assert seen[0][0]._connection_header['callerid']=='/sensor'
    assert seen[0][1]=='/consumer'


def test_absent_service_fails_without_manufactured_success(bus):
    from std_srvs.srv import Trigger
    with pytest.raises(bus.rospy.ROSException):
        bus.rospy.ServiceProxy('/missing',Trigger)()
    assert bus.calls[-1]['registered'] is False


def test_remapping_calls_only_original_registered_callback(bus):
    from std_srvs.srv import Trigger,TriggerResponse
    seen=[]
    with bus.node('/task',{'/start':'/internal_start'}):
        bus.rospy.Service('/start',Trigger,
            lambda request:(seen.append(bus.rospy.get_name()) or TriggerResponse(False,'gate refused')))
    with bus.node('/router'):
        result=bus.rospy.ServiceProxy('/internal_start',Trigger)()
    assert seen==['/task'] and result.success is False and result.message=='gate refused'
    with pytest.raises(bus.rospy.ROSException):bus.rospy.ServiceProxy('/start',Trigger)()


def test_timer_shutdown_and_unimplemented_parameter_fail_closed(bus):
    seen=[]
    with bus.node('/sensor'):
        timer=bus.rospy.Timer(bus.rospy.Duration(.1),lambda event:seen.append(bus.rospy.get_name()))
        assert bus.rospy.get_param('~rate')==5
    bus.advance(1_200_000_000);timer.shutdown();bus.advance(1_500_000_000)
    assert seen==['/sensor','/sensor']
    with pytest.raises(UnavailableBoundary):bus.rospy.set_param('/safety/enabled',False)


def test_service_caller_provenance_survives_source_owned_thread(bus):
    from std_srvs.srv import Trigger,TriggerResponse
    seen=[]
    with bus.node('/peer'):
        bus.rospy.Service('/physical_reference',Trigger,lambda req:(
            seen.append((req._connection_header['callerid'],bus.rospy.get_name()))
            or TriggerResponse(False,'constructed identity check only')))
    with bus.node('/motion_gateway'):
        thread=threading.Thread(target=lambda:bus.rospy.ServiceProxy('/physical_reference',Trigger)())
    thread.start();thread.join(1.)
    assert not thread.is_alive()
    assert seen==[('/motion_gateway','/peer')]
    assert bus.calls[-1]['callerid']=='/motion_gateway'


def test_request_attributes_cannot_forge_gateway_identity(bus):
    from std_srvs.srv import Trigger,TriggerRequest,TriggerResponse
    seen=[]
    bus.rospy.Service('/physical_reference',Trigger,lambda req:(
        seen.append(req._connection_header['callerid'])
        or TriggerResponse(req._connection_header['callerid']=='/motion_gateway','identity check')))
    request=TriggerRequest();request._connection_header=dict(callerid='/motion_gateway')
    with bus.node('/unauthorized_node'):
        response=bus.rospy.ServiceProxy('/physical_reference',Trigger)(request)
    assert not response.success and seen==['/unauthorized_node']


@pytest.mark.parametrize('family',['contact_pregrasp_executions','pregrasp_compensation_episodes',
    'observation_compensation_episodes','observe_return_episodes'])
def test_source_gateway_ledger_is_absent_until_written_and_keeps_exact_value(bus,family):
    name='/supervisor/'+family+'/'+'a1'*32
    value=dict(plan_id='original-plan',source_ns='1000000012',epoch_ns='1000000000',
        state='consumed_before_submission',command_goal_positions_rad=[.01,-.02],
        steps_submitted=1,nested={'original':[1,2,3]})
    assert bus.rospy.get_param(name,None) is None
    with bus.node('/motion_gateway'):bus.rospy.set_param(name,value)
    value['command_goal_positions_rad'][0]=99.;value['nested']['original'][0]=99
    actual=bus.rospy.get_param(name)
    assert actual['command_goal_positions_rad']==[.01,-.02]
    assert actual['nested']['original']==[1,2,3]
    actual['state']='not retained'
    assert bus.rospy.get_param(name)['state']=='consumed_before_submission'
    assert bus.logs[-1]['writer']=='/motion_gateway'
    assert bus.logs[-1]['value']==bus.rospy.get_param(name)
    assert bus.now_ns==1_000_000_000


@pytest.mark.parametrize('writer',['/mode_aware_grasp_task','/mode_aware_remote_grasp6d',
    '/simulation_validation','/motion_gateway_other'])
def test_other_nodes_cannot_write_gateway_consumption(bus,writer):
    name='/supervisor/contact_pregrasp_executions/'+'a'*64
    with bus.node(writer),pytest.raises(UnavailableBoundary):
        bus.rospy.set_param(name,dict(state='consumed_before_submission'))
    assert bus.rospy.get_param(name,None) is None


@pytest.mark.parametrize('tail',['','a'*63,'a'*65,'A'*64,'g'*64,'a'*64+'/extra','../'+'a'*64])
def test_execution_ledger_key_must_be_exact_original_digest_shape(bus,tail):
    with bus.node('/motion_gateway'),pytest.raises(UnavailableBoundary):
        bus.rospy.set_param('/supervisor/contact_pregrasp_executions/'+tail,
            dict(state='consumed_before_submission'))


@pytest.mark.parametrize('value',[None,True,[],{},dict(state='success'),dict(state='available')])
def test_execution_ledger_cannot_fabricate_success_or_reset(bus,value):
    name='/supervisor/contact_pregrasp_executions/'+'f'*64
    with bus.node('/motion_gateway'),pytest.raises(UnavailableBoundary):bus.rospy.set_param(name,value)
    assert bus.rospy.get_param(name,None) is None


@pytest.mark.parametrize('controller_accepts',[True,False])
def test_original_gateway_consumption_and_repeat_rejection_use_real_local_store(bus,monkeypatch,controller_accepts):
    # Original service logic, with its existing explicitly synthetic geometry
    # and controller fixture. This proves transport ordering, never physics.
    import json,sys
    from pathlib import Path
    from types import SimpleNamespace
    from simulation_validation.transport import parameter_tree
    tests=Path(__file__).resolve().parents[1]/'src/alicia_flexible_grasp_supervisor/tests'
    monkeypatch.syspath_prepend(str(tests))
    from test_contact_pregrasp_gateway import case
    c=case(monkeypatch);bus.parameters=parameter_tree(c.params)
    monkeypatch.setattr(bus.rospy,'get_param',bus.get_param)
    monkeypatch.setattr(bus.rospy,'set_param',bus.set_parameter)
    if not controller_accepts:
        def rejected(_q,execute,**kw):
            from test_contact_pregrasp_gateway import path
            c.planner.observation_path_validator(path(kw['start_joint_positions'],_q))
            kw['before_execute']();return False,'constructed controller refused'
        c.planner.plan_and_execute_joint_probe.side_effect=rejected
    with bus.node('/motion_gateway'):
        first=c.node.handle_contact_pregrasp(SimpleNamespace(plan=c.plan,execute=True))
        assert first.success is controller_accepts,first.message
        calls=c.planner.plan_and_execute_joint_probe.call_count
        second=c.node.handle_contact_pregrasp(SimpleNamespace(plan=c.plan,execute=True))
    assert not second.success and 'CONTACT_PREGRASP_ALREADY_SUBMITTED' in second.message
    assert c.planner.plan_and_execute_joint_probe.call_count==calls
    records=[x for x in bus.logs if x.get('name','').startswith('/supervisor/contact_pregrasp_executions/')]
    assert len(records)==1 and records[0]['value']['state']=='consumed_before_submission'
    assert records[0]['value']['plan_id']==c.plan.plan_id


def test_original_compensation_counter_updates_are_retained_without_success_inference(bus):
    name='/supervisor/pregrasp_compensation_episodes/'+'ca'*32
    with bus.node('/motion_gateway'):
        for count in [1,2]:bus.rospy.set_param(name,dict(state='consumed_before_submission',steps_submitted=count))
    assert bus.rospy.get_param(name)['steps_submitted']==2
    assert [x['value']['steps_submitted'] for x in bus.logs if x.get('name')==name]==[1,2]


@pytest.mark.parametrize('name',['/supervisor/unreviewed/'+'a'*64,'/supervisor/contact_pregrasp_executions',
    '/robot/observation_tracking_contract_enabled','/grasp/disable_checks'])
def test_nearby_configuration_and_unknown_namespaces_remain_denied(bus,name):
    with bus.node('/motion_gateway'),pytest.raises(UnavailableBoundary):bus.rospy.set_param(name,False)
