"""Original methods with constructed measurements; no physical success claim."""
from copy import deepcopy
from types import SimpleNamespace as NS
import pytest

from .closure_phase_adapter import endpoint_recorder
from .inprocess_transport import InProcessTransport
from .replay import original_module
from .transport import UnavailableBoundary


@pytest.fixture
def bus():
    value=InProcessTransport({},10_000_000_000).install()
    try:yield value
    finally:value.close()


@pytest.mark.parametrize('name',['/grasp_6d/runtime_execution_error_extra',
    '/grasp_6d/runtime_execution_error/override','/grasp_6d/remote/min_score'])
def test_only_exact_new_runtime_key_is_allowed(bus,name):
    with pytest.raises(UnavailableBoundary):bus.rospy.set_param(name,0)
    assert bus.rospy.get_param(name,None) is None


def test_runtime_sample_is_copied_without_changing_value_or_stamp(bus):
    sample=dict(stamp_sec=8.,position_error_m=.012,position_error_vector_m=[.012,0.,0.])
    expected=deepcopy(sample)
    with bus.node('/grasp_task'):bus.rospy.set_param('/grasp_6d/runtime_execution_error',sample)
    sample['position_error_vector_m'][0]=99
    received=bus.rospy.get_param('/grasp_6d/runtime_execution_error');assert received==expected
    received['position_error_vector_m'][0]=88
    assert bus.rospy.get_param('/grasp_6d/runtime_execution_error')==expected
    assert bus.logs[-1]==dict(kind='runtime_parameter_write',name='/grasp_6d/runtime_execution_error',
        value=expected,now_ns=10_000_000_000,writer='/grasp_task')


def task_fixture():
    from geometry_msgs.msg import PoseStamped
    from alicia_flexible_grasp_supervisor.msg import Grasp6DPlan
    module=original_module('_simulation_original_endpoint_handoff_task',
        'src/alicia_flexible_grasp_supervisor/scripts/grasp_task_node.py')
    task=module.GraspTaskNode.__new__(module.GraspTaskNode)
    requested=PoseStamped();requested.header.frame_id='base_link';requested.pose.orientation.w=1.
    actual=deepcopy(requested);actual.pose.position.x=.010
    task._current_tool_pose_base=lambda:actual
    states=[];task.set_state=lambda *args:states.append(args)
    plan=Grasp6DPlan();plan.plan_id='constructed-endpoint-plan'
    plan.diagnostic=module._FAR_FIELD_OBSERVATION_PLAN
    return task,requested,plan,states


@pytest.mark.parametrize('keyword',[False,True])
def test_original_observation_measurement_reaches_original_consumer_without_relaxing_age(bus,keyword):
    task,requested,plan,states=task_fixture();records=[]
    observed=endpoint_recorder(task._converge_far_field_observation_endpoint,
        lambda event,**fields:records.append(dict(event=event,**fields)))
    args=dict(requested=requested,plan=plan,gcfg={'measured_endpoint_check_enabled':True},
        move_pose=None,strict_execute_pose=None)
    with bus.node('/grasp_task'):
        result=observed(**args) if keyword else observed(*args.values())
    assert result is True and not states
    assert records==[dict(event='original_observation_endpoint_check',passed=True,plan_id=plan.plan_id)]
    sample=bus.rospy.get_param('/grasp_6d/runtime_execution_error')
    assert sample['position_error_m']==.010 and sample['stamp_sec']==10.
    assert sample['requested_position_m']==[0.,0.,0.] and sample['actual_position_m']==[.010,0.,0.]
    remote=original_module('_simulation_original_endpoint_handoff_remote',
        'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py')
    consumer=NS(near_field_planning_active=True,runtime_execution_error_max_age_sec=180.)
    read=lambda:remote.RemoteGrasp6DNode._runtime_execution_position_error_m(consumer)
    assert read()==.010
    bus.advance(191_000_000_000,run_timers=False);assert read()==0.
    consumer.near_field_planning_active=False;assert read()==0.


def test_original_contact_endpoint_still_rejects_above_unchanged_six_mm_limit(bus):
    task,requested,plan,states=task_fixture()
    assert task._record_and_validate_measured_endpoint(requested,plan,{},'constructed contact',True) is False
    assert len(states)==1 and states[0][1].startswith('MEASURED_ENDPOINT_POSITION_ERROR:')
    assert bus.rospy.get_param('/grasp_6d/runtime_execution_error')['position_error_m']==.010


def test_observation_recorder_preserves_rejection_and_exception():
    rows=[];calls=[];plan=NS(plan_id='constructed');pose=object()
    def original(requested,plan,gcfg,move_pose,strict_execute_pose):
        calls.append((requested,plan,gcfg,move_pose,strict_execute_pose))
        if gcfg=='raise':raise ValueError('original rejection')
        return False
    observed=endpoint_recorder(original,lambda event,**fields:rows.append((event,fields)))
    assert observed(pose,plan,{},None,None) is False
    assert rows==[('original_observation_endpoint_check',dict(passed=False,plan_id='constructed'))]
    with pytest.raises(ValueError,match='original rejection'):observed(pose,plan,'raise',None,None)
    assert len(rows)==1 and len(calls)==2 and calls[0][0] is pose
