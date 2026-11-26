"""Actual KDL/FCL/OMPL probes on measured virtual joints; no physical execution."""
import argparse
import json
import os
from pathlib import Path
from .native_moveit import NativeMoveIt
from .evidence import write_new,reference


def probe_scene_components(native,base):
    """Actual native serialization and the Python ROS service boundary."""
    from moveit_msgs.msg import PlanningSceneComponents as C, RobotState
    from moveit_msgs.srv import GetPlanningSceneRequest
    from .native_commander import NativeCommander,ARM
    import io
    import hashlib
    class MeasuredSceneClient:
        def __init__(self):
            self.current=dict(base)
            self.state=RobotState();self.state.joint_state.name=ARM+['right_finger']
            self.state.joint_state.position=list(base['start'])+[base['right_finger_position_m']*2]
        def query(self,operation,**fields):
            return native.query(dict(self.current,operation=operation,**fields))
        def get_current_state(self):return self.state
    def wire(msg):
        stream=io.BytesIO();msg.serialize(stream);return stream.getvalue()
    client=MeasuredSceneClient()
    mask=(C.SCENE_SETTINGS|C.ROBOT_STATE_ATTACHED_OBJECTS|C.WORLD_OBJECT_GEOMETRY|
          C.OCTOMAP|C.TRANSFORMS|C.ALLOWED_COLLISION_MATRIX|C.LINK_PADDING_AND_SCALING)
    req=GetPlanningSceneRequest(C(mask))
    first=NativeCommander.scene(client,req).scene
    # Actual 1.1.16 ATTACHED_OBJECTS includes joint positions, even without
    # ROBOT_STATE. Preserve this behavior rather than weakening a digest gate.
    assert first.robot_state.joint_state.name
    client.state.joint_state.header.stamp.secs=123
    second=NativeCommander.scene(client,req).scene
    assert wire(first)==wire(second),'adapter must not add an unrequested live source stamp'
    client.current['start']=list(base['start']);client.current['start'][0]+=.001
    client.state.joint_state.position=list(client.current['start'])+[base['right_finger_position_m']*2]
    moved=NativeCommander.scene(client,req).scene
    assert wire(first)!=wire(moved),'native included joint change must remain detectable'
    full=NativeCommander.scene(client,GetPlanningSceneRequest(C(mask|C.ROBOT_STATE))).scene
    assert wire(full.robot_state.joint_state)==wire(client.state.joint_state)
    transform=[1,0,0,2,0,1,0,0,0,0,1,0,0,0,0,1]
    client.current['objects']=[dict(id='scene_change_probe',type='box',size=[.1]*3,transform=transform)]
    changed=NativeCommander.scene(client,req).scene
    assert wire(first)!=wire(changed),'real collision geometry change must remain detectable'
    return dict(case='native_and_ROS_scene_component_contract',passed=True,
        mask=mask,collision_only_sha256=hashlib.sha256(wire(first)).hexdigest(),
        changed_geometry_sha256=hashlib.sha256(wire(changed)).hexdigest(),
        native_attached_object_joint_semantics_preserved=True,requested_joint_state_preserved=True,
        source_stamp_not_injected_into_native_attachment_query=True,
        actual_collision_geometry_changes_digest=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('build-result','parameters','round-result'):p.add_argument('--'+name,type=Path,required=True)
    a=p.parse_args();out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    sample=json.loads(a.round_result.read_bytes())['observed']['last'];q=sample['joint_qpos']
    native=NativeMoveIt(a.build_result,a.parameters,out/'native',20261105)
    base=dict(start=q[:6],right_finger_position_m=(q[7]-q[6])/2,objects=[])
    results=[]
    try:
        initial=native.query(dict(base,operation='check'));results.append(dict(case='actual_measured_start',result=initial))
        assert initial['valid'],'actual start collision/bounds failure'
        ik=native.query(dict(base,operation='ik',target=initial['tool0_transform'],timeout_sec=.2))
        results.append(dict(case='actual_FK_to_KDL_IK',result=ik));assert ik['solved']
        goal=list(q[:6]);goal[0]+=.03
        plan=native.query(dict(base,operation='plan',goal=goal,planning_time_sec=2.,velocity_scaling=.2,acceleration_scaling=.3))
        results.append(dict(case='native_collision_checked_path',result=plan));assert plan['solved'] and len(plan['points'])>=2
        box=dict(id='blocking_scene_test',type='box',size=[.2,.2,.2],transform=initial['tool0_transform'])
        collision=native.query(dict(base,operation='check',objects=[box]));results.append(dict(case='real_FCL_collision_must_reject',result=collision));assert not collision['valid']
        unreachable=list(initial['tool0_transform']);unreachable[3]+=5.
        failed=native.query(dict(base,operation='ik',target=unreachable,timeout_sec=.05));results.append(dict(case='unreachable_pose_must_reject',result=failed));assert not failed['solved']
        invalid=dict(base,operation='check',right_finger_position_m=.03)
        try:native.query(invalid)
        except RuntimeError as exc:results.append(dict(case='50mm_limit_must_reject',error=str(exc)))
        else:raise AssertionError('aperture over 50mm accepted')
        results.append(probe_scene_components(native,base))
        write_new(out/'results.json',dict(schema=1,passed=True,cases=results,source=reference(a.round_result),
            scope='actual native planning component, no mj_step or task execution',grasp_success=None,hardware_connected=False))
    except BaseException as exc:
        write_new(out/'results.json',dict(schema=1,passed=False,cases=results,error=repr(exc),grasp_success=None))
        raise
    finally:native.close()

if __name__=='__main__':main()
