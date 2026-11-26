#!/usr/bin/python3
"""Read-only current-scene RPC transport comparison; never plans or moves."""
from copy import deepcopy
import hashlib
import io
import json
import os
from pathlib import Path
import statistics
import time

D = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/maintenance/planning_view_repair_20261027T071214Z')
assert Path('/media/zhuyupei/SanStand').is_mount()
os.environ['ROS_LOG_DIR'] = str(D/'benchmark_ros')
os.environ['ROS_HOME'] = str(D/'benchmark_ros_home')
os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:11311'
import rospy
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import (GetPlanningScene, GetPlanningSceneRequest,
                             GetStateValidity, GetStateValidityRequest)


def digest(message):
    stream = io.BytesIO()
    message.serialize(stream)
    return hashlib.sha256(stream.getvalue()).hexdigest()


rospy.init_node('planning_transport_read_only_benchmark', anonymous=True,
                disable_signals=True)
rospy.wait_for_service('/get_planning_scene', timeout=2.)
rospy.wait_for_service('/check_state_validity', timeout=2.)
read_scene = rospy.ServiceProxy('/get_planning_scene', GetPlanningScene)
scene_req = GetPlanningSceneRequest()
scene_req.components.components = (PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
    | PlanningSceneComponents.OCTOMAP | PlanningSceneComponents.TRANSFORMS
    | PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
    | PlanningSceneComponents.LINK_PADDING_AND_SCALING
    | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
before = digest(read_scene(scene_req).scene)
state_req = GetPlanningSceneRequest()
state_req.components.components = PlanningSceneComponents.ROBOT_STATE
state = read_scene(state_req).scene.robot_state
request = GetStateValidityRequest(robot_state=deepcopy(state), group_name='alicia')
request_sha = digest(request)
assert request.robot_state.joint_state.name
rows = []
for persistent in (False, True, True, False):
    check = rospy.ServiceProxy('/check_state_validity', GetStateValidity,
                                persistent=persistent)
    lookups = [0]
    original_lookup = check._get_service_uri
    def counted_lookup(req):
        lookups[0] += 1
        return original_lookup(req)
    check._get_service_uri = counted_lookup
    timings, replies = [], []
    started = time.monotonic()
    try:
        for _ in range(128):
            tick = time.monotonic()
            response = check(request)
            timings.append(time.monotonic()-tick)
            replies.append(dict(valid=bool(response.valid), sha256=digest(response)))
            assert digest(request) == request_sha
    finally:
        check.close()
    rows.append(dict(persistent=persistent, requests=len(replies),
        master_lookups=lookups[0], elapsed_sec=time.monotonic()-started,
        median_sec=statistics.median(timings), response=replies[0],
        all_responses_equal=all(r == replies[0] for r in replies),
        call_seconds=timings))
    time.sleep(.25)
after = digest(read_scene(scene_req).scene)
result = dict(scope='read_only_current_MoveIt_scene_repeated_frozen_current_state_ABBA',
    historical_scene_replayed=False, physical_grasp_success=False,
    motion_commands_sent=False, request_sha256=request_sha,
    scene_before_sha256=before, scene_after_sha256=after,
    scene_unchanged=(before == after), rows=rows,
    all_results_equal=all(r['response'] == rows[0]['response'] for r in rows),
    recorded_ns=time.time_ns())
target = D/'validity_transport_benchmark.json'
with target.open('x') as stream:
    json.dump(result, stream, ensure_ascii=False, indent=2)
    stream.write('\n')
print(json.dumps({k:v for k,v in result.items() if k != 'rows'}))
print(json.dumps([{k:v for k,v in r.items() if k != 'call_seconds'} for r in rows]))
assert result['scene_unchanged'] and result['all_results_equal']
