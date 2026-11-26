import hashlib
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import pytest
from tf.transformations import quaternion_from_matrix

from alicia_flexible_grasp.robot import observation_reach as reach
from test_observation_branch_hint import check, fixture, offline_robot_description
from test_moveit_planner_pose_feedback import make_pose

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2] / '.worktrees/protocol-v3-upgrade'
MODEL = ROOT / '.runtime/candidate_models/current_assembly_20261124_a01/current_assembly_effective78.urdf'
AUDIT = (Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance') /
    'handeye_pair_grasp_20261124T062039.820252Z_eb643972795f48b19e40b03fa7f4e8b4/observation_request_208_audit.json')
XML = MODEL.read_text()
NAMES = tuple('Joint%d' % i for i in range(1, 7))

def goal(matrix):
    matrix = np.asarray(matrix)
    return make_pose(*matrix[:3,3], q=tuple(quaternion_from_matrix(matrix)))


def bound_instance(params, xml=XML):
    planner, arm, _, _ = fixture()
    params['/robot_description'] = xml
    planner._observation_reach_description = xml
    arm.get_pose_reference_frame = lambda: 'base_link'
    # Use the real model/group/frame signature; planning stays inert.
    del planner._observation_branch_signature
    return planner, arm


def test_archived_70_exact_goals_at_real_strict_entry(offline_robot_description):
    planner, arm = bound_instance(offline_robot_description)
    candidates = json.loads(AUDIT.read_text())['observation_failure_diagnostics']['observation_candidates']
    evidence = []
    for c in candidates:
        assert c['frame_id'] == 'base_link'
        m = np.asarray(c['base_from_tool'])
        ok, reason = check(planner, goal(m))
        assert not ok and 'OBSERVATION_MODEL_REACH_EXCLUDED' in reason, reason
        assert arm.plan_calls == 0
        center, radius, v, sha = reach._wrist_envelope(XML, NAMES)
        d = float(np.linalg.norm(m[:3,3] - m[:3,:3] @ v - center))
        assert d > radius + .002 + 2*np.linalg.norm(v)*math.sin(.02/2)
        evidence.append(dict(candidate_index=c['candidate_index'], family=c['search_family'],
            distance_m=d, strict_reason=reason))
    assert len(evidence) == 70 and not arm.executed_plans
    record = dict(request=208, source=str(AUDIT), source_sha256=hashlib.sha256(AUDIT.read_bytes()).hexdigest(),
        model=str(MODEL), model_sha256=sha, center_m=center.tolist(), radius_m=radius,
        offset_in_tool_m=v.tolist(), all_70_also_outside_using_looser_cache_bounds=True,
        simulated_moveit_plan_calls=arm.plan_calls, samples=evidence)
    (HERE / 'request208_wrist_evidence.json').write_text(json.dumps(record,indent=2)+'\n')


@pytest.mark.parametrize('xml_variant', ['active','altered_axes_origins_suffix'])
def test_every_sampled_reachable_fk_survives(xml_variant):
    xml = XML
    if xml_variant != 'active':
        # Move both axes and origins and tilt the fixed tool without using any
        # property specific to the deployed wrist/shoulder dimensions.
        root = ET.fromstring(xml)
        chain = {e.get('name'): e for e in root.findall('joint')}
        for name in ('Joint1','Joint6'):
            chain[name].find('axis').set('xyz','.2 .88 -.43')
            chain[name].find('origin').set('rpy','.3 .1 -.6')
        for node in chain.values():
            if node.get('type') == 'fixed' and node.find('child').get('link')=='tool0':
                node.find('origin').set('rpy','.3 -.5 .95')
        xml = ET.tostring(root,encoding='unicode')
    fk = reach.SerialUrdfFk(xml,NAMES)
    generator = np.random.RandomState(208)
    for q in generator.uniform(fk.limits[:,0], fk.limits[:,1], (512,6)):
        assert reach.excluded_observation_pose(xml, NAMES, goal(fk(q)), 0., 0., 0.) is None


def test_boundary_and_actual_tolerance(offline_robot_description):
    planner, arm = bound_instance(offline_robot_description)
    center,radius,v,_ = reach._wrist_envelope(XML,NAMES)
    def displacement(d):
        return make_pose(*(center+v+np.array([d,0.,0.])))
    unrounded = .0001 + 2*np.linalg.norm(v)*math.sin(.003/2.)
    assert planner._observation_reach_exclusion(XML, NAMES, displacement(radius+unrounded)) is None
    conclusion = planner._observation_reach_exclusion(XML,NAMES,displacement(radius+unrounded+1e-5))
    assert 'OBSERVATION_MODEL_REACH_EXCLUDED' in conclusion
    arm.get_goal_orientation_tolerance = lambda: .4
    assert planner._observation_reach_exclusion(XML,NAMES,displacement(radius+unrounded+1e-5)) is None
    planner.cached_plan_orientation_tolerance_rad = 0.
    assert planner._observation_reach_exclusion(XML,NAMES,displacement(radius+.00011))


def test_model_changed_while_exclusion_computed(offline_robot_description):
    planner, arm = bound_instance(offline_robot_description)
    prove = planner._observation_reach_exclusion
    def changed(*args):
        result = prove(*args)
        offline_robot_description['/robot_description'] = XML + ' '
        return result
    planner._observation_reach_exclusion = changed
    ok, reason = check(planner,make_pose(x=10.))
    assert not ok and 'OBSERVATION_BRANCH_MODEL_CHANGED' in reason
    assert 'OBSERVATION_MODEL_REACH_EXCLUDED' not in reason and arm.plan_calls==0


@pytest.mark.parametrize('change', ['wrong_group','reference_frame','tool','unbound','missing',
    'malformed','unsupported','invalid_tolerance','valid_fk'])
def test_original_path_preserved(offline_robot_description, change):
    xml = XML
    if change=='malformed': xml = '<'
    if change=='unsupported': xml = XML.replace('type="revolute"','type="continuous"')
    planner, arm = bound_instance(offline_robot_description, xml)
    pose = make_pose(x=10.)
    if change=='wrong_group': planner.manipulator_group='other'
    if change=='reference_frame': arm.get_pose_reference_frame=lambda:'camera_link'
    if change=='tool': arm.get_end_effector_link=lambda:'Link6'
    if change=='unbound': planner._observation_reach_description=XML+' '
    if change=='missing': del planner._observation_reach_description
    if change=='invalid_tolerance': arm.get_goal_position_tolerance=lambda:float('nan')
    if change=='valid_fk':
        fk=reach.SerialUrdfFk(XML,NAMES)
        pose=goal(fk([0.]*6))
    ok, reason = check(planner,pose)
    assert arm.plan_calls==1 and not arm.executed_plans, reason
    if change=='invalid_tolerance': assert not ok
    else: assert ok, reason
