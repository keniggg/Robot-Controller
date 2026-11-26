"""Bind actual zero-step original cold rejection and freeze one settling policy."""
import argparse
from pathlib import Path

from launch_initial import ONLINE, ROOT, SETTLE, WORKTREE, read, reference, save, sha


PICK=ROOT/'audit/init/independent_camera_geometry'
NOMINAL=ROOT/'evidence/historical_nominal_carton_pose.json'
INITIAL=ROOT/'configs/independent_init_scene.json'
POLICY=ROOT/'configs/independent_init_settling_policy.json'


def validate_isolator(output,expected_code):
    r=read(output/'isolation_result.json')
    if (r['returncode']!=expected_code or not r['sandbox']['private_namespace_verified']
            or not r['seccomp']['installed'] or r['seccomp']['network_syscalls_permitted']
            or any(r[k] for k in ('source_changed','import_violations','boundary_attempts'))):
        raise ValueError('INITIALIZATION_ISOLATION_RECEIPT_MISMATCH')
    return r


def configure_initial():
    validate_isolator(PICK,0)
    proof=read(PICK/'camera_geometry_receipt.json')
    if proof['status']!='PRE_REGISTERED_GEOMETRY_PASS' or proof['new_mj_step_calls'] or proof['new_yolo_calls']:
        raise ValueError('FROZEN_VIEW_GEOMETRY_BLOCKED')
    selected=proof['selected']
    nominal=read(NOMINAL)
    q=[selected['named_robot_reset'][f'Joint{i}'] for i in range(1,7)]
    old_q=nominal['initial_arm_joint_positions_rad']
    if q[0]==old_q[0] or q[1:]!=old_q[1:]:
        raise ValueError('WRIST_CONDITION_CHANGED_MULTIPLE_REFERENCES')
    save(INITIAL,dict(schema=1,kind=nominal['kind'],
        source_group_id=ROOT.name+'_physical_source_01',center_and_visibility_preflight_passed=True,
        preflight_scope='geometry-only zero-step readback of sole preregistered view, no inferred or recorded historical state',
        grasp_executed=False,world_object_configuration=nominal['world_object_configuration'],
        initial_arm_joint_positions_rad=q,private_object_position_m=nominal['private_object_position_m'],
        private_object_quaternion_wxyz=nominal['private_object_quaternion_wxyz'],
        initial_opening_m=nominal['initial_opening_m'],camera_condition_id=selected['camera_condition_id'],
        initialization_group_id=ROOT.name+'_fresh_init_01',rollout_id=ROOT.name+'_formal',
        source_geometry=reference(PICK/'camera_geometry_receipt.json'),historical_nominal_reset=reference(NOMINAL),
        forbid_legacy_snapshot_import=True))


def configure_settling():
    validate_isolator(PICK,0)
    geom=read(PICK/'camera_geometry_receipt.json')
    if geom['status']!='PRE_REGISTERED_GEOMETRY_PASS' or geom['new_mj_step_calls'] or geom['new_yolo_calls']:
        raise ValueError('FROZEN_VIEW_GEOMETRY_BLOCKED')
    original=SETTLE/'configs/settling_policy.json'
    original_record=read(original)
    p=dict(original_record)
    guard=reference(WORKTREE/'simulation_validation/research_carton_scene.py')
    if guard != original_record['parent_guard']:
        raise ValueError('ORIGINAL_REQUIRED_PARENT_GUARD_PATH_OR_SHA_CHANGED')
    fresh_fixture=ROOT/'audit/init/independent_fixture_rebind'
    validate_isolator(fresh_fixture,0)
    receipt=read(fresh_fixture/'fresh_fixture_authoring_receipt.json')
    current=reference(fresh_fixture/'configs/fixed_fixture_contract.json')
    fixed=read(Path(current['path']))
    previous=read(Path(original_record['fixture']['path']))
    guards=('model','parent_model','allowed_pair','scope','base_link','observed_support','carton_work_support')
    if (receipt['status']!='PASS' or receipt['fixture']!=current or
            receipt['new_steps']!=0 or receipt['formal_motion_permitted'] or
            any((fixed[k]['sha256']!=previous[k]['sha256'] if k=='model' else fixed[k]!=previous[k]) for k in guards)):
        raise ValueError('NEW_FIXTURE_AUTHORING_RECEIPT_OR_GEOMETRY_MISMATCH')
    p.update(fixture=current, source_group_id=read(INITIAL)['source_group_id'],initial_scene=reference(INITIAL),
             fresh_reset_geometry=reference(PICK/'camera_geometry_receipt.json'),
             parent_guard=guard)
    changes={k for k in p if p[k]!=original_record.get(k)}
    if changes!={'source_group_id','initial_scene','fresh_reset_geometry','fixture'}:
        raise ValueError('FREEZE_POLICY_REBIND_CHANGED_THRESHOLD')
    save(POLICY,p)
    save(ROOT/'audit/init/settling_rebinding.json',dict(status='THRESHOLDS_BIT_EXACT',
        original=reference(original),fresh=reference(POLICY),fresh_reset_geometry=reference(PICK/'camera_geometry_receipt.json'),
        changed_source_binding_fields=sorted(changes),frozen_required_parent_guard=guard,formal_motion_permitted=False))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage',choices=('init','settling'))
    args=parser.parse_args()
    (configure_initial if args.stage=='init' else configure_settling)()
