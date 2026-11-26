"""PRIVATE seeded world construction. Never import into the grasp algorithm.

The former oracle-component worker was removed after the user clarified that
the robot must treat the simulated object as unknown. Only a world producer
may use these dimensions and poses; consumers receive RGB-D and robot feedback.
"""
import argparse
import copy
import gzip
import itertools
import json
import math
import os
from pathlib import Path
import random
import time
from types import SimpleNamespace
import uuid
import xml.etree.ElementTree as ET

from .evidence import digest, plain, reference, write_new, checked_path

WORKSPACE = Path(__file__).resolve().parents[1]
DEFAULT_CONTRACT_SOURCE = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/r27_observation_planning_20261102/attempt2_observation_failure/fk_search_replay_source_r2/source.json')


def confirmed_geometry():
    selection = json.loads((WORKSPACE/'simulation_validation/confirmed_robot_geometry.json').read_bytes())
    if (selection.get('schema') != 1 or selection.get('selected_geometry') != 'A'
            or reference(WORKSPACE/selection['source_mesh'])['sha256'] != selection['mesh_sha256']):
        raise ValueError('confirmed A geometry identity changed')
    return selection


def make_cases(seed=20261104, count=9):
    """Finite proposal set, never a claim that these positions are reachable."""
    if type(seed) is not int or not 0 <= seed < 2**32:
        raise ValueError('seed must be a uint32 integer')
    if type(count) is not int or not 1 <= count <= 24:
        raise ValueError('one to twenty-four predetermined scenes required')
    rng = random.Random(seed)
    # One 80 x 40 x 30 mm cuboid on its three stable face pairs. Values are
    # benchmark settings, not dimensions inferred from the user's real object.
    resting = ((.080, .040, .030), (.080, .030, .040), (.040, .030, .080))
    cases = []
    for index in range(count):
        size = resting[index % len(resting)]
        x, y, yaw = rng.uniform(-.18, .04), rng.uniform(-.40, -.24), rng.uniform(-math.pi, math.pi)
        cases.append(dict(case_id='box_%02d' % index, seed=seed, sample_index=index,
            shape='obb_box', opaque=True, rgba=[.72, .52, .28, 1.],
            nominal_size_xyz_m=[.080, .040, .030], size_xyz_m=list(size),
            resting_face_pair=index % 3, position_m=[x, y, .5 * size[2]],
            quaternion_xyzw=[0., 0., math.sin(.5*yaw), math.cos(.5*yaw)],
            object_graspable_side_limit_m=.040, physical_gripper_max_gap_m=.050,
            support_plane=dict(normal_base=[0., 0., 1.], offset_m=0., kind='infinite_plane'),
            lift_tested=False, eligibility='not_checked',
            sampling_box_xy_m=[[-.18, .04], [-.40, -.24]],
            source_kind='generated_synthetic_benchmark_not_real_measurement'))
    return cases


def validate_case(case):
    size = case.get('size_xyz_m', ())
    if (case.get('shape') != 'obb_box' or case.get('opaque') is not True
            or len(size) != 3 or any(type(v) not in (float, int) or not math.isfinite(v) or v <= 0. or v > .6 for v in size)
            or min(size[1:]) > .040 + 1e-12
            or case.get('physical_gripper_max_gap_m') != .050
            or case.get('object_graspable_side_limit_m') != .040
            or case.get('lift_tested') is not False):
        raise ValueError('opaque box / 40 mm object / unchanged 50 mm gripper / no-lift contract violated')
    if case.get('support_plane') != dict(normal_base=[0., 0., 1.], offset_m=0., kind='infinite_plane'):
        raise ValueError('this benchmark requires the declared infinite horizontal support')
    position, quaternion = case.get('position_m', ()), case.get('quaternion_xyzw', ())
    if (len(position) != 3 or len(quaternion) != 4
            or any(type(v) not in (float, int) or not math.isfinite(v) for v in [*position, *quaternion])
            or abs(sum(v*v for v in quaternion)-1.) > 1e-9
            or quaternion[0] != 0. or quaternion[1] != 0.
            or abs(position[2]-.5*size[2]) > 1e-12
            or case.get('rgba') != [.72, .52, .28, 1.]):
        raise ValueError('invalid rigid pose, opacity or support placement')
    return case


def prepare_generated_context(output, case, run_id, contract_path):
    # This legacy constructor is bound to the B fixture. User-confirmed A
    # must never silently fall back to B for a new unknown-object experiment.
    if confirmed_geometry()['selected_geometry'] == 'A':
        raise RuntimeError('confirmed_A_model_required: legacy B constructor cannot run new unknown-object experiments')
    from .visual_capture import prepare_context
    c = prepare_context(output, 0, run_id)
    np, engine, mj = (c[k] for k in ('np', 'engine', 'mujoco'))
    meta = json.loads(contract_path.read_bytes())
    arrays_path = checked_path(dict(path=str(contract_path.with_name('source.npz')), sha256=meta['source_npz_sha256']))
    urdf = checked_path(dict(path=meta['model_path'], sha256=meta['model_sha256']))
    with np.load(arrays_path, allow_pickle=False) as arrays:
        mount = arrays['tool_from_camera'].copy()
    # The immutable historical request supplies only the original physical
    # material/actuator settings. The new request has its own identity and time.
    payload = copy.deepcopy(c['payload'])
    arm_positions=dict(zip(engine.ARM_JOINT_NAMES,meta['current_joint_positions']))
    payload.update(plan_id=run_id, snapshot_stamp_sec=time.time_ns()/1e9,
        joint_positions=[arm_positions.get(name,old) for name,old in zip(payload['joint_names'],payload['joint_positions'])],
        support_plane={k:case['support_plane'][k] for k in ('normal_base', 'offset_m')})
    payload['object_model'].update(size_xyz_m=case['size_xyz_m'],
        pose_base={k:case[k] for k in ('position_m', 'quaternion_xyzw')})
    payload['object_model'].pop('dynamics_assumptions', None)
    validated = engine._validate_v3_payload(payload, now_sec=payload['snapshot_stamp_sec'])
    model, _, model_meta = c['backend']._model_for_payload(validated)
    xml = engine._inject_dynamic_scene(engine._inject_actuators(engine._inject_options(
        (output/'original_relocated.xml').read_text())), validated['object_model'])
    root = ET.fromstring(xml); root.find('compiler').set('meshdir', 'assets')
    (c['bundle']/'model.xml').write_text(ET.tostring(root, encoding='unicode'))
    portable = mj.MjModel.from_xml_path(str(c['bundle']/'model.xml'))
    for field in ('body_pos', 'body_quat', 'geom_pos', 'geom_quat', 'geom_size', 'geom_rgba', 'jnt_range', 'actuator_gainprm', 'actuator_biasprm'):
        if not np.array_equal(getattr(model, field), getattr(portable, field)):
            raise ValueError('generated portable model differs: '+field)
    manifest = c['manifest']
    manifest['template_historical_request_sha256'] = manifest.pop('historical_request_sha256')
    manifest['template_historical_received_ns'] = manifest.pop('historical_received_ns')
    manifest.update(model_sha256=reference(c['bundle']/'model.xml')['sha256'],
        source_snapshot_stamp_sec=payload['snapshot_stamp_sec'], generated_scene=case,
        generated_request_sha256=digest(payload), view_label='Opaque box component test; lift not tested',
        input_scope='PRIVATE simulator ground truth; never passed to unknown-object consumer',
        source_time_kind='new_synthetic_request_creation_utc_not_historical_timestamp',
        lift_tested=False, contract_source=reference(contract_path), robot_urdf=reference(urdf))
    manifest['files']['model.xml'] = manifest['model_sha256']
    c.update(payload=payload, before=copy.deepcopy(payload), validated=validated,
        model=model, meta=model_meta, contract=meta, mount=mount, urdf=urdf)
    return c



def main():
    parser=argparse.ArgumentParser(description='Read-only private world proposal generator; never an algorithm input')
    parser.add_argument('--seed',type=int,default=20261104)
    parser.add_argument('--count',type=int,default=9)
    args=parser.parse_args()
    cases=make_cases(args.seed,args.count)
    for case in cases:validate_case(case)
    print(json.dumps(dict(schema=1,operation='private_world_plan',cases=cases,
        physics_executed=False,algorithm_may_read_this=False),ensure_ascii=False,indent=2))


if __name__=='__main__':main()
