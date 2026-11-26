"""Replay the exact source1562 FCL refusal and isolate plane sensitivity."""
import argparse
import copy
import json
import os
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

from simulation_validation.evidence import checked_path, read_json, reference, write_new
from simulation_validation.native_moveit import NativeMoveIt


def complete_scene(native, exact, out):
    from moveit_msgs.msg import PlanningScene, PlanningSceneComponents

    bits = PlanningSceneComponents
    query = dict(exact, operation='scene',
                 scene_components=(bits.ALLOWED_COLLISION_MATRIX | bits.WORLD_OBJECT_GEOMETRY |
                                   bits.TRANSFORMS | bits.ROBOT_STATE | bits.SCENE_SETTINGS))
    returned = native.query(query)
    raw = bytes.fromhex(returned['scene_wire_hex'])
    wire = out/'explicit_planning_scene.ros'
    wire.write_bytes(raw)
    scene = PlanningScene().deserialize(raw)
    acm = scene.allowed_collision_matrix
    matrix = dict(entry_names=list(acm.entry_names),
                  entry_values=[list(x.enabled) for x in acm.entry_values],
                  default_entry_names=list(acm.default_entry_names),
                  default_entry_values=list(acm.default_entry_values))
    state = scene.robot_state.joint_state
    objects = []
    for obj in scene.world.collision_objects:
        objects.append(dict(id=obj.id, frame_id=obj.header.frame_id,
            planes=[list(plane.coef) for plane in obj.planes],
            plane_poses=[dict(position=dict(x=p.position.x,y=p.position.y,z=p.position.z),
                quaternion_xyzw=[p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])
                for p in obj.plane_poses]))
    write_new(out/'planning_scene_and_acm.json',dict(schema=1, serialized=reference(wire),
        ros_response_start_valid=returned['start_valid'], acm=matrix, world_objects=objects,
        joint_feedback=dict(names=list(state.name),position=list(state.position)),
        fixed_frame_transforms=len(scene.fixed_frame_transforms),
        diagnostic_only=True, execution_authority=False))


def snapshot_inputs(out, config, native):
    bound = {
        'baseline_urdf': config['baseline_urdf'],
        'replayed_urdf': reference(out/'native/robot_only.urdf'),
        'srdf': native.provenance_srdf,
    }
    copied = out/'inputs'
    copied.mkdir()
    for name, item in bound.items():
        path = checked_path(item)
        shutil.copyfile(path,copied/(name+path.suffix))
    root = ET.parse(checked_path(bound['baseline_urdf']))
    collision = root.find(".//link[@name='base_link']/collision")
    base = collision.find('./geometry/mesh')
    base_uri = base.get('filename')
    if not base_uri.startswith('file://'):
        raise ValueError('baseline base mesh requires an explicit file URI')
    base_path = Path(base_uri[7:]).resolve(strict=True)
    shutil.copyfile(base_path,copied/'base_link.STL')
    config_refs = dict(original_base_mesh=reference(base_path),
        collision_mesh_attrs=base.attrib, origin=collision.find('origin').attrib,
        original_inputs=bound, archived_copies={p.name:reference(p) for p in sorted(copied.iterdir())})
    write_new(out/'input_resources.json',config_refs)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--config',type=Path,required=True)
    args = cli.parse_args()
    out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    config = json.loads(args.config.read_text())
    prior = read_json(config['baseline_fcl_receipt'])
    archived_queries = checked_path(config['baseline_fcl_records']).read_text().splitlines()
    if len(archived_queries)!=1:
        raise ValueError('expected one original baseline query')
    old = json.loads(archived_queries[0])
    exact = prior['request']
    if old['request']!=exact or old['result']!=prior['native_result']:
        raise ValueError('original request/result records differ')
    refs = prior['inputs']
    for v in refs.values():
        checked_path(v)
    replay = NativeMoveIt(checked_path(refs['build_result']), checked_path(refs['parameters']),
                          out/'native', old['result']['seed'])
    try:
        result = replay.query(exact)
        expected = {k:v for k,v in old['result'].items() if k!='wall_sec'}
        actual = {k:v for k,v in result.items() if k!='wall_sec'}
        exact_match = expected==actual
        write_new(out/'exact_replay.json',dict(original=config['baseline_fcl_receipt'], config=reference(args.config),
             request=exact, original_result=old['result'], native_result=result,
             native_result_deterministic_fields_match=exact_match,
             status='REJECTED_AS_ARCHIVED' if exact_match and result['valid'] is False else 'REVIEW_REQUIRED',
             execution_authority=False, physical_steps=0))
        if not exact_match or result['start_valid'] is not False or result['valid'] is not False:
            raise ValueError('baseline refusal was not exactly reproduced')
        diag = []
        for offset in config['diagnostic_only_shift_z_m']:
            request = copy.deepcopy(exact)
            support = next(x for x in request['objects'] if x['id']=='detected_support')
            if support['plane']!=[0.,0.,1.,0.] or support['transform'][11]!=0.:
                raise ValueError('expected frozen horizontal plane at original zero origin')
            support['transform'][11]=offset
            diag.append(dict(translation_z_m=offset, request=request, result=replay.query(request),
                             diagnostic_only=True, execution_authority=False))
        write_new(out/'plane_sensitivity.json',dict(unchanged=reference(out/'exact_replay.json'), variants=diag,
            scope='diagnostic rigid Plane translations only; no variant is a registered planning scene or permit'))
        complete_scene(replay,exact,out)
        replay.provenance_srdf = json.loads((out/'native/provenance.json').read_text())['srdf']
        snapshot_inputs(out,config,replay)
    finally:
        replay.close()


if __name__=='__main__':
    main()
