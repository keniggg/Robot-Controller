"""Read original FCL contact pairs for the unchanged rejected request."""
import argparse
import json
import os
from pathlib import Path
import subprocess

from simulation_validation.evidence import checked_path, read_json, reference, write_new
from simulation_validation.robot_planning_probe import SRDF


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('native-check', 'robot-urdf', 'probe-build'):
        parser.add_argument('--' + name, type=Path, required=True)
    args = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel isolation required')
    out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    check = json.loads(args.native_check.read_text())
    if check['status'] != 'BLOCKED' or check['native_result']['valid'] is not False:
        raise ValueError('expected the exact original rejected check')
    checked_path(check['inputs']['model'])
    checked_path(check['inputs']['initial_scene'])
    build = json.loads(args.probe_build.read_text())
    binary = checked_path(build['binary'])
    original_source = Path(__file__).parent/'worktree/simulation_validation/moveit_scene_probe.cpp'
    if reference(original_source)['sha256'] != build['source']['sha256']:
        raise ValueError('original FCL contact probe source identity differs')
    pose = check['request']
    target, support = pose['objects']
    if (target['id'] != 'diagnostic_target' or support['id'] != 'detected_support'
            or support['transform'] != [1.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.]):
        raise ValueError('supported diagnostic requires the original fixed support pose')
    T = target['transform']
    query = dict(support_plane=support['plane'], estimated_object_size=target['size'],
                 estimated_object_center=[T[3], T[7], T[11]],
                 estimated_object_rotation_row_major=[T[i] for i in (0,1,2,4,5,6,8,9,10)],
                 right_finger_position_m=pose['right_finger_position_m'], states=[pose['start']])
    src = out/'moveit_query.json'
    result_file = out/'moveit_contact_pairs.json'
    write_new(src,query)
    completed = subprocess.run([str(binary), str(args.robot_urdf), str(SRDF), str(src), str(result_file)],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=30)
    (out/'moveit.log').write_text(completed.stdout)
    if completed.returncode != 0:
        raise RuntimeError('original FCL contact probe failed')
    result = json.loads(result_file.read_text())
    write_new(out/'diagnostic_provenance.json', dict(schema=1, native_rejection=reference(args.native_check),
        build=reference(args.probe_build), source=reference(original_source), query=reference(src),
        robot=reference(args.robot_urdf), srdf=reference(SRDF), result=reference(result_file),
        same_model=check['inputs']['model'], result_summary=result['states'][0],
        motion_authorized=False, execution_authority=False, mj_step_calls=0))


if __name__ == '__main__':
    main()
