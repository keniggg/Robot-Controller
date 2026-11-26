"""Original isolated FCL queries for pre-proposed poses, with no controller or physics step."""
import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace


def read(path):
    return json.loads(path.read_bytes())


def save(path, value):
    with path.open('x') as file:
        json.dump(value,file,indent=2,ensure_ascii=False,allow_nan=False)
        file.write('\n')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('plan',type=Path)
    arg = parser.parse_args()
    spec = read(arg.plan)
    root = Path(__file__).resolve().parents[1]
    base = root.parent / 'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
    lib = base / 'source_snapshot/native/pilot01_readonly.py'
    modspec = importlib.util.spec_from_file_location('original_native_pilot',str(lib))
    api = importlib.util.module_from_spec(modspec)
    modspec.loader.exec_module(api)
    assert os.environ['INTEGRATED_SANDBOX']=='1'
    out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    native = api.Native(SimpleNamespace(native=root/'source_snapshot/native_build/native_static',root=base,config=Path(spec['native_config'])),
        base/'models/frozen_scene/model.xml', root/'configs/native_static_initial.json', out)
    start = native.request('01_start','check')
    assert api.ispass(start['start_valid']) and api.ispass(start['valid'])
    poses = spec['ordered_pose_vectors']
    # The original native query requires two or more rows. Keep the start and endpoint identities distinct.
    position_result = native.request('02_positions','verify_references',reference_positions=[spec['start_q']]+[p['q'] for p in poses])
    route_results = []
    if api.ispass(position_result.get('verified')):
        for i,p in enumerate(poses):
            parameters = dict(goal=p['q'],planning_time_sec=5.0,velocity_scaling=.15,acceleration_scaling=.2)
            if i:
                parameters['anchor_start'] = poses[i-1]['q']
            result = native.request('03_segment_'+str(i),'plan_post_anchor' if i else 'plan',**parameters)
            route_results.append({k:v for k,v in result.items() if k in (
                'goal_valid','start_valid','solved','dense_path_checks','trajectory_valid','retime_success','validity_checks','wall_sec','retimed','dense_rechecked_states','duration_sec','point_count')})
            if not api.ispass(result.get('solved')):
                break
    save(out/'static_native_summary.json', dict(id=spec['id'],ordered_segments=route_results,
        verification=position_result.get('verified'),static_start=start['valid'],endpoint_rows=position_result.get('reference_checks'),
        physics_steps=0,authorizes_motion=False))


if __name__ == '__main__':
    main()

