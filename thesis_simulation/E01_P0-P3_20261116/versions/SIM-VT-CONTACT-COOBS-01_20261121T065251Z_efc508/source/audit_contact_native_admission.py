"""Portable readback of every originally checked arm reference in the approach."""
import argparse
import hashlib
import json
from pathlib import Path
import struct


def content(path):
    return json.loads(path.read_bytes())


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def floats(values):
    return struct.pack(f'<{len(values)}d',*map(float,values))


def check(root):
    out=root/'plans/approach'
    native=content(out/'native_admission.json')
    assert native['status']=='PASS'
    assert native['reference_sha256']==sha(out/'reference_trajectory.json')
    assert native['scenario_plan_sha256']==sha(out/'scenario_plan.json')
    assert native['path_sha256']==sha(out/'native_trajectory.json')
    assert native['reference_camera_fk_sha256']==sha(out/'reference_camera_fk.json')
    assert native['source_sha256']==sha(root/'evidence/observed_start.json')
    assert native['model_sha256']==sha(root/'models/frozen_scene/model.xml')
    tr=content(out/'reference_trajectory.json')
    refs=tr['samples']
    assert len(refs)==native['checked_reference_count']==tr['steps']+1
    exact_bounds={}
    query_checks=0
    for batch in native['references_verified_batches']:
        place=out/batch['directory']
        a=place/(batch['name']+'_request.json')
        b=place/(batch['name']+'_result.json')
        assert sha(a)==batch['request_sha256'] and sha(b)==batch['result_sha256']
        request,result=content(a),content(b)
        assert request['operation']=='verify_references' and request['source_sha256']==native['source_sha256']
        assert result['source_sha256']==native['source_sha256']
        assert result['verified'] in (True,'true') and result['hardware_connected'] in (False,'false')
        expected=refs[batch['first_reference_step']:batch['last_reference_step']+1]
        assert len(expected)==batch['rows']==len(request['reference_positions'])==len(result['reference_checks'])
        for i,(p,q,r) in enumerate(zip(expected,request['reference_positions'],result['reference_checks'])):
            assert floats(p['arm_position_rad'])==floats(q)==floats(r['positions'])
            assert int(r['step'])==i and r['valid'] in (True,'true')
            distances=float(r['world_distance_m']),float(r['self_distance_m'])
            assert min(distances)>0
            step=p['step']
            assert step==i+batch['first_reference_step']
            if step in exact_bounds:
                assert exact_bounds[step]==distances
            exact_bounds[step]=distances
        query_checks+=len(expected)
    assert set(exact_bounds)==set(range(len(refs)))
    min_world=min(value[0] for value in exact_bounds.values())
    min_self=min(value[1] for value in exact_bounds.values())
    assert min_world==native['min_world_distance_m'] and min_self==native['min_self_distance_m']
    original=json.loads((out/'isolation_result.json').read_bytes())
    assert original['passed'] and not any(original[k] for k in ('source_changed','import_violations','boundary_attempts'))
    return dict(status='NATIVE_CONTACT_APPROACH_EXACT_DISCRETE_READBACK_PASS',
                selected_candidate=native['chosen_candidate'],scenario_sha256=native['scenario_plan_sha256'],
                distinct_reference_boundaries=len(exact_bounds),native_reference_rows_including_shared_endpoints=query_checks,
                separate_batches=len(native['references_verified_batches']),
                min_world_distance_m=min_world,min_self_distance_m=min_self,
                exact_path_reference_sha256=native['reference_sha256'],physics_steps=0,control_writes=0,
                scope='2 ms discrete motion checkpoints, observed open fingers, measured wrist camera model')


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root',required=True,type=Path)
    print(json.dumps(check(ap.parse_args().root),indent=2))
