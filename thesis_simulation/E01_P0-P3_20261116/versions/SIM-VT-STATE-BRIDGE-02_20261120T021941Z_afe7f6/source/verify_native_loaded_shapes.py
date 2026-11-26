"""Compare both actual native loaded collision inventories and the observed readback."""
import argparse
from pathlib import Path
import json, struct, hashlib

def read(p):
    return json.loads(p.read_bytes())

def signature(arr):
    return {k:[{x:p[x] for x in ('shape_type','mesh_resource','vertex_count','triangle_count',
                'collision_origin','vertices_local_xyz','triangle_indices')} for p in v]
            for k,v in arr.items()}

def checks(root):
    p='runs/original_state_v3/native_stdout.json'
    q='runs/observed_state/native_stdout.json'
    o=read(root/p)
    a=read(root/q)
    for n in ('runs/original_state_v3/isolation_result.json','runs/observed_state/isolation_result.json'):
        assert read(root/n)['passed']
    assert a['exact_native_state']=='true' and a['left_then_right_satisfies_bounds']=='true' and a['model_left_is_mimic']=='false'
    assert a['collision_bodies'].keys()==o['collision_bodies'].keys()
    l=signature(a['collision_bodies']);r=signature(o['collision_bodies'])
    assert l==r
    # Keep the native decimal strings in the geometry digest.
    mesh={k:[dict(mesh_resource=x['mesh_resource'],vertex_count=int(x['vertex_count']),
                  triangle_count=int(x['triangle_count']),shape_data_sha256=hashlib.sha256(
                  json.dumps(x,separators=(',',':'),sort_keys=True).encode('utf-8')).hexdigest()) for x in v] for k,v in l.items()}
    eq={k:struct.pack('<d',float(a['joint_readback'][k]))==struct.pack('<d',float(a['joint_positions'][k])) for k in a['joint_positions']}
    changed=[k for k in a['link_world_transforms'] if a['link_world_transforms'][k]!=o['link_world_transforms'][k]]
    assert all(eq.values()) and len(eq)==8
    return dict(status='PASS',scope='original native model vs observed-only native model; no proof of global MuJoCo collision geometry equivalence',
           loaded_collision_links=len(l), loaded_collision_shapes=sum(map(len,l.values())),
           same_shapes_origins_vertices_and_faces=True, loaded_shape_hashes=mesh,
           exact_named_readbacks_binary64=eq,observed_satisfies_bounds=True, changed_FK_due_to_original_mimic=changed,
           original_output=dict(path=p,sha256=hashlib.sha256((root/p).read_bytes()).hexdigest()),
           observed_output=dict(path=q,sha256=hashlib.sha256((root/q).read_bytes()).hexdigest()),
           fcl_runs=0)

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root',type=Path,required=True)
    print(json.dumps(checks(ap.parse_args().root),indent=2,ensure_ascii=False))
