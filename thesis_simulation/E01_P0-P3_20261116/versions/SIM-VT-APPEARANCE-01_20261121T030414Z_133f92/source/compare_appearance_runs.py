"""Compare only actual completed common states and exposure steps of the two branches."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import struct
import csv


def digest(p):
    h=sha256()
    with p.open('rb') as f:
        for chunk in iter(lambda:f.read(1024*1024),b''):
            h.update(chunk)
    return h.hexdigest()


def read(p):
    return json.loads(p.read_bytes())


def rows(p):
    return [json.loads(line) for line in p.read_bytes().splitlines() if line.strip()]


def bits(values):
    return struct.pack('<'+'d'*len(values),*values)


def save(p,x):
    with p.open('x',encoding='utf-8') as f:
        json.dump(x,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')


def compare(root, black, gray, out):
    b=read(black/'observation_result.json')
    g=read(gray/'observation_result.json')
    locked=read(root/'evidence/pilot02/observation_result.json')
    assert digest(gray/'observation_result.json')==digest(root/'evidence/pilot02/observation_result.json') and g==locked
    assert b['model_sha256']==g['model_sha256'] and b['source_snapshot']['sha256']==g['source_snapshot']['sha256']
    assert b['commanded_references']['sha256']==g['commanded_references']['sha256']
    for d,r in ((black,b),(gray,g)):
        assert digest(d/'trajectory.jsonl')==r['trajectory']['sha256']
    b_steps=rows(black/'trajectory.jsonl')
    g_steps=rows(gray/'trajectory.jsonl')
    g_idx={r['source_step']:r for r in g_steps}
    keys=('qpos','qvel','ctrl')
    compared=[]
    for one in b_steps:
        two=g_idx.get(one['source_step'])
        if two is None:
            continue
        e={k:bits(one[k])==bits(two[k]) for k in keys}
        cam_p=bits(one['camera_world_pos_m'])==bits(two['camera_world_pos_m'])
        cam_r=bits(sum(one['camera_world_rotation_3x3'],[]))==bits(sum(two['camera_world_rotation_3x3'],[]))
        compared.append(dict(source_step=one['source_step'],
             time_equal_bitwise=bits([one['simulation_time_s']])==bits([two['simulation_time_s']]),
             applied_reference_equal=one['applied_reference_index']==two['applied_reference_index'],
             robot_target_contact_equal=one['actual_robot_target_contact']==two['actual_robot_target_contact'],
             active_support_equal=one['active_support']==two['active_support'],
             **e,camera_position_bitwise_equal=cam_p,camera_rotation_bitwise_equal=cam_r))
    b_index=black/'vision/frames.jsonl'
    g_index=gray/'vision/frames.jsonl'
    ref=read(root/'audit/locked_inputs.json')['evidence/pilot02/frames.jsonl']
    assert digest(g_index)==ref['sha256']==digest(root/'evidence/pilot02/frames.jsonl')
    bf=rows(b_index)
    gf=rows(g_index)
    g_by_source={r['source_step']:r for r in gf}
    paired=[]
    for rgb in bf:
        old=g_by_source.get(rgb['source_step'])
        if old is None:
            continue
        step=next((r for r in compared if r['source_step']==rgb['source_step']),None)
        same=step is not None and all(v for k,v in step.items() if k!='source_step')
        row=dict(source_step=rgb['source_step'],black_frame=rgb['frame_id'],gray_frame=old['frame_id'],
             capture_state_sha_equal=rgb['capture_state_sha256']==old['capture_state_sha256'],
             depth_npy_sha_equal=rgb['depth_sha256']==old['depth_sha256'],
             rgb_png_sha_equal=rgb['rgb_sha256']==old['rgb_sha256'],
             time_equal_bitwise=bits([rgb['source_time_s']])==bits([old['source_time_s']]),
             camera_pose_equal=rgb['camera_pose']==old['camera_pose'],
             black_detection_status=rgb['detection_status'],gray_detection_status=old['detection_status'])
        row['same_state_appearance_pair']=same and row['capture_state_sha_equal'] and row['time_equal_bitwise'] and row['camera_pose_equal']
        paired.append(row)
    for filename,items in [('gray_black_physical_comparison.csv',compared),('gray_black_exposure_comparison.csv',paired)]:
        if items:
            with (out/filename).open('x',encoding='utf-8',newline='') as f:
                w=csv.DictWriter(f,fieldnames=list(items[0]))
                w.writeheader();w.writerows(items)
    save(out/'gray_black_comparison.json',dict(status='ACTUAL_BRANCH_READBACK_COMPLETE',
        comparison_matches_step_reference_and_full_snapshot=True,
        physical_common_steps=len(compared),exposure_common_source_steps=len(paired),new_mj_steps_in_comparison=0,
        black_physical_steps=b['new_mj_steps'],gray_physical_steps=g['new_mj_steps'],
        bitwise_equal_physical_boundaries=sum(all(v for k,v in r.items() if k!='source_step') for r in compared),
        black_exposures=len(bf),gray_exposures=len(gf),
        same_state_exposure_pairs=sum(x['same_state_appearance_pair'] for x in paired),
        bitwise_equal_depth_pairs=sum(x['depth_npy_sha_equal'] for x in paired),
        exact_rgb_pairs=sum(x['rgb_png_sha_equal'] for x in paired),
        exact_scope='Equality evaluated on common executed boundaries. Pairs require archived full integration state hash.'))
    

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('root','black','gray','output'):
        p.add_argument('--'+name,type=Path,required=True)
    a=p.parse_args()
    compare(a.root,a.black,a.gray,a.output)
