"""Generate offline-only visibility masks from sealed captured actual states."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import os
import sys


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):
            h.update(block)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def mod(name,path,digest=None):
    require(digest is None or sha(path)==digest,'SUPERVISOR_SOURCE_CHANGED')
    spec=importlib.util.spec_from_file_location(name,str(path))
    module=importlib.util.module_from_spec(spec)
    sys.modules[name]=module
    spec.loader.exec_module(module)
    return module


def asset(root,path,digest):
    p=(root/path).resolve(strict=True)
    require(root in p.parents and sha(p)==digest, 'SEALED_RAW_ASSET_MISMATCH: '+str(path))
    return p


def rows(path):
    with path.open(encoding='utf-8') as f:
        return [json.loads(line) for line in f]


def pupil(root,trial,dest,shard,shards):
    require(os.environ.get('INTEGRATED_SANDBOX')=='1','SUPERVISION_NEEDS_ORIGINAL_ISOLATION')
    require((trial/'isolation_result.json').is_file(),'RUN_NOT_SEALED')
    seal=read(trial/'isolation_result.json')
    require(seal['sandbox']['private_namespace_verified'] and not any(
           seal[k] for k in ('source_changed','import_violations','boundary_attempts')),'UNSEALED_RAW_TRIAL')
    worker=read(trial/'observation_result.json')
    online=trial/'vision'
    completed=rows(online/'frames.jsonl')
    require(sum(row['consumer_completed'] for row in completed)==worker['complete_visual_capture_calls'],
            'FRAMES_DO_NOT_MATCH_WORKER')
    vision_path=root/'source/worktree/simulation_validation/observation_pilot_vision.py'
    config_path=root/'configs/observation_vision.json'
    v=mod('contact_offline_vision_bootstrap',vision_path)
    config=v.prepare_vision_runtime(config_path)
    v.use_local_caches(dest)
    import cv2
    import mujoco as mj
    import numpy as np
    from simulation_validation.appearance_support import WorktopAppearance
    renderer_id=config['dependencies']['renderer']
    renderer=mod('contact_frozen_renderer',Path(renderer_id['path']),renderer_id['sha256'])
    path=root/'models/frozen_scene/model.xml'
    require(sha(path)==config['model_sha256'] and mj.__version__==config['mujoco_version'],
            'SUPERVISION_WRONG_MODEL')
    m=mj.MjModel.from_xml_path(str(path))
    d=mj.MjData(m)
    cap=renderer.Capture(mj,m,d,cv2)
    sys.path.insert(0,str(root/'source_snapshot/native'))
    from reappear_geometry import Projector
    projector=Projector(mj,np,m,path)
    appearance=WorktopAppearance(cap,root/'configs/appearances/D.json',path,renderer_id['path'])
    if shard==0:
        boundary=read(root/'plans/approach/reappearance_gate.json')['continue_approach_step']+worker['source_step']
        with (dest/'actual_excursion_geometry_2ms.jsonl').open('x',encoding='utf-8') as trace:
            with (trial/'trajectory.jsonl').open(encoding='utf-8') as physics_rows:
                for line in physics_rows:
                    row=json.loads(line)
                    if row['source_step']>boundary:
                        break
                    d.qpos[:]=row['qpos']
                    mj.mj_kinematics(m,d)
                    mj.mj_comPos(m,d)
                    mj.mj_camlight(m,d)
                    proof=projector.sample(d)
                    trace.write(json.dumps(dict(source_step=row['source_step'],time_s=row['simulation_time_s'],
                        geometry_state=proof['geometry_state'],fov_ratio=proof['fov_ratio'],
                        exterior_gap_px=proof['exterior_gap_px']),allow_nan=False,separators=(',',':'))+'\n')
    selected={frame['source_step'] for frame in completed[shard::shards]}
    physics={}
    with (trial/'trajectory.jsonl').open(encoding='utf-8') as stream:
        for line in stream:
            row=json.loads(line)
            if row['source_step'] in selected:
                physics[row['source_step']]={key:row[key] for key in
                    ('simulation_time_s','actual_robot_target_contact','active_support')}
    require(set(physics)==selected,'SUPERVISOR_PHYSICAL_STEP_INDEX_INCOMPLETE')
    (dest/'visible').mkdir()
    (dest/'projected').mkdir()
    compared=misses=excluded=0
    outfile=dest/'frames.jsonl'
    try:
        with outfile.open('x',encoding='utf-8',buffering=1) as stream:
            for frame in completed[shard::shards]:
                fid=frame['frame_id']
                excluded+=int(not frame['consumer_completed'])
                trace=physics[frame['source_step']]
                require(trace['simulation_time_s']==frame['source_time_s'],'EXPOSURE_CLOCK_MISMATCH')
                state=np.load(asset(online,frame['capture_state_path'],frame['capture_state_sha256']),allow_pickle=False)
                mj.mj_setState(m,d,state,mj.mjtState.mjSTATE_INTEGRATION)
                mj.mj_kinematics(m,d)
                mj.mj_comPos(m,d)
                mj.mj_camlight(m,d)
                require(frame['appearance']['scene_worktop_rgba']==appearance.expected and
                        frame['appearance']['config_sha256']==appearance.identity['config_sha256'],
                        'SEALED_RGBA_MISMATCH')
                appearance.before_render()
                geometry=projector.sample(d)
                rgb,depth,_,projected,visible,meta=cap.capture()
                raw=cv2.imread(str(asset(online,frame['rgb_path'],frame['rgb_sha256'])),cv2.IMREAD_COLOR)
                raw_depth=np.load(asset(online,frame['depth_path'],frame['depth_sha256']),allow_pickle=False)
                rgb_exact=np.array_equal(cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR),raw)
                depth_exact=np.array_equal(depth,raw_depth,equal_nan=True)
                ids={}
                for name,pixels in (('visible',visible),('projected',projected)):
                    state_path=dest/name/f'{fid:06d}.npy'
                    with state_path.open('xb') as f:
                        np.save(f,pixels.astype(bool),allow_pickle=False)
                    ids[name+'_mask']={'path':state_path.relative_to(root).as_posix(),'sha256':sha(state_path)}
                evident=dict(frame_id=fid,frame_uid=frame['frame_uid'],source_group_id=worker['source_group_id'],
                    source_step=frame['source_step'],sim_time_s=frame['source_time_s'],source_time_s=frame['source_time_s'],
                    snapshot_sha256=frame['capture_state_sha256'],appearance_config_sha256=appearance.identity['config_sha256'],
                    rgb_matches_online=rgb_exact,depth_matches_online=depth_exact,valid=rgb_exact and depth_exact,
                    phase=frame['phase'],consumer_completed=frame['consumer_completed'],visibility_scope='simulation-derived visibility; ground truth for offline evaluation only',
                    recorded_robot_target_contact=trace['actual_robot_target_contact'],recorded_active_support=trace['active_support'],
                    box_skin_fov_geometry=geometry,**meta,**ids)
                stream.write(json.dumps(evident,ensure_ascii=False,allow_nan=False)+'\n')
                compared+=1
                misses+=int(not (rgb_exact and depth_exact))
    finally:
        cap.close()
    receipt=dict(status='VISIBILITY_SHARD_COMPLETE',shard_id=shard,shard_count=shards,compared=compared,
        mismatched=misses,incomplete_frames=excluded,index={'path':outfile.relative_to(root).as_posix(),'sha256':sha(outfile)},
        prediction_stream_sha256=sha(online/'tracking_q1.jsonl'),original_physics_steps_added=0,new_inference_calls=0)
    (dest/'visibility_receipt.json').write_text(json.dumps(receipt,indent=2)+'\n',encoding='utf-8')


if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--root',type=Path,required=True)
    a.add_argument('--trial',type=Path,required=True)
    a.add_argument('--shard',type=int,required=True)
    a.add_argument('--shards',type=int,required=True)
    p=a.parse_args()
    assert 0<=p.shard<p.shards<=4
    pupil(p.root.resolve(strict=True),p.trial.resolve(strict=True),
          Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve(strict=True),p.shard,p.shards)
