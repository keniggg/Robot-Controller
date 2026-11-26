"""Compare the original scene contract with the OBSPOSE-03 initialization actually used by the settling worker."""
from datetime import datetime,timezone
from pathlib import Path
import json
import numpy as np
def inspect(archived,ref,check,old_contract_path,obs_archive,model_hash,obs,parent_native):
    read=lambda p:json.loads(Path(p).read_bytes())
    old=read(old_contract_path);original_scene=read(old['scene']['path'])
    bp=archived(obs_archive,'raw/independent_settled/fixed_fixture_binding.json','actual settling worker fixture binding')
    b=read(bp)
    files={k:ref(b[k],bp,'single-settle '+k) for k in ('before','native_model','worker_model','contract','scene')}
    current=read(files['contract']);scene=read(files['scene']);pp=ref(current['previous_fixture'],files['contract'],'explicit original contract predecessor');spec=ref(current['selected_scene_proof'],files['contract'],'new fixed-mount scene construction proof');src=read(spec)
    snapfile=archived(obs_archive,'raw/independent_settled/physically_settled_initial_state.json','snapshot fixture/scene binding');snap=read(snapfile)
    result=read(archived(obs_archive,'raw/independent_settled/settling_result.json','settling worker actual contract source'))
    dC=sorted(k for k in set(old)|set(current) if old.get(k)!=current.get(k))
    dS=sorted(k for k in set(original_scene)|set(scene) if original_scene.get(k)!=scene.get(k))
    initial_diff=np.asarray(scene['reference_initial_q'])-np.asarray(original_scene['reference_initial_q'])
    semantic_keys=['base_link','observed_support','carton_work_support','allowed_pair','base_to_worktop_min_xy_gap_m','encoded_mount_overlap_m','invariant_policy','invalid_if']
    geom=all(current[k]==old[k] for k in semantic_keys) and current['model']['sha256']==old['model']['sha256']==b['worker_model']['sha256']==model_hash and scene['objects']==original_scene['objects']
    active=(snap['fixture']==result['fixture']==b['contract']==dict(path=str(files['contract']),sha256=b['contract']['sha256']) and current['scene']==b['scene']
        and current['previous_fixture']['sha256']==__import__('hashlib').sha256(Path(old_contract_path).read_bytes()).hexdigest() and snap['source_group_id']==current['source_group_id']==scene['source_group_id']==obs['source_group_id'] and snap['source_step']==obs['source_step']==128 and snap['model_sha256']==obs['model_sha256'])
    dates=lambda s:datetime.fromisoformat(s.replace('Z','+00:00'))
    work_date=datetime.strptime(obs_archive.name.split('_')[1],'%Y%m%dT%H%M%SZ').replace(tzinfo=timezone.utc)
    new_limits=current['authorization_scope']=='single current guarded fixed-reference settling only; no formal trial or hardware authority'
    at_audit=dates(current['expires_utc'])<dates('2026-11-23T05:46:21Z')
    result=dict(original_contract_sha256=current['previous_fixture']['sha256'],original_scene_sha256=old['scene']['sha256'],settling_fixture_binding=b,settling_contract_sha256=b['contract']['sha256'],settling_scene_sha256=b['scene']['sha256'],original_source_group=old['source_group_id'],new_source_group=current['source_group_id'],changed_contract_fields=dC,changed_scene_fields=dS,identical_geometry_fields=semantic_keys,nominal_scene_objects_identical=scene['objects']==original_scene['objects'],source_initial_q_change_rad=initial_diff.tolist(),source_initial_q_change_deg=np.degrees(initial_diff).tolist(),settled_target_z_m=obs['carton_free_qpos'][2],nominal_target_z_m=next(x['transform'][11] for x in scene['objects'] if x['id']=='diagnostic_target'),settling_checkpoint_path=str(snapfile),original_expires_utc=old['expires_utc'],source_issued_utc=current['issued_utc'],source_expires_utc=current['expires_utc'],source_authorization_scope=current['authorization_scope'],expired_before_this_audit=at_audit,carries_current_motion_authority=False,old_contract_scope=old['scope'],path_to_previous_contract=str(pp),fcl_readback_whole_scene_from_settled_source_sha256=parent_native['source_sha256'])
    check('actual_single_settle_fixture_scene_and_scope',active and geom and new_limits and at_audit and dS==['reference_initial_q','source_group_id'] and abs(initial_diff[0]-np.deg2rad(2))<1e-12 and np.all(initial_diff[1:]==0),result)
    return result
