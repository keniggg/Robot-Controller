"""Copy only the sealed evidence and operational dependencies used by APPEARANCE-01."""
import hashlib
import json
from pathlib import Path
import shutil
import sys

BASE=Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions')
PILOT=BASE/'SIM-VT-OBS-PILOT-02_20261120T104108Z_44b290'
ANCHOR=BASE/'SIM-VT-ANCHOR-01_20261120T113823Z_7aced4'


def read(p):
    return json.loads(p.read_bytes())


def write(p,d):
    with p.open('x',encoding='utf-8') as f:
        json.dump(d,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda:stream.read(1024*1024),b''):
            h.update(chunk)
    return h.hexdigest()


def stage(root,dest):
    assert dest.parent==BASE and dest.name.startswith('SIM-VT-APPEARANCE-01_')
    for k in ('audit','configs','evidence','figures','models','plans','raw','reports','runs','runtime',
              'source','results','diagnostics','supervision'):
        (root/k).mkdir()
    indexes={r:{p:h for h,p in (x.split(maxsplit=1) for x in (r/'SHA256SUMS').read_text().splitlines())}
        for r in (PILOT,ANCHOR)}
    ledger={}
    def keep(origin,p,out=None):
        inp=origin/p
        new=root/(out or p)
        h=indexes[origin][str(p)]
        assert not inp.is_symlink() and sha(inp)==h,str(inp)
        new.parent.mkdir(parents=True,exist_ok=True)
        with inp.open('rb') as f,new.open('xb') as g:
            shutil.copyfileobj(f,g)
        assert sha(new)==h
        rel=new.relative_to(root).as_posix()
        ledger[rel]={'original':str(inp),'sha256':h}
        return {'path':rel,'sha256':h}
    for p in (PILOT/'models').rglob('*'):
        if p.is_file():
            keep(PILOT,p.relative_to(PILOT))
    for p in ('configs/observation_vision.json','configs/last_applied_reference.json',
            'plans/reference_trajectory.json','plans/native_admission.json','plans/native_trajectory.json',
            'plans/reference_camera_fk.json'):
        keep(PILOT,p)
    for p in ('observed_start.json','historical_fixture_contract.json','historical_nominal_carton_pose.json',
              'settle03_restore_independent_link.json','geometry_envelope.json','settling_policy.json',
              'frozen_observed_scene.json','control_handoff_result.json','control_handoff_acceptance.json',
              'pilot01_preview_summary.json','pilot01_native_independent_readback.json'):
        keep(PILOT,'evidence/'+p)
    pilot_artifacts={'configs/observation_pilot_policy.json':'policy.json',
        'results/acceptance.json':'acceptance.json',
        'results/offline_reconciliation.json':'offline_reconciliation.json',
        'reports/SIM-VT-OBS-PILOT-02_总报告.md':'report.md'}
    raw='raw/physical_attempt_002/'
    for p in ('observation_result.json','isolation_result.json','vision/frames.jsonl','vision/detections.jsonl',
              'start_snapshot.json'):
        pilot_artifacts[raw+p]=Path(p).name
    for src,out in pilot_artifacts.items():
        keep(PILOT,src,'evidence/pilot02/'+out)
    for src in ('configs/p1_contrast_manifest.json','raw/p1/p1_result.json','results/p2_summary.json',
                'results/acceptance.json','reports/SIM-VT-ANCHOR-01_总报告.md'):
        keep(ANCHOR,src,'evidence/anchor01/'+Path(src).name)
    states=[]
    def freeze_state(sid, origin, src_state, original_vision):
        lines=(origin/original_vision/'frames.jsonl').read_bytes().splitlines()
        frame=json.loads(lines[0])
        assert frame['frame_id']==0 and frame['camera_id']=='unknown_rgbd'
        src=read(origin/src_state)
        assert src['source_step']==frame['source_step']==228 and src['simulation_time_s']==frame['source_time_s']
        assert len(src['state'])==146
        path='evidence/static_sources/'+sid
        e=keep(origin,src_state,path+'/state.json')
        rgb=keep(origin,str(Path(original_vision)/frame['rgb_path']),path+'/baseline.png')
        depth=keep(origin,str(Path(original_vision)/frame['depth_path']),path+'/baseline_depth.npy')
        assert rgb['sha256']==frame['rgb_sha256'] and depth['sha256']==frame['depth_sha256']
        keep(origin,str(Path(original_vision)/'frames.jsonl'),path+'/baseline_frames.jsonl')
        states.append(dict(id=sid,**e,baseline_rgb=rgb,baseline_depth=depth,source_step=228,
            simulation_time_s=src['simulation_time_s'],source_run_id=frame['run_id'],
            physical_source_group_id=src['source_group_id'],diagnostic_only=sid!='D0'))
    freeze_state('D0',PILOT,'evidence/observed_start.json',raw+'vision')
    for n in ('01','02'):
        sid='D'+str(int(n))
        folder='raw/p2_candidate_'+n
        freeze_state(sid,ANCHOR,folder+'_geometry/candidate_state.json',folder+'_preview/vision')
        for p in (folder+'_geometry/candidate_geometry_receipt.json',folder+'_score/candidate_qualification.json'):
            keep(ANCHOR,p,'evidence/static_sources/'+sid+'/'+Path(p).name)
    assert states[0]['sha256']==sha(root/'evidence/observed_start.json')==read(root/'plans/native_admission.json')['source_sha256']
    reference=sha(root/'plans/reference_trajectory.json')
    assert reference=='a9ea47ddf345f25a30705c15283221d96a8434e398e85a6a27dc2e0324f3e99f'
    assert read(root/'plans/native_admission.json')['reference_sha256']==reference
    assert read(root/'evidence/anchor01/p1_result.json')['status']=='P1_CONTRASTS_PASS'
    assert read(root/'evidence/pilot02/observation_result.json')['physical_component_completed']
    for p in ('bootstrap_observation_pilot.py','make_windows_handoff.py','audit_observation_vision_pilot02.py',
              'audit_observation_archive.py','audit_observation_physics.py'):
        keep(PILOT,'source/'+p)
    keep(ANCHOR,'source/run_anchor_contrasts.py','source_snapshot/run_anchor_contrasts.py')
    work=root/'source/worktree'
    shutil.copytree(PILOT/'source/worktree',work,symlinks=True,ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
    for name in ('a_physics_worker.py','observation_pilot_vision.py','research_observation_pilot.py'):
        pos='source/worktree/simulation_validation/'+name
        assert sha(root/pos)==indexes[PILOT][pos]
        keep(PILOT,pos,'source_snapshot/pilot02_original/'+name)
    conf=work/'.runtime/experiment_storage.json'
    assert not conf.is_symlink()
    storage=read(conf)
    storage['backends']['ssd'].update(experiment_root=str(dest),archive_root=str(dest/'archive_placeholder'),
        ros_log_root=str(dest/'ros'),maintenance_root=str(dest/'raw'))
    conf.write_text(json.dumps(storage,ensure_ascii=False,indent=2)+'\n')
    cfg=read(root/'configs/observation_vision.json')
    for name,ref in cfg['dependencies'].items():
        path=Path(ref['path'])
        assert sha(path)==ref['sha256'],name
    write(root/'configs/diagnostic_state_sources.json',dict(states=states,source_timing='exact archived clock',
        physical_origin='PILOT-02 D0; D1 and D2 independent diagnostic snapshots only'))
    write(root/'audit/locked_inputs.json',ledger)
    prior=read(root/'evidence/anchor01/p1_contrast_manifest.json')
    hist=[x for x in prior['comparisons'] if x['kind']=='hist_positive']
    assert len(hist)==2 and all(x['historical_appearance']['used_support_rgba']==[0,0,0,1] for x in hist)
    write(root/'evidence/historical_controls.json',dict(anchors_reproduced=2,calls_in_this_task=0,
        historical_used_rgba=[0,0,0,1],evidence_path='evidence/anchor01/p1_result.json',
        manifest_sha256=sha(root/'evidence/anchor01/p1_contrast_manifest.json'),
        roles='Archived P1 reproduced frozen detector controls. No current-scene anchor is inferred.'))


if __name__=='__main__':
    stage(*(Path(x) for x in sys.argv[1:]))
