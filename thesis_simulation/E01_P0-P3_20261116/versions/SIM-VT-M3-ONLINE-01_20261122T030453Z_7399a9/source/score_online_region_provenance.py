"""Optional contact-window same-material-point attribution after actual prediction seal."""
import argparse
import csv
from functools import lru_cache
import importlib.util
import json
from pathlib import Path
import sys

import numpy as np

from analyze_m3_online import SEAL, binary, pinned, ref
from score_contact_coobs import digest, read, require, rows, save, table, stream_rows


def load(root, ledger, name):
    p=root/'source/offline_provenance'/f'{name}.py'
    item=ledger['frozen_sources'][p.relative_to(root).as_posix()]
    require(digest(p)==item['sha256'],'Frozen source classifier library changed')
    spec=importlib.util.spec_from_file_location(name,p)
    module=importlib.util.module_from_spec(spec)
    sys.modules[name]=module
    spec.loader.exec_module(module)
    return module


def current_classifier(root, trial, src, motion, images, sensor, det, needed):
    Base=src.make_classifier(motion)

    class Current(Base):
        def __init__(self):
            # The inherited constructor hard-codes the previous archive and roster.
            # Bind the identical point-identity operations to this run's actual rows instead.
            self.depth_min,self.depth_max=.03,2.
            self.geometry_error=None
            self.v=images
            self.sensor=sensor
            self.references={}
            self.calibrated={}
            self.body={}
            self.exposure_detector=det
            model=root/motion.MODEL_FILE
            self.model_sha256=digest(model)
            self.address,self.faces=motion.bind_faces(model)
            steps={sensor[f]['source_step']:f for f in needed}
            physical={steps[p['source_step']]:p for p in stream_rows(trial/'trajectory.jsonl') if p['source_step'] in steps}
            require(needed<=physical.keys(),'No saved exposure-matched physical state')
            start=read(trial/'start_snapshot.json')
            require(start['state_spec']==8191 and start['model_sha256']==self.model_sha256 and
                    start['qpos'][self.address:self.address+7]==start['carton_free_qpos'],
                    'Unverified target free-joint offset')
            for fid in sorted(needed):
                f,t,v=sensor[fid],physical[fid],images[fid]
                state=np.load(self.parent_file(motion.VISION+f['capture_state_path'],f['capture_state_sha256']),allow_pickle=False)
                q=np.asarray(t['qpos'],dtype=np.float64)
                require(t['state_spec']==8191 and t['model_sha256']==f['capture_model_sha256']==self.model_sha256 and
                        t['run_id']==f['run_id'] and state.dtype==np.float64 and
                        state.ndim==1 and len(q)==15 and state[0]==t['simulation_time_s']==f['source_time_s'] and
                        np.array_equal(state[1:1+len(q)],q) and
                        v['frame_uid']==f['frame_uid'] and v['source_step']==f['source_step'] and
                        v['snapshot_sha256']==f['capture_state_sha256'] and v['valid'] and
                        v['rgb_matches_online'] and v['depth_matches_online'] and
                        v['camera_pose']['rotation_to_base_optical']==f['camera_pose'][motion.ROT],
                       'Exposure, offline visibility, depth convention or material pose not aligned')
                self.body[fid]=(q[self.address:self.address+3],motion.rotation(q[self.address+3:self.address+7]))
                self.calibrated[fid]=motion.axes(f)

        def parent_file(self, path, expected=None):
            require(expected is not None, 'Point attribution source has no frozen identity')
            p=pinned(root,{'path':path,'sha256':expected})
            self.references[path]=expected
            return p

        @lru_cache(maxsize=2)
        def detector(self, frame_id):
            r=self.exposure_detector[frame_id]
            f=self.sensor[frame_id]
            require(f['accepted_detector_anchor'] and r['accepted_detector_anchor'] and r['frame_uid']==f['frame_uid']
                    and r['source_step']==f['source_step'],'Material-point anchor was not a fresh legal detector message')
            mask=r['mask']
            value=np.load(self.parent_file(motion.VISION+mask['path'],mask['sha256']),allow_pickle=False)
            require(value.dtype==bool and value.shape==self.truth(frame_id).shape,'Wrong detector mask geometry')
            return value

    return Current()


def audit(root,trial):
    out=root/'results/coobs'
    seal=read(root/SEAL)
    records=seal['records']
    require(seal['trial']==trial.relative_to(root).as_posix() and
        seal['status']=='ONLINE_STREAMS_SEALED_BEFORE_OFFLINE_SUPERVISION', 'Wrong pred seal')
    for n in ('vision/frames.jsonl','vision/detections.jsonl','trajectory.jsonl'):
        pinned(root,records[n])
    summary=read(root/'supervision/visibility_summary.json')
    require(summary['prediction_stream_sha256']==records['vision/tracking_q1.jsonl']['sha256'],
            'Visibility sealed for another acquisition')
    vis={r['frame_id']:r for r in rows(pinned(root,summary['index']))}
    fs={r['frame_id']:r for r in rows(trial/'vision/frames.jsonl')}
    dd={r['frame_id']:r for r in rows(trial/'vision/detections.jsonl')}
    with (out/'contact_exposure_evaluation.csv').open(encoding='utf-8-sig',newline='') as p:
        scores=list(csv.DictReader(p))
    eligible=[r for r in scores if r['truth_available']=='True' and r['m0_mask_path'] and r['m3_mask_path']
               and r['anchor_frame_id'] not in ('',None)
               and (vis.get(int(r['anchor_frame_id'])) or {}).get('valid')]
    needed={int(r[k]) for r in eligible for k in ('frame_id','anchor_frame_id')}
    output=dict(status='UNAVAILABLE',r3=None,contact_method_rows=len(scores),evaluable_method_rows=0,
        scope='current sealed contact trial, independent same-material-point geometry only',
        previous_source_categories_not_reused=True,supervision_never_an_online_input=True)
    if not needed:
        output['reason']='No matched current contact and legal anchor RGB-D/supervision pair'
        save(out/'contact_region_provenance.json',output)
        return output
    overlay=read(root/'audit/offline_provenance_libraries.json')
    regression=load(root,overlay,'regression_inputs')
    motion=load(root,overlay,'motion_reference')
    algorithm=load(root,overlay,'audit_region_sources')
    try:
        context=current_classifier(root,trial,algorithm,motion,vis,fs,dd,needed)
    except (KeyError,ValueError,RuntimeError,FileNotFoundError) as e:
        output['reason']=str(e)
        save(out/'contact_region_provenance.json',output)
        return output
    target=root/'supervision/contact_region_sources'
    target.mkdir()
    index=[]
    cache={}
    for r in eligible:
        method=r['method']
        f=int(r['frame_id']); anchor=int(r['anchor_frame_id'])
        initial=binary(trial/'vision',dict(path=r['m0_mask_path'],sha256=r['m0_mask_sha256']))
        final=binary(trial/'vision',dict(path=r['m3_mask_path'],sha256=r['m3_mask_sha256']))
        key=(f,anchor,r['m0_mask_sha256'])
        if key not in cache:
            cache[key]=context.classify(f,anchor,initial)
        classified,reasons,count=cache[key]
        mask=final&~initial
        row=dict(method=method,frame_id=f,frame_uid=r['frame_uid'],source_time_s=r['source_time_s'],
          anchor_frame_id=anchor,full_projection_ratio=r['full_projection_ratio'] or None,
          r3_recovery_status='MEASURED' if count['R3_px'] else 'UNVERIFIED_NO_AUTHENTICATED_OPPORTUNITY',
          **count, **{f'{name}_correct_recovered_px':int(np.count_nonzero(mask&(classified==i))) for i,name in
                      enumerate(('R1','R2','R3','unknown'),1)})
        require(sum(row[k] for k in row if k.endswith('_correct_recovered_px'))==int(r['added_correct_px']),
                'Contact origin classes disagree with independent pixel scoring')
        folder=target/f'{f:06d}_{method}.npz'
        with folder.open('xb') as buf:
            np.savez_compressed(buf,mask_class=classified,r3_reason=reasons)
        row.update(origin_map_path=folder.relative_to(root).as_posix(),origin_map_sha256=digest(folder))
        index.append(row)
    table(out/'contact_region_provenance.csv',index)
    totals={}
    for method in ('V1','V2'):
        local=[r for r in index if r['method']==method]
        stats={k:sum(r[k] for r in local) for k in ('R1_px','R2_px','R3_px','unknown_px',
                'R1_correct_recovered_px','R2_correct_recovered_px','R3_correct_recovered_px','unknown_correct_recovered_px')}
        stats['R3_recovery_rate']=stats['R3_correct_recovered_px']/stats['R3_px'] if stats['R3_px'] else None
        stats['exposures_evaluated']=len(local)
        totals[method]=stats
    output.update(status='MEASURED_STRICT_MATERIAL_POINT_SUBSET',evaluable_method_rows=len(index),
        r3=totals if any(i['R3_px'] for i in totals.values()) else None,
        r3_scope='Verified same-material-point opportunities only; missing or unprovable regions stay unknown',
        per_method=totals,index=ref(root,out/'contact_region_provenance.csv'),
        source_references=context.references)
    save(out/'contact_region_provenance.json',output)
    return output


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--trial',type=Path,required=True)
    a=p.parse_args()
    root=a.root.resolve(strict=True)
    actual=(root/a.trial).resolve(strict=True)
    require(root/'raw' in actual.parents,'Scope')
    result=audit(root,actual)
    print(json.dumps({k:v for k,v in result.items() if k!='source_references'},ensure_ascii=False,indent=2))
