"""Read back archived contrast and candidate evidence without rendering or predicting."""
import argparse
import ast
from collections import Counter
import hashlib
import json
from pathlib import Path
import struct


def ensure(ok,label):
    if not ok:
        raise ValueError(label)


def read(p):
    return json.loads(p.read_bytes())


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as stream:
        for b in iter(lambda:stream.read(1024*1024),b''):
            h.update(b)
    return h.hexdigest()


def npy_mask(path):
    data=path.read_bytes()
    ensure(data[:6]==b'\x93NUMPY','Invalid NPY')
    major=data[6]
    start=10 if major==1 else 12
    n=struct.unpack('<H' if major==1 else '<I',data[8:start])[0]
    header=ast.literal_eval(data[start:start+n].decode('latin1'))
    ensure(not header['fortran_order'] and header['descr'] in ('|b1','|u1','|i1'),
           'Expected integral C-order image mask')
    shape=header['shape']
    img=data[start+n:]
    ensure(len(shape)==2 and len(img)==shape[0]*shape[1],'Mask geometry differs from NPY header')
    return shape, bytes(1 if x else 0 for x in img)


def run(root):
    contrast=root/'configs/p1_contrast_manifest.json'
    frozen=read(contrast)
    cases=frozen['comparisons']
    ensure(len(cases)==frozen['exact_frame_count']==5 and frozen['freeze_before_inference'],'P1 count or freeze differs')
    p1=root/'raw/p1'
    result=read(p1/'p1_result.json')
    iso=read(p1/'isolation_result.json')
    ensure(iso['passed'] and not iso['source_changed'] and not iso['boundary_attempts'] and not iso['import_violations'],
           'P1 isolation does not verify')
    ensure(result['comparison_manifest_sha256']==sha(contrast) and
           result['formal_run_exposures']==result['new_integrations']==result['renders']==0,'P1 counts or lineage differ')
    actual=Counter()
    reproduced=Counter()
    for case in cases:
        r=read(p1/(case['contrast_id']+'.json'))
        ensure(r['frame_id']==case['frame_id'] and r['source_step']==case['source_step']
               and r['run_id']==case['run_id'],'Historical frame identity differs')
        assets=case['assets']
        for ref in assets.values():
            if 'packaged_path' in ref:
                ensure(sha(root/ref['packaged_path'])==ref['sha256'],'Packaged archived original differs')
        ensure(r['bare_rgb_sha256']==assets['rgb']['sha256']==r['current_detector']['input_sha256'],
               'P1 actual detector used a different frame')
        actual[r['current_status']]+=1
        if case['kind']=='hist_positive' and r.get('current_prediction_mask'):
            pred=r['current_prediction_mask']
            p=p1/pred['file']
            ensure(sha(p)==pred['sha256'],'P1 mask digest differs')
            historic=root/assets['prior_prediction_mask']['packaged_path']
            equal=npy_mask(p)==npy_mask(historic)
            ensure(r['historical_mask_exact']==equal,'Recorded exact mask result differs from portable recompute')
            expected=abs(r['confidence_delta'])<1e-6 and r['bbox_matches'] and r['current_status']=='qualified_anchor'
            if equal and expected and r['agrees_with_historical']:
                reproduced['positive']+=1
        elif case['kind']=='pilot02_negative' and r['current_status']=='no_detection':
            ensure(r['current_prediction_mask'] is None,'A no_detection row includes an accepted mask')
            reproduced['negative']+=1
    ensure(reproduced['positive']==result['positive_matches'] and reproduced['negative']==result['negative_matches'],
           'P1 reproduction totals differ')
    evaluated=[]
    stages=root/'results/p2_summary.json'
    p2=read(stages) if stages.is_file() else {'candidates':[]}
    for i,c in enumerate(p2['candidates'],1):
        ensure(c['candidate_id']==f'candidate_{i:02d}','Candidate order differs from frozen prefix')
        cs=c.get('qualification')
        if cs:
            receipt=root/cs['path']
            ensure(sha(receipt)==cs['sha256'],'P2 qualification digest differs')
            state=read(receipt)
            validate=root/c['geometry']['path']
            ensure(sha(validate)==c['geometry']['sha256']==state['native_geometry_sha256'],
                   'P2 native and offline evidence do not join')
            pic=root/c['preview_rgb']['path']
            ensure(sha(pic)==c['preview_rgb']['sha256']==state['raw_rgb_hash'],'P2 raster changed')
            ensure(state['new_mj_steps']==state['ctrl_write_calls']==0 and
                   state['offline_rgb_reproduced'] and state['offline_depth_reproduced'],
                   'P2 scoring not tied to frozen preview')
            if state['mask_iou'] is not None:
                expected=state['intersection_px']/state['union_px']
                ensure(expected==state['mask_iou'],'Wrong P2 mask score')
            qualified=(state['frozen_detection_status']=='qualified_anchor' and
                       state['mask_iou'] is not None and state['mask_iou']>=state['diagnostic_threshold_iou'])
            ensure(qualified==(state['status']=='CANDIDATE_QUALIFIED'),'Candidate score and qualification disagree')
        evaluated.append({'candidate_id':c['candidate_id'],'status':c['status']})
    ensure(len(evaluated)<=3,'Too many candidates')
    if any(x['status']=='CANDIDATE_QUALIFIED' for x in evaluated):
        ensure(evaluated[-1]['status']=='CANDIDATE_QUALIFIED','Screening continued after first qualified candidate')
    attempts=[]
    for p in sorted((root/'raw').glob('physical*')):
        finish=p/'observation_result.json'
        if finish.is_file():
            v=read(finish)
            attempts.append({'attempt':p.name,'steps':v['new_mj_steps'],'ctrl_writes':v['ctrl_write_calls']})
    ensure(sum(x['steps']>0 for x in attempts)<=1,'One physical trial limit exceeded')
    return dict(status='ANCHOR_ARCHIVE_READBACK_PASS',p1_cases=len(cases),historical_positives_reproduced=reproduced['positive'],
                pilot02_negatives_reproduced=reproduced['negative'],p1_actual_status=dict(actual),p2_candidates=evaluated,
                physical_attempts=attempts,new_physical_steps=sum(x['steps'] for x in attempts),
                new_integrations_during_audit=0,new_inference_calls_during_audit=0)


if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--root',type=Path,required=True)
    print(json.dumps(run(a.parse_args().root.resolve()),ensure_ascii=False,indent=2))
