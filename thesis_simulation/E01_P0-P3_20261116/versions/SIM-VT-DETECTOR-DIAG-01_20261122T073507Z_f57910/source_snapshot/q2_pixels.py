"""Rebuild frozen detector-only Lab references and verify the archived per-pixel M3/Q2 evidence."""
import csv
import hashlib
import json
import sys
from pathlib import Path
import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
PARENT=ROOT.parent/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
VIS=PARENT/'raw/contact_attempt_001/vision'
OUT=ROOT/'results/q2'
def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
def save(path,data):
    path.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def csvout(path,rows):
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0])); w.writeheader();w.writerows(rows)
def readj(path):
    return json.loads(path.read_bytes())
def consume(path,where):
    with path.open() as f:
        return [r for l in f if where(r:=json.loads(l))]
def main():
    OUT.mkdir(exist_ok=True,parents=True)
    srcs={}
    parent_hashes={}
    for l in (PARENT/'SHA256SUMS').read_text().splitlines():
        digest,name=l.split('  ',1);parent_hashes[name]=digest
    def checked(p,h=None):
        n=p.relative_to(PARENT).as_posix()
        if n not in srcs:
            srcs[n]=sha(p)
            assert srcs[n]==parent_hashes[n],n
        assert h is None or h==srcs[n]
        return p
    def npref(r):
        return np.load(checked(VIS/r['path'],r['sha256']),allow_pickle=False)
    subset=readj(ROOT/'configs/fixed_exposures.json')
    ids=set(subset['positive_reference_ids']+subset['negative_reference_ids'])
    deps=readj(checked(PARENT/'configs/m3_online_dependencies.json'))['dependencies']
    def src(k):
        return checked(PARENT/deps[k]['path'],deps[k]['sha256'])
    sys.path.insert(0,str(src('q2').parent));src('region')
    import region_support_q2 as q2
    import region_recovery as rr
    cfg=readj(src('q2_config')); settings=readj(src('recovery_config'))['parameters']
    cv2.setNumThreads(1)
    rows=consume(checked(VIS/'tracking_q1.jsonl'),lambda r:r['frame_id'] in ids)
    anchor_ids={r['m3_anchor']['frame_id'] for r in rows}
    frames={r['frame_id']:r for r in consume(checked(VIS/'frames.jsonl'),lambda r:r['frame_id'] in ids|anchor_ids)}
    detectors={r['frame_id']:r for r in consume(checked(VIS/'detections.jsonl'),lambda r:r['frame_id'] in anchor_ids)}
    def image(i):
        f=frames[i]
        return cv2.imread(str(checked(VIS/f['rgb_path'],f['rgb_sha256'])),cv2.IMREAD_COLOR)
    refs={};metadata={}
    for a in sorted(anchor_ids):
        det=detectors[a]
        assert det['accepted_detector_anchor'] and det['status']=='qualified_anchor'
        ref=q2.RegionSupportQ2(cfg)
        stats=ref.anchor(image(a),npref(det['mask']))
        assert stats['anchor_status']=='REFERENCE_AVAILABLE'
        np.savez_compressed(OUT/f'lab_reference_f{a}.npz',target=ref.target,context=ref.context)
        refs[a]=ref
        metadata[a]=dict(stats,frame_uid=det['frame_uid'],rgb_sha256=frames[a]['rgb_sha256'],mask_sha256=det['mask']['sha256'],
                         histogram_path=f'results/q2/lab_reference_f{a}.npz')
    results=[]
    learned={}
    for r in rows:
        i=r['frame_id']; method=r['method'];a=r['m3_anchor']['frame_id'];ref=refs[a]
        assert a<=i and frames[a]['delivery_step']<=r['source_step']
        rgb=image(i); frame=frames[i]
        m0=npref(r['base_mask']);m3=npref(r['m3_mask'])
        depth=np.load(checked(VIS/frame['depth_path'],frame['depth_sha256']),allow_pickle=False)
        support=np.load(checked(VIS/frame['support_path'],frame['support_sha256']),allow_pickle=False)
        layers,_=rr.recover(m0,rgb,depth,support,frame,ref,settings,r['m3_update'])
        with npref(r['m3_support']) as recorded:
            for label in recorded.files:
                assert np.array_equal(recorded[label],layers[label])
        assert np.array_equal(m0|layers['joint'],m3)
        assert np.array_equal(layers['joint'],layers['appearance']&layers['geometry'])
        q=ref.evaluate(rgb,m3)
        assert q==r['q2_features'],(i,method,q,r['q2_features'])
        assert ref.evaluate(rgb,m0)==r['m0_shadow']['q2_features']
        enc=q2.lab_bins(rgb,ref.n);target=ref.target[enc];ctx=ref.context[enc]
        v=np.full(m3.shape,3,dtype=np.uint8)
        v[(target>0)&(target>=ref.odds*ctx)]=1;v[(ctx>0)&(ctx>=ref.odds*target)]=2
        vmask=np.where(m3,v,0).astype('uint8')
        name=f'{i:04d}_{method}'
        np.savez_compressed(OUT/(name+'.npz'),m0=m0,m3=m3,appearance=layers['appearance'],geometry=layers['geometry'],
             joint=layers['joint'],search=layers['search'],votes_within_m3=vmask)
        if i not in learned:
            np.savez_compressed(OUT/f'fixed_reference_likelihood_classes_f{i}.npz',classes=v)
            learned[i]=True
        search_n=int(layers['search'].sum()); app_n=int(layers['appearance'].sum())
        n,labels,stats,_=cv2.connectedComponentsWithStats(layers['appearance'].astype('uint8'),connectivity=8)
        votes=np.bincount(vmask[m3],minlength=4).tolist()
        m3_n=int(m3.sum())
        for j,k in enumerate(['supported_target_fraction','supported_context_fraction','unassigned_fraction'],1):
            assert abs(q[k]-votes[j]/m3_n)<1e-12
        results.append(dict(frame_id=i,frame_uid=r['frame_uid'],method=method,source_step=r['source_step'],sim_s=r['source_time_s'],
            reference_frame=a,reference_age_s=(r['source_step']-frames[a]['source_step'])*.002,
            q1=r['q1_state'],q1_reason=r['q1_reason'],q2=r['q2_state'],q2_reason=r['q2_reason'],q2_reference_status=q['anchor_status'],
            m3_update=r['m3_update'],m0_px=int(m0.sum()),m3_px=m3_n,search_px=search_n,appearance_support_px=app_n,
            geometry_support_px=int(layers['geometry'].sum()),intersection_px=int(layers['joint'].sum()),
            appearance_fraction_of_tested_search=app_n/search_n if search_n else None,
            appearance_component_count=n-1,appearance_largest_component_px=int(stats[1:,cv2.CC_STAT_AREA].max()) if n>1 else 0,
            q2_target_px=votes[1],q2_context_px=votes[2],q2_unknown_px=votes[3],q2_target_fraction=q['supported_target_fraction'],
            q2_context_fraction=q['supported_context_fraction'],q2_unknown_fraction=q['unassigned_fraction'],
            strict_majority_votes_needed=m3_n//2+1,target_votes_short=max(0,m3_n//2+1-votes[1]),
            independent_reference_pixel_audit=f'results/q2/{name}.npz'))
    csvout(ROOT/'contact_q2_pixel_audit.csv',results);save(OUT/'reference_identity.json',metadata)
    save(OUT/'pixel_reconstruction_receipt.json',dict(frames=len(ids),rows=len(results),references=sorted(anchor_ids),
         methods=['V1','V2'],all_m0_m3_q2_and_outer_support_exact=True,cv2=cv2.__version__,input_hashes=srcs,
         supervised_inputs=0))
if __name__=='__main__':
    main()
