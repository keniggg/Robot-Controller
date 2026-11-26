"""Offline identification of the material origin of baseline false negatives."""
import argparse
from collections import Counter
import csv
from functools import lru_cache
import importlib.util
import json
from pathlib import Path

import numpy as np

from regression_inputs import CONTACT, SealedParents, csv_rows, digest, require


MOTION = 'SIM-VT-MOTION-01_20261121T101710Z_6c6d69'
MASK = 'SIM-VT-MASK-PROP-01_20261121T092955Z_b150a4'
BASE = 'predictions/causal/CONTACT__nominal/'
BASE_CONFIG = 'source_snapshot/frozen_visual/tracking_frozen.json'
ROSTER = 'configs/candidate_inputs/CONTACT__nominal.json'
SCORE = 'results/causal_replay_per_frame.csv'
IMPORTED = 'source_snapshot/region_provenance/motion_reference.py'
PROTOCOL = 'configs/region_source_audit.json'
SCRIPT = 'source/audit_region_sources.py'
MAP = 'supervision/region_sources'
FRAME = 'results/region_source_by_frame.csv'
SUMMARY = 'results/region_source_summary.json'
REFERENCES = 'raw_references/region_source_inputs.csv'
SEAL = 'supervision/region_source_seal.json'
R1, R2, R3, UNKNOWN = range(1,5)
XY_FRUSTUM, SCENE_OCCLUSION, SELF_OCCLUSION, Z_FRUSTUM = range(1,5)
TAGS = ('R1_px','R2_px','R3_px','unknown_px')
CAUSES = ('r3_outside_xy_px','r3_scene_occlusion_px','r3_self_occlusion_px','r3_depth_clipped_px')
UNKNOWN_CAUSES = ('unknown_identity_px','unknown_current_surface_px','unknown_anchor_boundary_px',
                  'unknown_anchor_visibility_px','unknown_nonfinite_geometry_px')
WINDOWS = {'CONTACT_all':(0,1012), 'historical_bad_49':(964,1012), 'contact_13':(1000,1012)}
XY_MARGIN = 0.5
INT_CORNERS = np.array([[0,0],[1,0],[0,1],[1,1]], dtype=np.int64)


def read_json(path):
    return json.loads(path.read_bytes())


def save(path, obj):
    with path.open('x',encoding='utf-8') as h:
        json.dump(obj,h,ensure_ascii=False,indent=2,allow_nan=False)
        h.write('\n')


def frozen(root, parents):
    locked={name:digest(root/name) for name in (SCRIPT,IMPORTED)}
    imported=parents.ref(MOTION,'source/motion_reference.py')
    require(locked[IMPORTED]==imported['sha256'],'Imported MOTION geometry differs')
    parent_refs=[parents.ref(MASK,name) for name in (ROSTER,SCORE,BASE_CONFIG,BASE+'causal_rows.jsonl',
                                                    BASE+'causal_replay_receipt.json')]
    parent_refs.append(imported)
    save(root/PROTOCOL,{
        'status':'FROZEN_BEFORE_REGION_SOURCE_CLASSIFICATION','scope':'independent oversight of already sealed MASK-PROP CONTACT',
        'source_refs':parent_refs,'own_source_sha256':locked,
        'population':'visible target AND NOT cumulative MASK-PROP prediction; two methods share the same exposures',
        'class_codes':{'0':'not baseline FN','1':'R1 anchor saw and detector included','2':'R2 anchor saw and detector omitted',
                       '3':'R3 current visible, proven not observable at anchor','4':'unknown'},
        'r3_reason_codes':{'0':'not R3','1':'strict outside anchor XY frustum','2':'closer scene occluder at anchor',
                           '3':'closer different target face at anchor','4':'anchor depth-frustum clip'},
        'current_material_identity':'four verified registered, visible, depth-supported neighbors on one finite patch from frozen visual geometry',
        'R1_R2':'independent same-face registered-depth match at anchor, rigorous projected identity; detector at mapped nearest pixel. On same exposure use exact same-pixel identity with valid depth.',
        'R3':'prove source point projection outside anchor frustum, or finite same-ray neighboring depths closer than projected target face with scene/target support checks',
        'R3_xy_margin_beyond_pixel_center_footprint_px':XY_MARGIN,
        'R3_depth_guard':'MOTION-01 independent depth tolerance; reject unresolved anchor rays, require all four observations closer',
        'full_projection_ratio':'read archived field, keep null; never reconstruct the frame-level ratio from per-material-point projections',
        'independence':'supervision and physical snapshots evaluated only here; never algorithm input or labels for threshold choice',
        'read_only_baseline_predictions':True,'new_mujoco_steps':0,'new_rgbd_renders':0,
    })


def current_motion_reference(root):
    spec=importlib.util.spec_from_file_location('frozen_motion_geometry',root/IMPORTED)
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def write_csv(path, rows):
    with path.open('x',encoding='utf-8-sig',newline='') as h:
        writer=csv.DictWriter(h,rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def make_classifier(frozen_module):
    class SourceClassifier(frozen_module.MotionTruth):
        """Only offline methods may access independent masks and rigid pose."""

        def __init__(self, root, parents, roster, depth_min, depth_max):
            super().__init__(root, parents, roster)
            self.depth_min,self.depth_max=depth_min,depth_max

        @lru_cache(maxsize=128)
        def sensor_support(self, path, sha):
            out=np.load(self.parent_file(frozen_module.VISION+path,sha),allow_pickle=False)
            require(out.dtype==np.bool_ and out.ndim==2,'Depth-support mask not typed')
            return out

        def support(self, frame_id):
            row=self.sensor[frame_id]
            return self.sensor_support(row['support_path'],row['support_sha256'])

        @lru_cache(maxsize=4)
        def projected(self, frame_id):
            m=self.v[frame_id]['projected_mask']
            out=np.load(self.parent_file(m['path'],m['sha256']),allow_pickle=False)
            require(out.dtype==np.bool_ and out.shape==self.truth(frame_id).shape,'Projection mask not typed')
            return out

        def depth_valid(self, frame_id, u, v):
            raw=self.depth(frame_id)[v,u]
            return self.support(frame_id)[v,u] & np.isfinite(raw) & (raw>=self.depth_min) & (raw<=self.depth_max)

        def strict_support_4(self, frame_id, uv):
            height,width=self.truth(frame_id).shape
            inside=np.isfinite(uv).all(axis=1) & (uv[:,0]>=0.) & (uv[:,0]<width-1) & (uv[:,1]>=0.) & (uv[:,1]<height-1)
            grid=np.floor(np.where(inside[:,None],uv,0.)).astype(np.int64)[:,None,:]+INT_CORNERS
            u,v=grid[:,:,0],grid[:,:,1]
            return inside,self.depth_valid(frame_id,u,v).all(axis=1),u,v

        def plane_depth(self, frame_id, candidate_patch, u, v):
            """Intersect each anchor-camera pixel-center ray with the same material plane."""
            K,R,C=self.calibrated[frame_id]
            x,Q=self.body[frame_id]
            axes=np.array([self.faces[i][0] for i in candidate_patch])
            coords=np.array([self.faces[i][1] for i in candidate_patch])
            lo=np.array([self.faces[i][2] for i in candidate_patch])
            hi=np.array([self.faces[i][3] for i in candidate_patch])
            pixels=np.stack((u,v),axis=-1).reshape(-1,2)
            local_origin=(C-x)@Q
            count=len(candidate_patch)
            directions=(frozen_module.rays(pixels,K)@R.T@Q).reshape(count,-1,3)
            along=np.take_along_axis(directions,np.broadcast_to(axes[:,None,None],(count,directions.shape[1],1)),axis=2)[:,:,0]
            nonparallel=np.abs(along)>1e-12
            z=(coords-local_origin[axes])[:,None]/np.where(nonparallel,along,1.)
            face_xyz=local_origin[None,None,:]+directions*z[:,:,None]
            tol=frozen_module.PLANE_TOL_M
            on_face=((face_xyz>=lo[:,None,:]-tol)&(face_xyz<=hi[:,None,:]+tol)).all(axis=2)
            return z,nonparallel & (z>0) & on_face,face_xyz

        def classify(self, frame_id, anchor, mask):
            gt=self.truth(frame_id)
            v,u=np.nonzero(gt & ~mask)
            points=np.stack((u,v),axis=1).astype(np.float64)
            classes=np.full(len(points),UNKNOWN,dtype=np.uint8)
            reveals=np.zeros(len(points),dtype=np.uint8)
            why=np.ones(len(points),dtype=np.uint8)
            if anchor is None or not len(points):
                return self.rasters(gt.shape,u,v,classes,reveals,why)
            if frame_id==anchor:
                good=self.depth_valid(anchor,u,v) & ~self.detector(anchor)[v,u]
                classes[good]=R2
                why[good]=0
                return self.rasters(gt.shape,u,v,classes,reveals,why)
            if self.geometry_error is not None:
                return self.rasters(gt.shape,u,v,classes,reveals,why)

            mapped,patch,marks=self.transport(frame_id,anchor,points)
            _inside,depth_ok,_u,_v=self.strict_support_4(frame_id,points)
            bound=(patch>=0) & depth_ok
            why[:]=2
            why[bound]=5
            ratio_anchor=np.isfinite(mapped).all(axis=1)
            mapped_ok=bound & ratio_anchor
            narrowed=np.flatnonzero(mapped_ok)
            if not len(narrowed):
                return self.rasters(gt.shape,u,v,classes,reveals,why)

            anchor_pixels=mapped[narrowed]
            anchor_patch=patch[narrowed]
            intr=self.sensor[anchor]['camera_intrinsics']
            height,width=self.truth(anchor).shape
            near,far=intr['near_m'],intr['far_m']
            require((height,width)==(intr['height'],intr['width']) and 0<near<far,'Anchor frustum not identified')
            target_z,direct_valid,_=self.plane_depth(anchor,anchor_patch,anchor_pixels[:,0:1],anchor_pixels[:,1:2])
            z=target_z[:,0]
            on_face=direct_valid[:,0] & np.isfinite(z)
            tolerance=frozen_module.DEPTH_TOL_M
            depth_clip=on_face & ((z<near-tolerance)|(z>far+tolerance))
            classes[narrowed[depth_clip]]=R3
            reveals[narrowed[depth_clip]]=Z_FRUSTUM
            why[narrowed[depth_clip]]=0
            ordinary=on_face & (z>=near+tolerance)&(z<=far-tolerance)
            extra=0.5+XY_MARGIN
            outside=(anchor_pixels[:,0]<-extra)|(anchor_pixels[:,0]>width-1+extra)|(
                     anchor_pixels[:,1]<-extra)|(anchor_pixels[:,1]>height-1+extra)
            beyond=ordinary & outside
            classes[narrowed[beyond]]=R3
            reveals[narrowed[beyond]]=XY_FRUSTUM
            why[narrowed[beyond]]=0

            inside,supported,au,av=self.strict_support_4(anchor,anchor_pixels)
            evaluate=ordinary & inside & supported
            why[narrowed[ordinary & ~inside & ~outside]]=3
            why[narrowed[ordinary & inside]]=4
            proven_same=(marks[narrowed]=='REFERENCE_VISIBLE_SAME_RIGID_FACE') & evaluate
            nearest=np.rint(anchor_pixels[proven_same]).astype(np.int64)
            accepted=self.detector(anchor)[nearest[:,1],nearest[:,0]]
            classes[narrowed[proven_same]]=np.where(accepted,R1,R2)
            why[narrowed[proven_same]]=0

            unresolved=evaluate & ~proven_same
            if unresolved.any():
                pu,pv=au[unresolved],av[unresolved]
                local=anchor_patch[unresolved]
                z_pred,plane_ok,_=self.plane_depth(anchor,local,pu,pv)
                z_seen=self.depth(anchor)[pv,pu]
                closer=(plane_ok & (z_seen<z_pred-tolerance)).all(axis=1)
                observed=self.truth(anchor)[pv,pu]
                isolated=self.projected(anchor)[pv,pu].all(axis=1)
                scene=closer & isolated & (~observed).all(axis=1)
                observed_patch,_,_=self.neighborhood(anchor,anchor_pixels[unresolved])
                self_hidden=closer & observed.all(axis=1) & (observed_patch>=0) & (observed_patch!=local)
                out=narrowed[unresolved]
                classes[out[scene|self_hidden]]=R3
                reveals[out[scene]]=SCENE_OCCLUSION
                reveals[out[self_hidden]]=SELF_OCCLUSION
                why[out[scene|self_hidden]]=0
            return self.rasters(gt.shape,u,v,classes,reveals,why)

        @staticmethod
        def rasters(shape,u,v,classes,reveals,why):
            a=np.zeros(shape,dtype=np.uint8)
            b=np.zeros(shape,dtype=np.uint8)
            a[v,u],b[v,u]=classes,reveals
            c=np.bincount(classes,minlength=5)
            d=np.bincount(reveals,minlength=5)
            e=np.bincount(why,minlength=6)
            require(int(c[R3])==int(d[1:].sum()) and int(c[UNKNOWN])==int(e[1:].sum()),'Reason accounting')
            result={k:int(x) for k,x in zip(TAGS,c[1:])}
            result.update({k:int(x) for k,x in zip(CAUSES,d[1:])})
            result.update({k:int(x) for k,x in zip(UNKNOWN_CAUSES,e[1:])})
            return a,b,result
    return SourceClassifier


def aggregate(rows):
    fields=('baseline_fn_px',*TAGS,*CAUSES,*UNKNOWN_CAUSES)
    scopes={}
    for name,(start,end) in WINDOWS.items():
        selected=[r for r in rows if start<=r['frame_id']<=end]
        scopes[name]={}
        for method in ('V1','V2'):
            method_rows=[r for r in selected if r['method']==method]
            scopes[name][method]=dict(exposures=len(method_rows), r3_occurrence_frames=sum(r['R3_px']>0 for r in method_rows),
                                       full_projection_ratio_unknown_frames=sum(r['full_projection_ratio'] is None for r in method_rows),
                                       **{k:sum(r[k] for r in method_rows) for k in fields})
    return scopes


def evaluate(root, parents):
    protocol=read_json(root/PROTOCOL)
    require(protocol['status']=='FROZEN_BEFORE_REGION_SOURCE_CLASSIFICATION','Audit protocol is not frozen')
    for name,sha in protocol['own_source_sha256'].items():
        require(digest(root/name)==sha,'Changed provenance code '+name)
    for ref in protocol['source_refs']:
        parts=Path(ref['path']).parts
        parents.ref(parts[0],Path(*parts[1:]),ref['sha256'])

    receipt=parents.json(MASK,BASE+'causal_replay_receipt.json')
    prior=parents.jsonl(MASK,BASE+'causal_rows.jsonl',receipt['rows_sha256'])
    require(len(prior)==2026 and receipt['status']=='PASS' and not receipt['supervision_loaded'],'MASK-PROP parent prediction receipt')
    scored={(r['method'],int(r['frame_id'])):r for r in csv_rows(parents.path(MASK,SCORE))
            if r['sequence']=='CONTACT' and r['branch']=='nominal'}
    ro=parents.json(MASK,ROSTER)['frames']
    cfg=parents.json(MASK,BASE_CONFIG)
    Classifier=make_classifier(current_motion_reference(root))
    model=Classifier(root,parents,ro,cfg['depth_metric_min_m'],cfg['depth_metric_max_m'])
    rows=[]
    asset_list={}
    latest_anchor=None
    same_method_count=0

    @lru_cache(maxsize=32)
    def mask_with_identity(version,path,sha):
        return np.load(parents.path(version,path,sha),allow_pickle=False)

    for f in range(1013):
        g=ro[f]
        if g['accepted_anchor'] is not None:
            latest_anchor=f
        arrays={}
        computed={}
        per_frame=[]
        require(g['frame_id']==f,'Nonconsecutive formal roster')
        for j,method in enumerate(('V1','V2')):
            p=prior[2*f+j]
            s=scored[method,f]
            require(p['method']==method and p['frame_id']==f and p['frame_uid']==g['frame_uid']==s['frame_uid']
                    and p['source_step']==g['source_step'] and p['delivery_step']==g['delivery_step']
                    and p['source_time_s']==g['source_time_s'] and p['delivery_time_s']==g['delivery_time_s']
                    and p['last_detector_frame_id']==latest_anchor
                    and (p['accepted_anchor'] or None)==(g['accepted_anchor'] or None)
                    and p['q1_state']==s['new_q1_state'] and p['q2_state']==s['new_q2_state'],
                    'Mismatched frame, accepted anchor, or gate status')
            gt=model.truth(f)
            c=p['candidate_mask']
            require(c is not None and s['new_mask_path']==c['path'] and s['new_mask_sha256']==c['sha256'],'Baseline unknown mask')
            base=mask_with_identity(MASK,c['path'],c['sha256'])
            require(base.dtype==np.bool_ and base.shape==gt.shape,'Bad baseline candidate dimensions')
            tp=int((gt & base).sum())
            fp=int((base & ~gt).sum())
            fn=int((gt & ~base).sum())
            iou=tp/(tp+fp+fn)
            require(fn==int(s['new_fn_px']) and fp==int(s['new_fp_px']) and abs(iou-float(s['new_iou']))<1e-12,
                    'Sealed score disagrees with recomputed raster')
            if c['sha256'] not in computed:
                computed[c['sha256']]=model.classify(f,latest_anchor,base)
            classified,reveal,counts=computed[c['sha256']]
            require(sum(counts[x] for x in TAGS)==fn and np.array_equal(classified!=0,gt & ~base),'Labels must partition FNs')
            arrays[method]=classified
            arrays[method+'_r3_reason']=reveal
            r=model.v[f]
            anchor=g if latest_anchor==f else ro[latest_anchor] if latest_anchor is not None else None
            anchor_meta=model.v[latest_anchor] if latest_anchor is not None else {}
            per_frame.append({
                'sequence':'CONTACT','branch':'nominal','method':method,'frame_id':f,'frame_uid':g['frame_uid'],
                'source_step':g['source_step'],'delivery_step':g['delivery_step'],'source_time_s':g['source_time_s'],
                'delivery_time_s':g['delivery_time_s'],'anchor_frame_id':latest_anchor,
                'anchor_frame_uid':None if anchor is None else anchor['frame_uid'],
                'anchor_source_step':None if anchor is None else anchor['source_step'],
                'anchor_delivery_step':None if anchor is None else anchor['delivery_step'],
                'anchor_detector_path':None if anchor is None else anchor['accepted_anchor']['path'],
                'anchor_detector_sha256':None if anchor is None else anchor['accepted_anchor']['sha256'],
                'baseline_mask_path':MASK+'/'+c['path'],'baseline_mask_sha256':c['sha256'],
                'current_rgb_path':g['rgb']['path'],'current_rgb_sha256':g['rgb']['sha256'],
                'current_depth_path':g['depth']['path'],'current_depth_sha256':g['depth']['sha256'],
                'visible_truth_path':CONTACT+'/'+r['visible_mask']['path'],'visible_truth_sha256':r['visible_mask']['sha256'],
                'baseline_iou':iou,'baseline_tp_px':tp,'baseline_fp_px':fp,'baseline_fn_px':fn,
                'q1_state':p['q1_state'],'q2_state':p['q2_state'],'full_projection_ratio':r['fov_coverage_ratio'],
                'projection_ratio_status':'known' if r['fov_coverage_ratio'] is not None else 'unknown',
                'fov_truncated':r['fov_truncated'],'anchor_full_projection_ratio':anchor_meta.get('fov_coverage_ratio'),
                'physical_contact_at_exposure':r['recorded_robot_target_contact'],**counts,
            })
        same_method_count+=int(len(computed)==1)
        relative=f'{MAP}/{f:06d}.npz'
        path=root/relative
        with path.open('xb') as handle:
            np.savez_compressed(handle,**arrays)
        fingerprint=digest(path)
        asset_list[relative]=fingerprint
        for row in per_frame:
            row.update(classification_map_path=relative,classification_map_sha256=fingerprint)
            rows.append(row)
        if f%128==0:
            print(f'checked frame {f}',flush=True)

    require(len(rows)==2026,'Source table coverage')
    for method in ('V1','V2'):
        selected=[r for r in rows if r['method']==method]
        require(sum(r['baseline_iou']>=.5 for r in selected)==964
                and all(r['q1_state']==r['q2_state']=='VALID' for r in selected)
                and [r['frame_id'] for r in selected if r['physical_contact_at_exposure']]==list(range(1000,1013)),
                'Baseline count or gate check')
    write_csv(root/FRAME,rows)
    write_csv(root/REFERENCES,[dict(path_relative_to_versions=k,sha256=v)
                               for k,v in sorted(parents.verified.items())])
    summary={'status':'PASS','scope':'simulation-derived strict offline origin evidence for baseline FN',
             'frame_count':1013,'method_rows':len(rows),'same_raster_V1_V2_frames':same_method_count,
             'positive_material_identity_error':model.geometry_error,
             'method_denominator':'separate correlated methods on the same exposures',
             'counts':aggregate(rows),'verified_archive_assets':len(parents.verified),
             'supervision_used':True,'not_used_by_candidate':True,
             'new_physical_trials':0,'new_mujoco_steps':0,'new_render':0,'new_yolo_calls':0}
    save(root/SUMMARY,summary)
    save(root/SEAL,{'status':'PASS','classification_count':len(asset_list),'source_table_sha256':digest(root/FRAME),
                    'summary_sha256':digest(root/SUMMARY),'reference_table_sha256':digest(root/REFERENCES),
                    'protocol_sha256':digest(root/PROTOCOL),'rasters':asset_list})
    print(json.dumps(summary['counts'],ensure_ascii=False),flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--freeze-only',action='store_true')
    args=parser.parse_args()
    root=args.root.resolve(strict=True)
    parents=SealedParents(root.parent)
    if args.freeze_only:
        frozen(root,parents)
    else:
        evaluate(root,parents)
