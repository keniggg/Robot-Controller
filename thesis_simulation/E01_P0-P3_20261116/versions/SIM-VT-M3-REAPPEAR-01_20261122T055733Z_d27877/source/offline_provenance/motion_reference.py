"""Offline same-material-point reference using sealed rigid proxy, axial depth and camera poses."""
from functools import lru_cache
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from regression_inputs import CONTACT, digest, jsonl, require


# Evaluation-only guard bands: bind points to the measured planar patches and
# exclude silhouettes/occlusions. They never influence correspondence selection.
PLANE_TOL_M = 0.000010
PAIR_SURFACE_TOL_M = 0.000020
DEPTH_TOL_M = 0.000020
MODEL_FILE = 'models/frozen_scene/model.xml'
RAW = 'raw/contact_attempt_001/'
VISION = RAW+'vision/'
VISIBILITY = 'supervision/visible_frames.jsonl'
TRAJ = RAW+'trajectory.jsonl'
CAPTURE_SOURCE = 'source/worktree/simulation_validation/observation_pilot_vision.py'
STATE_SOURCE = 'source/worktree/simulation_validation/research_contact_coobs.py'
ROT = 'R_world_from_optical'


def rotation(quaternion):
    q=np.asarray(quaternion,dtype=np.float64)
    require(q.shape==(4,) and np.isfinite(q).all() and abs(np.linalg.norm(q)-1)<1e-8,
            'Invalid archived rigid body quaternion')
    w,x,y,z=q/np.linalg.norm(q)
    return np.array([
        [1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)],
    ],dtype=np.float64)


def bind_faces(model):
    """The rigid visible proxy is one box plus one coplanar single-bone skin."""
    graph=ET.parse(model).getroot()
    body=graph.find('./worldbody/body[@name="diagnostic_target"]')
    require(body is not None and body.find('./freejoint[@name="diagnostic_target_free"]') is not None,
            'Bound freejoint must be directly in world')
    world=graph.find('./worldbody')
    address=0
    found=False
    for node in world.iter():
        if node.tag=='freejoint':
            if node.get('name')=='diagnostic_target_free':
                found=True
                break
            address+=7
        if node.tag=='joint':
            address+={'hinge':1,'slide':1,'ball':4,'free':7}[node.get('type','hinge')]
    require(found and address==8,'Frozen source model freejoint address unexpected')
    box=body.find('./geom[@name="carton_side_proxy"]')
    require(box is not None and box.get('type')=='box' and box.get('group')=='4' and
            not any(box.get(k) is not None for k in ('quat','axisangle','euler','xyaxes','zaxis')),
            'Frozen visual box lacks verified axis-aligned local representation')
    extent=np.fromstring(box.get('size'),sep=' ')
    offset=np.fromstring(box.get('pos','0 0 0'),sep=' ')
    require(extent.shape==offset.shape==(3,) and (extent>0).all(),'Invalid box extent')
    skin=graph.find('./asset/skin[@name="carton_top_skin"]')
    require(skin is not None and len(skin.findall('./bone'))==1 and skin.get('group')=='3',
            'Unverified printed skin')
    bone=skin.find('./bone')
    require(bone.get('body')=='diagnostic_target' and bone.get('bindpos')=='0 0 0'
            and bone.get('bindquat')=='1 0 0 0' and bone.get('vertweight')=='1 1 1 1'
            and bone.get('vertid')=='0 1 2 3','Printed skin is not one rigid surface on target')
    vertices=np.fromstring(skin.get('vertex'),sep=' ').reshape(-1,3)
    require(vertices.shape==(4,3) and np.ptp(vertices[:,2])<1e-12,'Nonplanar printed top')
    faces=[]
    lower=offset-extent
    upper=offset+extent
    for k,name in enumerate('xyz'):
        faces.extend([(k,lower[k],lower,upper,f'side_box_{name}_min'),
                      (k,upper[k],lower,upper,f'side_box_{name}_max')])
    faces.append((2,float(vertices[:,2].mean()),vertices.min(axis=0),vertices.max(axis=0),'printed_top'))
    # Face uniqueness is required on the four sampled pixels. Their intersection
    # rectangle lies inside a single convex plane patch.
    return address,faces


def axes(meta):
    calib=meta['camera_intrinsics']
    require(calib['depth_unit']=='m' and calib['pixel_convention']=='integer coordinates at pixel centers, x right and y down',
            'Archived optical metric/pixel convention mismatch')
    matrix=meta['camera_pose']
    require(matrix['optical_axes']=='x right y down z forward','Unverified optical axes')
    K=np.array([calib[x] for x in ('fx','fy','cx','cy')],dtype=np.float64)
    R=np.array(matrix[ROT],dtype=np.float64)
    C=np.array(matrix['position_m'],dtype=np.float64)
    require(K.shape==(4,) and (K[:2]>0).all() and np.isfinite(K).all() and
            C.shape==(3,) and np.isfinite(C).all() and R.shape==(3,3) and
            np.max(np.abs(R.T@R-np.eye(3)))<1e-9 and abs(np.linalg.det(R)-1)<1e-9,
            'Nonrigid or nonmetric camera state')
    return K,R,C


def rays(uv,intrinsics):
    fx,fy,cx,cy=intrinsics
    return np.column_stack(((uv[:,0]-cx)/fx,(uv[:,1]-cy)/fy,np.ones(len(uv))))


def uv_from_optical(xyz, intrinsics):
    fx,fy,cx,cy=intrinsics
    z=xyz[:,2]
    ok=np.isfinite(xyz).all(axis=1) & (z>0)
    safe=np.where(ok,z,1.)
    uv=np.column_stack((xyz[:,0]/safe*fx+cx,xyz[:,1]/safe*fy+cy))
    uv[~ok]=np.nan
    return uv,z,ok


class MotionTruth:
    """This class is instantiated exclusively after the fit/raster seal."""
    def __init__(self,new_version,reader,roster):
        self.reader=reader
        self.new_version=new_version
        self.source_hashes={}
        self.roster={r['frame_id']:r for r in roster}
        self.v={r['frame_id']:r for r in jsonl(self.parent_file(VISIBILITY))}
        self.sensor={r['frame_id']:r for r in jsonl(self.parent_file(VISION+'frames.jsonl'))}
        require(len(self.v)==len(self.sensor)==len(self.roster)==1013, 'Independent projection roster')
        self.geometry_error=None
        try:
            model=self.parent_file(MODEL_FILE)
            self.model_sha256=digest(model)
            self.address,self.faces=bind_faces(model)
            frame_steps={r['source_step']:fid for fid,r in self.sensor.items()}
            self.traj={frame_steps[r['source_step']]:r for r in jsonl(self.parent_file(TRAJ)) if r['source_step'] in frame_steps}
            self.parent_file(CAPTURE_SOURCE)
            self.parent_file(STATE_SOURCE)
            startup=json.loads(self.parent_file(RAW+'start_snapshot.json').read_bytes())
            require(len(self.traj)==1013 and startup['state_spec']==8191 and len(startup['qpos'])==15 and
                    startup['model_sha256']==self.model_sha256 and
                    startup['qpos'][8:15]==startup['carton_free_qpos'],'State identity/order unverified')
            body=[]
            for fid in range(1013):
                f=self.sensor[fid]
                t=self.traj[fid]
                vf=self.v[fid]
                X=np.load(self.parent_file(VISION+f['capture_state_path'],f['capture_state_sha256']),allow_pickle=False)
                q=np.asarray(t['qpos'],dtype=np.float64)
                require(t['model_sha256']==f['capture_model_sha256']==self.model_sha256 and t['state_spec']==8191 and
                        t['run_id']==f['run_id'] and t['simulation_time_s']==f['source_time_s'] and
                        t['source_step']==f['source_step'] and
                        (X.dtype==np.float64 and X.ndim==1 and X[0]==f['source_time_s'] and
                         np.array_equal(X[1:1+len(q)],q)),'Exposure and target freejoint timing do not reconcile')
                require(vf['frame_uid']==f['frame_uid'] and
                        vf['snapshot_sha256']==f['capture_state_sha256'] and
                        vf['valid'] and vf['rgb_matches_online'] and vf['depth_matches_online'] and
                        vf['camera_pose']['rotation_to_base_optical']==f['camera_pose'][ROT],
                        'Supervision alignment self-check missing')
                p=q[self.address:self.address+3]
                Q=rotation(q[self.address+3:self.address+7])
                body.append((p,Q))
            self.body=body
            self.calibrated={fid:axes(f) for fid,f in self.sensor.items()}
        except (KeyError,ValueError,RuntimeError,FileNotFoundError,TypeError) as error:
            self.geometry_error=f'{type(error).__name__}: {error}'

    def parent_file(self, path, expected=None):
        ref=self.reader.ref(CONTACT,path,expected)
        self.source_hashes[ref['path']]=ref['sha256']
        return self.reader.root/ref['path']

    @lru_cache(maxsize=8)
    def truth(self,fid):
        v=self.v[fid]
        require(v['valid'] and v['depth_matches_online'] and v['rgb_matches_online'],
                'Sealed visible truth not defined for frame '+str(fid))
        identity=v['visible_mask']
        value=np.load(self.parent_file(identity['path'],identity['sha256']),allow_pickle=False)
        require(value.dtype==bool and value.ndim==2,'Invalid sealed visible truth raster')
        return value

    @lru_cache(maxsize=6)
    def depth(self, fid):
        r=self.sensor[fid]
        raw=np.load(self.parent_file(VISION+r['depth_path'],r['depth_sha256']),allow_pickle=False)
        require(raw.shape==self.truth(fid).shape and raw.dtype==np.float32,'Archived depth raster mismatch')
        return raw

    @lru_cache(maxsize=2)
    def detector(self,fid):
        r=self.roster[fid]['accepted_anchor']
        require(r is not None,'Missing accepted detector raster for anchor coverage')
        path=Path(r['path'])
        require(path.parts[0]==CONTACT,'Detector anchor outside study source')
        mask=np.load(self.parent_file(Path(*path.parts[1:]).as_posix(),r['sha256']),allow_pickle=False)
        require(mask.shape==self.truth(fid).shape and mask.dtype==bool,'Anchor bool raster mismatch')
        return mask

    def neighborhood(self,fid,uv):
        """Recognize the same planar patch on all four registered depth samples."""
        n=len(uv)
        patch=np.full(n,-1,dtype=int)
        active=np.isfinite(uv).all(axis=1)
        # Given subpixel fractional UV, require the complete four-pixel square
        # inside the archived raster and visible target at every center.
        truth,depth=self.truth(fid),self.depth(fid)
        ih,iw=truth.shape
        active&=(uv[:,0]>=0)&(uv[:,0]<iw-1)&(uv[:,1]>=0)&(uv[:,1]<ih-1)
        corners=(np.floor(np.where(active[:,None],uv,0.)).astype(int)[:,None,:]+np.array([[0,0],[1,0],[0,1],[1,1]])[None,:,:])
        u,v=corners[:,:,0],corners[:,:,1]
        z=depth[v,u].astype(np.float64)
        seen=active & truth[v,u].all(axis=1) & np.isfinite(z).all(axis=1) & (z>0).all(axis=1)
        K,R,C=self.calibrated[fid]
        position, orientation=self.body[fid]
        optical=(rays(corners.reshape(-1,2),K)*z.reshape(-1,1)).reshape(-1,4,3)
        body=((optical@R.T+C)-position)@orientation
        good=[]
        for axis,coord,lo,hi,_ in self.faces:
            near=(np.max(np.abs(body[:,:,axis]-coord),axis=1)<=PLANE_TOL_M)
            inside=((body>=lo-PLANE_TOL_M)&(body<=hi+PLANE_TOL_M)).all(axis=(1,2))
            good.append(seen & near & inside)
        ids=np.array(good).T
        unique=ids.sum(axis=1)==1
        patch[unique]=np.argmax(ids[unique],axis=1)
        return patch,active,seen

    def transport(self,src,dst,uv):
        patch,source_in,source_seen=self.neighborhood(src,uv)
        uv_dst=np.full_like(uv,np.nan,dtype=float)
        reference=np.full(len(uv),'SOURCE_NO_UNIQUE_FACE',dtype='U40')
        reference[~source_in]='SOURCE_PIXEL_NEIGHBORHOOD_OUTSIDE'
        reference[source_in & ~source_seen]='SOURCE_NOT_ENTIRELY_VISIBLE'
        # A point is constructed at the original subpixel location, on the
        # plane inferred independently from registered source depth.
        good=patch>=0
        if not good.any():
            return uv_dst,patch,reference
        k0,r0,c0=self.calibrated[src]
        k1,r1,c1=self.calibrated[dst]
        p0,q0=self.body[src]
        p1,q1=self.body[dst]
        local_origin=(c0-p0)@q0
        directions=rays(uv[good],k0)@r0.T@q0
        axes=np.array([self.faces[j][0] for j in patch[good]])
        plane=np.array([self.faces[j][1] for j in patch[good]])
        slot=np.arange(len(axes))
        along=directions[slot,axes]
        nonparallel=np.abs(along)>1e-12
        travel=(plane-local_origin[axes])/np.where(nonparallel,along,1.)
        xyz=local_origin+directions*travel[:,None]
        destination=(xyz@q1.T+p1-c1)@r1
        u,z,valid=uv_from_optical(destination,k1)
        valid &= nonparallel & (travel>0)
        u[~valid]=np.nan
        uv_dst[good]=u
        dst_face,dst_in,dst_seen=self.neighborhood(dst,uv_dst)
        ref_ok=good & dst_seen & (dst_face==patch)
        # Test depth at the nearest sampled current pixel using the predicted
        # same-face ray depth at that integer center, avoiding interpolation
        # across the discontinuity.
        if ref_ok.any():
            sample_ids=np.flatnonzero(ref_ok)
            integer=np.rint(uv_dst[sample_ids]).astype(int)
            uu,vv=integer.T
            co=(c1-p1)@q1
            vec=rays(integer,k1)@r1.T@q1
            f_axis=np.array([self.faces[j][0] for j in patch[sample_ids]])
            f_z=np.array([self.faces[j][1] for j in patch[sample_ids]])
            dv=vec[np.arange(len(f_axis)),f_axis]
            nv=np.abs(dv)>1e-12
            z2=(f_z-co[f_axis])/np.where(nv,dv,1.)
            residual=np.abs(self.depth(dst)[vv,uu].astype(np.float64)-z2)
            admitted=nv&(residual<=DEPTH_TOL_M)
            ref_ok[sample_ids[~admitted]]=False
        reference[good & ~dst_in]='DESTINATION_OUTSIDE_OR_BEHIND'
        reference[good & dst_in & ~dst_seen]='DESTINATION_NOT_ENTIRELY_VISIBLE'
        reference[good & dst_seen & (dst_face!=patch)]='DESTINATION_FACE_UNVERIFIABLE'
        reference[good & dst_seen & (dst_face==patch) & ~ref_ok]='DESTINATION_DEPTH_MISMATCH'
        reference[ref_ok]='REFERENCE_VISIBLE_SAME_RIGID_FACE'
        return uv_dst,patch,reference

    def reference(self, src,dst,uv):
        if self.geometry_error:
            return dict(xy=np.full_like(uv,np.nan),face=[None]*len(uv),
                        status=['REFERENCE_UNAVAILABLE_SOURCE_IDENTITY']*len(uv))
        xy,patch,reference=self.transport(src,dst,uv)
        return dict(xy=xy,face=[self.faces[i][-1] if i>=0 else None for i in patch],status=reference.tolist())

    def anchor_coverage(self,current,anchor,truth,prediction):
        yy,xx=np.nonzero(truth & ~prediction)
        count=int(len(xx))
        if self.geometry_error:
            return dict(total_fn_px=count, anchor_reprojection_status='unavailable',rigid_reference_blocker=self.geometry_error)
        uv=np.column_stack((xx,yy)).astype(np.float64)
        estimated,_,status=self.transport(current,anchor,uv)
        ok=status=='REFERENCE_VISIBLE_SAME_RIGID_FACE'
        nearest=np.rint(estimated[ok]).astype(int)
        marker=self.detector(anchor)
        included=marker[nearest[:,1],nearest[:,0]]
        g=self.truth(anchor)
        anchor_candidates=int((marker&g).sum())
        current_projection=self.v[current].get('projected_mask')
        # Pixel truth establishes prior visibility when same-point projection is usable.
        # Out-of-raster or not-entirely-visible paths remain candidates, not claims of novel surfaces.
        return dict(total_fn_px=count, anchor_reprojection_status='evaluated',
                    anchor_true_area_px=int(g.sum()),anchor_detector_overlap_px=anchor_candidates,
                    anchor_detector_recall=float(anchor_candidates/max(1,g.sum())),
                    reprojected_visible_and_in_anchor_detector_px=int(included.sum()),
                    reprojected_visible_and_absent_in_anchor_detector_px=int((~included).sum()),
                    reprojected_outside_anchor_or_behind_px=int((status=='DESTINATION_OUTSIDE_OR_BEHIND').sum()),
                    reprojected_anchor_neighbor_not_fully_visible_px=int((status=='DESTINATION_NOT_ENTIRELY_VISIBLE').sum()),
                    unresolved_px=int((~ok).sum()),
                    full_projection_known=self.v[current].get('full_projection_area_px') is not None,
                    current_visibility_asset=(current_projection or {}).get('sha256'),
                    prior_surface_scope='offline verified same-face subset; unresolved may include edges, occlusions and unverified depth')
