"""Certified pair-specific static geometry for Link8's collision hull and the actual box geom."""
import ctypes as ct
import hashlib,json,os,site,sys
from pathlib import Path
import numpy as np
from scipy.spatial import ConvexHull
D=Path(__file__).resolve().parents[1]
P=D.parent/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
R=D.parent/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
cfg=json.loads((R/'configs/observation_vision.json').read_bytes())
os.environ['MUJOCO_GL']='disable';sys.path.insert(0,cfg['mujoco_path']);site.addsitedir(cfg['python_user_site'])
import mujoco as mj
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()
def readonly(p,base):
    index=base/'SHA256SUMS'
    expected=next(l.split('  ',1)[0] for l in index.read_text().splitlines() if '  ' in l and l.split('  ',1)[1].removeprefix('./')==str(p.relative_to(base))) if sys.version_info>=(3,9) else next(l.split('  ',1)[0] for l in index.read_text().splitlines() if '  ' in l and l.split('  ',1)[1].lstrip('./')==str(p.relative_to(base)))
    assert expected==sha(p),p
    return expected
def tf(p,r):
    x=np.empty((3,4),'d');x[:,:3]=r.reshape(3,3);x[:,3]=p;return x
def moved(v,x):return v@x[:,:3].T+x[:,3]
def hull(points):
    h=ConvexHull(points);ids=h.vertices.copy()
    inv=np.full(len(points),-1,'i');inv[ids]=np.arange(len(ids))
    return np.ascontiguousarray(points[ids],dtype='d'),np.ascontiguousarray(inv[h.simplices],dtype='i')
P_D=np.ctypeslib.ndpointer(dtype='d',flags='C_CONTIGUOUS');P_I=np.ctypeslib.ndpointer(dtype='i',flags='C_CONTIGUOUS')
class PairGeometry:
    def __init__(self):
        xml=R/'models/frozen_scene/model.xml'
        assert readonly(xml,R)==cfg['model_sha256'];self.stl_sha=readonly(R/'models/frozen_scene/assets/Link8.STL',R)
        self.m=m=mj.MjModel.from_xml_path(str(xml));self.d=mj.MjData(m)
        self.body=m.body('Link8').id;self.boxbody=m.body('diagnostic_target').id
        matched=[i for i in range(m.ngeom) if m.geom_bodyid[i]==self.body and (m.geom_contype[i] or m.geom_conaffinity[i])]
        assert len(matched)==1
        self.g=matched[0];self.b=m.geom('target_obb').id
        assert self.g==20 and self.b==21 and m.geom_type[self.g]==mj.mjtGeom.mjGEOM_MESH and m.geom_type[self.b]==mj.mjtGeom.mjGEOM_BOX
        mesh=m.geom_dataid[self.g];st=m.mesh_vertadr[mesh]
        self.v,self.faces=hull(np.asarray(m.mesh_vert[st:st+m.mesh_vertnum[mesh]],dtype='d'))
        corners=np.array([[i,j,k] for i in (-1.,1.) for j in (-1.,1.) for k in (-1.,1.)])*m.geom_size[self.b]
        self.corner,self.boxfaces=hull(corners)
        self.lib=lib=ct.CDLL(str(D/'source_snapshot/distance_bvh.so'))
        lib.build.argtypes=[P_D,ct.c_int,P_I,ct.c_int,P_D,ct.c_int,P_I,ct.c_int];lib.build.restype=ct.c_void_p
        lib.pair_distance.argtypes=[ct.c_void_p,P_D,P_D,P_D];lib.pair_distance.restype=ct.c_double
        lib.release.argtypes=[ct.c_void_p];lib.release.restype=None
        self.obj=lib.build(self.v,len(self.v),self.faces,len(self.faces),self.corner,len(self.corner),self.boxfaces,len(self.boxfaces))
        assert self.obj
    def query(self,q,*,physical_contact=False):
        d,m=self.d,self.m;d.qpos[:]=q
        if physical_contact:mj.mj_forward(m,d)
        else:mj.mj_kinematics(m,d)
        x=tf(d.geom_xpos[self.g],d.geom_xmat[self.g]);y=tf(d.geom_xpos[self.b],d.geom_xmat[self.b])
        witness=np.zeros((2,3),'d');distance=self.lib.pair_distance(self.obj,x,y,witness)
        u,v=moved(self.v,x),moved(self.corner,y)
        # Any convex separating direction gives a lower bound; FCL surface witnesses give an upper bound.
        certgap=0.;kind='separating_axis_bound';signed=None
        if distance>1e-10:
            axis=(witness[0]-witness[1])/distance
            assert abs(np.linalg.norm(axis)-1)<1e-7,(distance,witness,axis)
            lower=(u@axis).min()-(v@axis).max()
            certgap=max(0.,distance-lower)
            if lower>0 and certgap<=1e-8:signed=distance
        if signed is None:
            # Difference body includes every possible relative point difference. Its interior signed boundary
            # offset is the least translation required to separate the solids (orientation held fixed).
            poly=ConvexHull((u[:,None,:]-v[None,:,:]).reshape(-1,3))
            offset=poly.equations[:,3].max()
            if offset>1e-9:
                # Near-parallel FCL witnesses can oscillate; directly check every boundary triangle
                # of the difference body via origin-to-triangle Euclidean distance.
                signed=origin_distance(poly)
                assert abs(signed-distance)<1e-8,(signed,distance,offset)
                certgap=abs(signed-distance);kind='minkowski_surface_positive'
            else:signed=float(offset);certgap=0.;kind='minkowski_boundary'
        result=dict(distance=float(signed),certificate_gap=float(certgap),kind=kind,body_pos=d.xpos[self.body].copy(),body_quat=d.xquat[self.body].copy(),
            geom_tf=x,box_tf=y,witness=witness.copy() if signed>0 else None)
        if physical_contact:
            result['contact']=[dict(dist=float(c.dist),efc=int(c.efc_address),position=c.pos.tolist(),normal=c.frame[:3].tolist()) for c in d.contact[:d.ncon] if {c.geom1,c.geom2}=={self.g,self.b}]
        return result
def origin_distance(h):
    tris=h.points[h.simplices]
    best=np.inf
    for i in range(3):
        a,b=tris[:,i],tris[:,(i+1)%3];e=b-a
        t=np.clip(-(a*e).sum(1)/(e*e).sum(1),0,1)
        best=min(best,np.linalg.norm(a+t[:,None]*e,axis=1).min())
    a,b,c=tris[:,0],tris[:,1],tris[:,2]
    ab=b-a;ac=c-a;n=np.cross(ab,ac);norm=np.linalg.norm(n,axis=1)
    n=n/norm[:,None];hgt=(n*a).sum(1)
    pp=n*hgt[:,None]
    inside=np.ones(len(tris),bool)
    for i in range(3):
        x,y=tris[:,i],tris[:,(i+1)%3];inside&=(np.cross(y-x,pp-x)*n).sum(1)>=-1e-18
    if inside.any():best=min(best,np.abs(hgt[inside]).min())
    return float(best)
def combine(q,ref,arm,fingers):
    v=np.array(q);v[:6]=arm;v[6:8]=fingers;return v

