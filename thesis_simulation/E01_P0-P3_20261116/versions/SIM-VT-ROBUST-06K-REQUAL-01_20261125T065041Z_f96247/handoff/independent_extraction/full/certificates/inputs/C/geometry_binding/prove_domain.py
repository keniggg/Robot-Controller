"""Directed interval FK at a single anchor + displacement bound over a joint product.
Independent of the native FCL minimum. Actual FCL is an additional cross-check.
"""
from common import *
import mpmath as mp
iv=mp.iv;iv.dps=50
I=lambda x:iv.mpf(float(x))
eye=lambda:iv.eye(3)
def xyz(q):return iv.matrix([I(x) for x in q])
def skew(a):
    x,y,z=a
    return iv.matrix([[0,-z,y],[z,0,-x],[-y,x,0]])
def rotation(q):
    a=xyz(q);a=a/iv.sqrt(sum(v*v for v in a))
    w,x,y,z=a;K=skew([x,y,z])
    return eye()+2*w*K+2*K*K
def bounds(v):
    return (np.nextafter(float(v.a),-np.inf),np.nextafter(float(v.b),np.inf))
# Compiled floating coordinates and stored mesh vertices are exact inputs to the certificate.
# Rigid poses use unit quaternions; all sin/cos, square roots and transforms are outward-rounded.
R=[eye()];T=[xyz([0,0,0])]
for b in range(1,model.nbody):
    parent=int(model.body_parentid[b])
    rb=R[parent]*rotation(model.body_quat[b])
    tb=T[parent]+R[parent]*xyz(model.body_pos[b])
    for j in range(model.body_jntadr[b],model.body_jntadr[b]+model.body_jntnum[b]):
        x=I(center[model.jnt_qposadr[j]])-I(model.qpos0[model.jnt_qposadr[j]])
        axis=xyz(model.jnt_axis[j]);assert list(model.jnt_axis[j]).count(0)==2 and max(abs(model.jnt_axis[j]))==1
        if model.jnt_type[j]==mj.mjtJoint.mjJNT_SLIDE:tb+=rb*axis*x
        else:
            K=skew(axis);rb=rb*(eye()+iv.sin(x)*K+(1-iv.cos(x))*K*K)
    R.append(rb);T.append(tb)
gr=[];gt=[]
for g in ids:
    b=int(model.geom_bodyid[g]);gr.append(R[b]*rotation(model.geom_quat[g]));gt.append(T[b]+R[b]*xyz(model.geom_pos[g]))
def numeric_mat(a):
    return np.array([[float(a[i,j].mid) for j in range(a.cols)] for i in range(a.rows)])
rn,tn=fk(center)
deltaR=max(float(np.abs(numeric_mat(r)-n).max()) for r,n in zip(gr,rn))
deltaT=max(float(np.abs(numeric_mat(t).ravel()-n).max()) for t,n in zip(gt,tn))
assert max(deltaR,deltaT)<1e-12,(deltaR,deltaT)
vectors_world=[v@r.T+t for v,r,t in zip(verts,rn,tn)]
# Lever radius per axis uses exact binary rational L1 segment lengths as upper bounds of Euclidean length.
from fractions import Fraction
def f(x):return Fraction.from_float(float(x))
def l1(x):return sum(abs(f(z)) for z in x)
haus=[]
for i,g in enumerate(ids):
    b=int(model.geom_bodyid[g])
    if faces[i] is None:haus.append({});continue
    # Round the max L1 radius upward per vertex using directed floating additions.
    va=np.abs(verts[i])
    r=f(np.nextafter(np.nextafter(va[:,0]+va[:,1],np.inf)+va[:,2],np.inf).max())+l1(model.geom_pos[g])
    link={}
    while b:
        for j in reversed(range(model.body_jntadr[b],model.body_jntadr[b]+model.body_jntnum[b])):
            dq=max(abs(f(lo[j])-f(center[j])),abs(f(hi[j])-f(center[j])))
            if model.jnt_type[j]==mj.mjtJoint.mjJNT_SLIDE:
                link[j]=dq
                r+=max(abs(f(lo[j])-f(model.qpos0[j])),abs(f(hi[j])-f(model.qpos0[j])))
            else:link[j]=r*dq
        r+=l1(model.body_pos[b]);b=int(model.body_parentid[b])
    haus.append(link)
def radius_for_pair(i,j):
    # Common ancestors rigidly transform both bodies and preserve their distance.
    a,b=haus[i],haus[j]
    return sum(a[k] for k in a.keys()-b.keys())+sum(b[k] for k in b.keys()-a.keys())
def support(i,n):
    # Interval of dot(n,world_vertex) across every vertex of mesh/solid box.
    nn=xyz(n);coeff=[bounds(sum(nn[a]*gr[i][a,k] for a in range(3))) for k in range(3)]
    low,high=bounds(sum(nn[a]*gt[i][a] for a in range(3)))
    v=verts[i]
    for k,(al,be) in enumerate(coeff):
        v1=v[:,k]*al;v2=v[:,k]*be
        low=np.nextafter(low+np.nextafter(np.minimum(v1,v2),-np.inf),-np.inf)
        high=np.nextafter(high+np.nextafter(np.maximum(v1,v2),np.inf),np.inf)
    return float(np.min(low)),float(np.max(high))
def normal(a,b):
    def unit(v):return v/max(1e-20,np.linalg.norm(v))
    def gap(n):return float(np.min(b@n)-np.max(a@n))
    candidates=[]
    for v in list(np.eye(3))+[b.mean(axis=0)-a.mean(axis=0)]:
        n=unit(v);candidates.extend([(gap(n),n),(gap(-n),-n)])
    g,n=max(candidates,key=lambda s:s[0])
    if g>.1:return n
    # Find a separating direction by support mapping on the vertex Minkowski hull.
    # This is only a direction search; the certificate rechecks all original vertices.
    x=b.mean(axis=0)-a.mean(axis=0)
    for _ in range(100):
        direction=unit(x)
        w=b[np.argmin(b@direction)]-a[np.argmax(a@direction)]
        vg=float(w@direction)
        if vg>g:g,n=vg,direction.copy()
        if vg>.1005:break
        y=w-x
        if float(y@y)<1e-28:break
        x=x+np.clip(-float(y@x)/float(y@y),0,1)*y
    return n
cells=[]
for i,j in pairs:
    n=normal(vectors_world[i],vectors_world[j])*(1.-2.0**-45)
    assert sum(f(z)**2 for z in n)<=1
    al,au=support(i,n);bl,bu=support(j,n)
    gap=f(bl)-f(au);movement=radius_for_pair(i,j);lb=gap-movement
    low=float(np.nextafter(float(lb),-np.inf))
    cells.append(dict(cell='joint_box_0',geom_i=names[i],geom_j=names[j],normal_json=json.dumps(n.tolist()),a_max_projection_m=au,b_min_projection_m=bl,anchor_separation_lower_m=float(np.nextafter(float(gap),-np.inf)),pair_displacement_upper_m=float(np.nextafter(float(movement),np.inf)),continuous_distance_lower_m=low,status='CERTIFIED' if low>0 else 'UNRESOLVED'))
csvwrite(HERE/'pair_interval_separators.csv',cells)
worst=min(cells,key=lambda x:x['continuous_distance_lower_m'])
unresolved=sum(x['status']=='UNRESOLVED' for x in cells)
domain=dict(axes=axes,units=['rad']*6+['m']*2,center=center.tolist(),max_radius_from_new_anchor=width.tolist(),lower_from_anchor=(center-lo).tolist(),upper_from_anchor=(hi-center).tolist(),lower=lo.tolist(),upper=hi.tolist(),type='closed simultaneous rectangular eight-actual-coordinate domain',command_min=model.actuator_ctrlrange[:,0].tolist(),command_max=model.actuator_ctrlrange[:,1].tolist(),mechanical_min=model.jnt_range[:,0].tolist(),mechanical_max=model.jnt_range[:,1].tolist(),model_sha256=sha(XML),scene_sha256=sha(PREP/'models/stop_bench/scene_contract.json'),roster_sha256=sha(PREP/'geometry/pair_roster.csv'),start_provenance=scene['bench_static_inspection_q8'],nominal_finger_reference_m=json.loads((ROOT/'equilibrium/bound_candidate.json').read_bytes())['reference_q8'][6:],actual_fingers_at_anchor_m=center[6:].tolist(),independent_slider_offsets=True)
dump(HERE/'local_safe_domain.json',domain)
csvwrite(HERE/'local_safe_domain_cells.csv',[dict(cell='joint_box_0',q_lower=lo.tolist(),q_upper=hi.tolist(),proved_pairs=len(cells)-unresolved,lower_m=worst['continuous_distance_lower_m'],limiting_pair=worst['geom_i']+'|'+worst['geom_j'],open_pair_subproblems=unresolved,continuous_scope='entire Cartesian product, every internal point')])
dump(HERE/'geometry_proof.json',dict(status=('PASS' if not unresolved else 'BLOCKED'),cells=1,unresolved_cells=int(unresolved>0),unresolved_pairs=unresolved,scope='exact rigid-body geometry of the frozen compiled meshes and collision boxes only',cell_pair_certificates=85,conservative_minimum_m=worst['continuous_distance_lower_m'],limiting_pair=[worst['geom_i'],worst['geom_j']],anchor_crosscheck_rotation_abs_max=deltaR,anchor_crosscheck_position_abs_max_m=deltaT,anchor_fk_interval_decimal_digits=iv.dps,mpmath_version=mp.__version__,unverified_empirical_margin_m=0,numerical_method='outward mpmath interval at anchor; binary64 directed dot product bounds at all vertices; exact rational norm test and joint-displacement sum; final bound rounded downward',input_hashes={p.name:sha(p) for p in [HERE/'domain_config.json',HERE/'local_safe_domain.json',HERE/'pair_interval_separators.csv',HERE/'common.py',Path(__file__)]},integration_permission=False))
print(worst,'unresolved',unresolved)
