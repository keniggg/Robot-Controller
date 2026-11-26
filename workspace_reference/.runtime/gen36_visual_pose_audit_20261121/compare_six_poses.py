"""Frozen geometry audit. Positive signed values mean arrival-plane minus reference-plane function, both using upward normals."""
import hashlib,itertools,json,sys,tarfile
from pathlib import Path
import numpy as np
from scipy.spatial import ConvexHull

M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
N=M/'gen36_board_resume_real_a03';K=M/'gen36_coordinate_chain_audit_20261121_a01'
I=M/'gen36_handeye_refit_crosscheck_20261121_a01/inputs'
sys.path.insert(0,str(I))
from compare_frozen_pairs import MODELS,metric,sha,EVID
sources={}
def read(p):
    sources[str(p)]=sha(p);return json.loads(p.read_text())
urdf,uh,eye,eh=MODELS['deployed'];assert sha(urdf)==uh and sha(eye)==eh
sources.update({str(urdf):uh,str(eye):eh,str(I/'compare_frozen_pairs.py'):sha(I/'compare_frozen_pairs.py'),str(Path(metric.__file__)):sha(Path(metric.__file__))})
fk=metric.MetricFk(urdf.read_text());X0=metric.handeye(eye)[0]
def camera(q,z):
    q=np.array(q)[:6]+np.r_[0,np.radians(z[6:10]),0]
    X=X0.copy();X[:3,3]+=np.asarray(z[:3])*.001;X[:3,:3]=metric.matrix(metric.Rotation.from_rotvec(np.radians(z[3:6])))@X[:3,:3]
    return fk(q)@X
def norm(p):
    p=np.asarray(p)
    return p/np.linalg.norm(p[:3])
def prep(q0,q1,p0,p1,footprint,ns):
    q0=np.asarray(q0)[:6];q1=np.asarray(q1)[:6]
    return dict(q0=q0,q1=q1,p0=norm(p0),p1=norm(p1),w=np.asarray(footprint),ns=ns)
def signv(s,z):
    zero=np.zeros(10)
    a0,a1=camera(s['q0'],zero),camera(s['q1'],zero)
    c0=a0.T@s['p0'];c1=a1.T@s['p1']
    w0=s['w']@np.linalg.inv(a0).T
    rel=np.linalg.solve(camera(s['q0'],z),camera(s['q1'],z))
    c1=np.linalg.solve(rel.T,c1)
    if c0[:3]@c1[:3]<0:c1=-c1
    return 1000*(w0@(c1-c0))*np.sign(s['p0'][2])
curr=read(K/'current_witnesses.json');history=read(K/'historical_witnesses.json')
a04=read(EVID/'perception/replay.json');mp=EVID/'supplements/gen36_a04_camera_motion_and_history.tar.gz';sources[str(mp)]=sha(mp)
with tarfile.open(mp) as ar:m=json.load(ar.extractfile('gen36_a04_motion_plane.json'))
def homogeneous(w):return np.c_[np.array(w),np.ones(len(w))]
q0=curr['anchor_feedback_rad'];q1=curr['actual_stationary']['accepted_positions_rad'];w=homogeneous([curr['anchor_position'],*curr['anchor_footprint']])
cs={'bare_table':[prep(q0,q1,curr['anchor_plane'],np.linalg.solve(camera(q1,np.zeros(10)).T,r['plane_camera']),w,r['stamp_ns']) for r in curr['rows']]}
q0=m['at_ref_stamp']['q_accepted'];qm={r['t']:r['q_accepted'] for r in m['frames']};w=homogeneous([a04['anchor'],*a04['footprint']])
cs['black_mat_a04']=[prep(q0,qm[r['source_ns']],a04['immutable_plane'],r['plane_base'],w,r['source_ns']) for r in a04['rows'] if r['observed']]
runs={'bare_table':curr['record'],'black_mat_a04':str(EVID)}
for p in history['cases']:
    for r in p['rows']:
        if 'deployed_mm' in r and not p['phase'].startswith('bootstrap'):
            k='history_'+str(r['source_stamp_ns']);runs[k]=p['path'];cs[k]=[prep(r['joint_positions_anchor_rad'],r['joint_positions_arrival_rad'],r['reference_plane'],r['observed_plane'],r['homogeneous_footprint'],r['source_stamp_ns'])]
fit=read(N/'physical_offsets_J2_J4_skew_all_four_median_regression.json')['cases']
expected=read(M/'gen36_offline_resume_20261121_a02/canonical_refit_results.json')['results']['unchanged']['regression']
models={'deployed':np.zeros(10),**{k:np.asarray(v['diagnostic_parameters']) for k,v in fit.items()}}
out={};pairs=[]
for k,ss in cs.items():
    s=ss[0];table={};w=s['w'];q0=s['q0'];q1=s['q1']
    for label,zz in models.items():
        v=np.array([signv(x,zz) for x in ss])
        expect=expected[k]['max_mm'] if label=='deployed' else fit[label]['per_case'][k]['max_mm']
        assert abs(np.max(abs(v))-expect)<1e-5,(label,k,expect,v.min(),v.max())
        table[label]=dict(min_mm=float(v.min()),max_mm=float(v.max()),all_witness_mean_signed_mm=float(v.mean()),
                          footprint_excluding_target_mean_signed_mm=float(v[:,1:].mean()),target_mean_signed_mm=float(v[:,0].mean()),
                          admissible_uniform_signed_shift_mm=[float(-7-v.min()),float(7-v.max())])
    qns=np.array([v['q1'] for v in ss])
    rots=camera(q1,models['deployed'])[:3,:3].T@camera(q0,models['deployed'])[:3,:3]
    out[k]=dict(record=runs[k],frames=len(ss),footprint_points=len(w)-1,q0_deg=np.degrees(q0).tolist(),q1_deg=np.degrees(q1).tolist(),
                q1_across_inputs_span_deg=np.degrees(np.ptp(qns,axis=0)).tolist(),delta_deg=np.degrees(q1-q0).tolist(),
                camera_rotation_deg=float(np.degrees(np.linalg.norm(metric.from_matrix(rots).as_rotvec()))),
                camera_translation_mm=float(1000*np.linalg.norm(camera(q0,models['deployed'])[:3,3]-camera(q1,models['deployed'])[:3,3])),
                footprint_xy_minmax_mm=(np.array([w[1:,:2].min(0),w[1:,:2].max(0)])*1000).tolist(),
                target_base_m=w[0,:3].tolist(),footprint_centroid_xy_mm=(1000*w[1:,:2].mean(0)).tolist(),
                outcomes=table,stamps_ns=[v['ns'] for v in ss])
for a,b in itertools.combinations(cs,2):
    x,y=cs[a][0],cs[b][0];A,B=x['w'][1:,:2],y['w'][1:,:2]
    deltas=[]
    for key in ('q0','q1'):
        deltas.append(np.degrees(x[key]-y[key]))
    # Separating-axis test for XY convex hulls. Touching polygons count as overlap.
    ah,bh=A[ConvexHull(A).vertices],B[ConvexHull(B).vertices];overlap=True
    for h in (ah,bh):
        for v in np.roll(h,-1,axis=0)-h:
            axis=np.array([-v[1],v[0]]);a1,a2=ah@axis,bh@axis
            if a1.min()>a2.max() or a2.min()>a1.max():overlap=False
    pairs.append(dict(a=a,b=b,initial_rms_joint_delta_deg=float(np.sqrt(np.mean(deltas[0]**2))),end_rms_joint_delta_deg=float(np.sqrt(np.mean(deltas[1]**2))),
                      combined_rms_six_joint_delta_deg=float(np.sqrt(np.mean(np.array(deltas)**2))),
                      approx_base_xy_footprint_convex_hulls_intersect=overlap,target_xy_distance_mm=float(np.linalg.norm(x['w'][0,:2]-y['w'][0,:2])*1000)))
for k,s in out.items():
    v=s['outcomes']['deployed'];cand=s['outcomes']['pnp_original_handeye']
    print(k,'joint pairs',np.round(np.array([s['q0_deg'][1:3],s['q1_deg'][1:3]]),1).tolist(),'span',np.round([s['camera_translation_mm'],s['camera_rotation_deg']],1).tolist(),'xy',np.round(np.array(s['target_base_m'][:2])*1000,1).tolist(),'signed range',np.round([v['min_mm'],v['max_mm']],2).tolist(),'allow',np.round(v['admissible_uniform_signed_shift_mm'],2).tolist(),'new range',np.round([cand['min_mm'],cand['max_mm']],2).tolist())
print('closest by poses',sorted(pairs,key=lambda x:x['combined_rms_six_joint_delta_deg'])[:5])
res=dict(description=__doc__,cases=out,comparisons=pairs,sources=sources,
    limits='Joint-distance metric equally weights six measured joint coordinates at both endpoints. XY hull uses reconstructed base-frame positions and cannot independently prove physical tabletop identity or that the same material was present. Historical only one bound frame per passing episode; current frames within a given run correlated. These signs use a consistent upward reference plane; original acceptance uses the maximum magnitude.')
with (N/'six_case_signed_geometry.json').open('x') as f:json.dump(res,f,indent=2,allow_nan=False)
