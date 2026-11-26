"""Exact-rational ellipsoid projection of the 24-dimensional frozen domain."""
import sys, math, shutil
from fractions import Fraction as Q
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from common import *

def ldl_solve(A,b):
    n=len(b)
    L=[[Q(int(i==j)) for j in range(n)] for i in range(n)]
    d=[]
    for i in range(n):
        d.append(A[i][i]-sum(L[i][k]**2*d[k] for k in range(i)))
        assert d[i]>0
        for j in range(i+1,n):
            L[j][i]=(A[j][i]-sum(L[i][k]*L[j][k]*d[k] for k in range(i)))/d[i]
    v=[]
    for i in range(n):
        v.append(b[i]-sum(L[i][j]*v[j] for j in range(i)))
    v=[x/t for x,t in zip(v,d)]
    for i in reversed(range(n)):
        v[i]-=sum(L[j][i]*v[j] for j in range(i+1,n))
    assert all(sum(a*x for a,x in zip(row,v))==target for row,target in zip(A,b))
    return sum(a*x for a,x in zip(b,v)),min(d)
def bounds(center,square):
    a=float(math.sqrt(float(square)))
    while Q(a)**2<square:
        a=math.nextafter(a,math.inf) if hasattr(math,'nextafter') else float(np.nextafter(a,np.inf))
    def outward(t,sgn):
        v=float(t)
        if (Q(v)-t)*sgn<0:v=float(np.nextafter(v,sgn*math.inf))
        return v
    return [outward(center-Q(a),-1),outward(center+Q(a),1)]
def run():
    E=PARENTS['E']
    used=['terminal_candidates/shapes.npz','terminal_candidates/selected_shape_definition.json',
          'terminal_candidates/terminal_selection.json','terminal_candidates/unresolved_8_strips.csv',
          'nonlinear_invariance/compiled.json','interval_branch_bound/final_eight.csv',
          'nonlinear_invariance/final_evidence.json','prefix_final_audit/owner_receipt.json',
          'bench_single_axis/preflight_receipt.json','terminal_candidates/solver_channel_budget.json']
    hashes={str(source('E',name).relative_to(VERS)):digest(E/name) for name in used}
    old=get(source('E','audit/baseline_terminal_manifest.json'))['parent_sha256sums']
    for k,p in PARENTS.items():
        h=digest(p/'SHA256SUMS')
        if k!='E':assert old[p.name]==h
        hashes[p.name+'/SHA256SUMS']=h
    put('terminal_invariance/strip5_input_hashes.json',hashes)
    z=np.load(source('E',used[0]),allow_pickle=False)
    P=z['A_P'];W=z['A_W'];scale=z['D'];ctr=z['center'];refs=z['refs']
    assert P.shape==W.shape==(24,24) and (P==P.T).all() and (W==W.T).all()
    assert (scale>0).all() and refs.shape==(247,8) and np.all(refs[:,1:]==refs[0,1:])
    b=[Q(0)]*24;b[6:8]=map(Q,scale[6:8])
    sigma,pivot=ldl_solve([[Q(a) for a in row] for row in P],b)
    _,wp=ldl_solve([[Q(a) for a in row] for row in W],[Q(0)]*24)
    center=Q(ctr[6])+Q(ctr[7]); radius2=sigma/1024
    extent=bounds(center,radius2)
    raw=rows(source('E',used[3]));bands=[]
    for row in raw:
        lo=Q(float(row['lower_m']));hi=Q(float(row['upper_m']))
        empty=(hi<center and (center-hi)**2>radius2) or (lo>center and (lo-center)**2>radius2)
        bands.append(dict(strip_id=int(row['strip']),previous_interval_m=[float(lo),float(hi)],
                          empty_exact=empty,reason='ellipsoid support disjoint' if empty else 'contains feasible center',
                          exact_center_is_member_of_strip=lo<=center<=hi))
    assert [b['strip_id'] for b in bands if not b['empty_exact']]==[5]
    assert bands[5]['exact_center_is_member_of_strip']
    put('terminal_invariance/strip5_interval_manifest.json',dict(zero_based=True,intervals=bands,projection_outer_m=extent,
        verified_using='rational LDL solve P u = D e; (r^2)(D e)^T u; rational comparison of squared endpoint separations',
        exact_squared_halfwidth_m2=str(radius2),exact_center_m=str(center)))
    units=['rad']*6+['m']*2+['rad/s']*6+['m/s']*2+['rad/s^2']*6+['m/s^2']*2
    shape=get(source('E',used[1]))
    put('terminal_invariance/strip5_full_domain.json',dict(name=shape['name'],terminal_set_hash=digest(E/used[1]),
        matrix_file_sha256=digest(E/used[0]),center_template=ctr.tolist(),scale_D=scale.tolist(),P=P.tolist(),W=W.tolist(),
        positive_pivots_lower_float_approx=dict(P=float(pivot),W=float(wp)),positive_definiteness='exact binary-rational LDL',
        membership='z_i=(x_i-center_i)/D_i; z^T P z <= 1/1024; replace center[0] with each frozen yaw reference',
        metric_for_remainder='square root of e^T W e in scaled coordinates',units=units,state_order='q8 v8 qacc_warmstart8',
        radius='1/32',reference_rows=247,distinct_reference_vectors=int(np.unique(refs,axis=0).shape[0]),
        frozen_references=refs.tolist(),timestep_s=0.002,projection_outer_m=extent,
        domain_quantifier='Union of individual frozen-reference ellipsoids; proof is required for every point in each fiber',
        scope='Freeze row is held fixed throughout a successor; no mixing between reference fibers'))
    m=get(source('E',used[4]))
    put('terminal_invariance/strip5_constraint_map.json',dict(soft_equality='s=qL+qR; no hard elimination of a finger coordinate',
        q_common='(qL+qR)/2',q_diff='(qR-qL)/2',soft_solimp=m['eq_solimp'],soft_solref=m['eq_solref'],
        equality_model=m['model_sha256'],warmstart='8 previous constrained accelerations retained',stop='latched fixed reference; pending dispatch revoked by owner',
        actual_servo=m['gains'],actual_damping=m['damps'],timestep=m['timestep'],
        freeze_owner_receipt_hash=digest(E/used[7]),no_integration=True))
    print('seven empty; exact support (m)',extent)
if __name__=='__main__':run()
