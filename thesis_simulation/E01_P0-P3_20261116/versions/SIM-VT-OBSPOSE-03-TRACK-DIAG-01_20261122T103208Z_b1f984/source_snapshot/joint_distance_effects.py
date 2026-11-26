"""Exact static substitutions at one recorded pose and genuine joint-error coalition decomposition."""
from convex_pair import *
from math import factorial
from scipy.spatial.transform import Rotation
import csv,itertools,io
g=PairGeometry()
p=P/'results/final_two_feedback_rows.jsonl';digest=readonly(p,P)
r=json.loads(p.read_bytes().splitlines()[-1]);q=np.array(r['qpos']);ref=np.array(r['ctrl']);obs=q[:6];err=obs-ref[:6]
ct=np.array(r['unexpected_pairs'][0]['position_m']);quad=lambda b:Rotation.from_quat(np.roll(b,-1))
def vec(k,a):return {k+'_'+ch:float(a[j]) for j,ch in enumerate('xyz')}
def write_table(n,data):
    buf=io.StringIO(newline='')
    w=csv.DictWriter(buf,data[0].keys());w.writeheader();w.writerows(data)
    target=D/'sensitivity'/n;payload=buf.getvalue().encode()
    if target.exists():assert target.read_bytes()==payload
    else:
        with target.open('xb') as f:f.write(payload)
def static(arms,fingers,forward=False):return g.query(combine(q,ref,arms,fingers),physical_contact=forward)
Dstate=static(obs,q[6:8],True)
local=quad(Dstate['body_quat']).inv().apply(ct-Dstate['body_pos'])
def point(z):return z['body_pos']+quad(z['body_quat']).apply(local)
def readout(z):
    cells=z.get('contact',[])
    return dict(distance_m=z['distance'],certificate_m=z['certificate_gap'],solver=z['kind'],
         **vec('link8_origin_m',z['body_pos']),**vec('same_link8_material_point_m',point(z)),
         active_generated_contacts=sum(c['efc']>=0 for c in cells),contact_dist_m=min((c['dist'] for c in cells),default=None))
mixed=[]
for n,a,b in [('A',ref[:6],ref[6:]),('B',obs,ref[6:]),('C',ref[:6],q[6:8]),('D',obs,q[6:8])]:
    z=static(a,b,True);mixed.append(dict(case=n,arm='reference' if n in 'AC' else 'feedback',fingers='reference' if n in 'AB' else 'feedback',
         **readout(z),**vec('delta_material_point_from_actual_m',point(z)-ct),
         **vec('delta_origin_from_actual_m',z['body_pos']-Dstate['body_pos'])))
assert [x['active_generated_contacts'] for x in mixed]==[0,1,0,1]
assert abs(mixed[-1]['contact_dist_m']-r['unexpected_pairs'][0]['distance_m'])<1e-12
write_table('final_mixed_states.csv',mixed)
sets={};coal=[]
for mask in range(64):
    active=np.array([bool(mask>>k&1) for k in range(6)]);z=static(np.where(active,obs,ref[:6]),q[6:8],True);sets[mask]=z
    coal.append(dict(coalition=mask,actual_joint_numbers=' '.join(str(k+1) for k in range(6) if active[k]),
            all_other_arm_joints='reference',fingers='observed',**readout(z)))
write_table('all_64_joint_combinations.csv',coal)
fdr=[];eff=[];v0=sets[0];v1=sets[63];all_error=v1['distance']-v0['distance']
for i in range(6):
    bit=1<<i;restored=sets[63^bit];only=sets[bit]
    phi=0.
    for mask in range(64):
        if mask&bit:continue
        k=bin(mask).count('1'); weight=factorial(k)*factorial(5-k)/factorial(6)
        phi+=weight*(sets[mask|bit]['distance']-sets[mask]['distance'])
    dervals=[]
    for h in [1e-4,1e-5,1e-6]:
        dp=obs.copy();dm=obs.copy();dp[i]+=h;dm[i]-=h
        zp=static(dp,q[6:8]);zm=static(dm,q[6:8]);deriv=(zp['distance']-zm['distance'])/(2*h)
        dervals.append(deriv)
        fdr.append(dict(joint=i+1,h_rad=h,plus_distance_m=zp['distance'],minus_distance_m=zm['distance'],central_m_per_rad=deriv,
            left_m_per_rad=(v1['distance']-zm['distance'])/h,right_m_per_rad=(zp['distance']-v1['distance'])/h,
            **vec('link8_origin_derivative_m_per_rad',(zp['body_pos']-zm['body_pos'])/(2*h)),
            **vec('material_point_derivative_m_per_rad',(point(zp)-point(zm))/(2*h))))
    eff.append(dict(joint=i+1,error_rad=err[i],restored_distance_m=restored['distance'],delta_restore_m=restored['distance']-v1['distance'],
        single_error_from_full_ref_m=only['distance']-v0['distance'],marginal_shapley_ref_to_actual_m=phi,derivative_m_per_rad=dervals[1],
        linear_error_effect_m=err[i]*dervals[1],local_fd_span_m_per_rad=float(np.ptp(dervals)),
        **vec('origin_delta_on_restore_m',restored['body_pos']-v1['body_pos']),**vec('material_point_delta_on_restore_m',point(restored)-ct),
        link8_change_angle_on_restore_rad=float(np.linalg.norm((quad(restored['body_quat']).inv()*quad(v1['body_quat'])).as_rotvec()))))
write_table('finite_difference.csv',fdr);write_table('final_joint_effects.csv',eff)
def net(key):return sum(e[key] for e in eff)
assert abs(net('marginal_shapley_ref_to_actual_m')-all_error)<1e-12
pairwise=[]
for i,j in itertools.combinations(range(6),2):
    a,b=1<<i,1<<j
    ij=sets[a|b]['distance']-sets[a]['distance']-sets[b]['distance']+v0['distance']
    pairwise.append(dict(joint_i=i+1,joint_j=j+1,interaction_at_reference_m=ij,
        interaction_at_all_other_actual_m=v1['distance']-sets[63^a]['distance']-sets[63^b]['distance']+sets[63^a^b]['distance']))
write_table('two_joint_interactions.csv',pairwise)
u=dict(frozen_source_sha256=digest,source_step=r['source_step'],formal_step=r['step'],clock_s=r['simulation_time_s'],
 six_joint_total_at_actual_fingers_m=all_error,sum_first_order_from_ref_m=net('single_error_from_full_ref_m'),
 nonlinear_remainder_at_reference_m=all_error-net('single_error_from_full_ref_m'),sum_leave_one_out_actual_to_ref_m=net('delta_restore_m'),
 sum_local_actual_linear_m=net('linear_error_effect_m'),finite_vs_linear_remainder_m=all_error-net('linear_error_effect_m'),
 shapley_sum_m=net('marginal_shapley_ref_to_actual_m'),total_eight_reference_to_actual_m=mixed[-1]['distance_m']-mixed[0]['distance_m'],
 contact_body_material_point_local_m=local.tolist(),contact_world_m=ct.tolist(),mesh_center_as_origin=False,
 fcl_compiled_hull=True,original_contact_force_n=r['unexpected_pairs'][0]['normal_force_n'],only_offline_geometry=True,new_integrations=0)
with (D/'sensitivity/joint_summary.json').open('x') as f:json.dump(u,f,indent=2,allow_nan=False)
print(json.dumps(u))

