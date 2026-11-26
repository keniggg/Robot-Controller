"""Ground the local reference amplitude in geometry and a conditional ideal continuous energy budget.
No inference about execution permission is made here.
"""
import csv,hashlib,json,math
from pathlib import Path
import numpy as np
from path_design import interpolate,save,AXES,DT
R=Path(__file__).resolve().parents[1]
OUT=R/'bench_trajectory'
def j(p):return json.loads(p.read_bytes())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def dump(n,x):
    with (OUT/n).open('x') as f:json.dump(x,f,indent=2,ensure_ascii=False)
def get_barrier(dyn,q,hw):
    # Conservative gravity Hessian from each offset of every ancestral rotating joint.
    bodies={b['name']:b for b in dyn['body_inertial_parameters']}
    K=np.array(dyn['kp']);H=np.zeros((8,8));grav=np.linalg.norm(dyn['gravity'])
    for name,b in bodies.items():
        if name not in ['Link'+str(i) for i in range(1,9)]:continue
        chain=[name]
        while bodies[chain[-1]]['parent']!='world':chain.append(bodies[chain[-1]]['parent'])
        rot=[];mg=b['mass_kg']*grav
        for segment in reversed(chain):
            H[np.ix_(rot,rot)]+=mg*np.linalg.norm(bodies[segment]['body_offset'])
            joint=int(segment.removeprefix('Link') if hasattr(str,'removeprefix') else segment[4:])-1
            if joint<6:rot.append(joint)
            else:
                H[np.ix_(rot,rot)]+=mg*(abs(q[joint])+hw[joint])
                for k in rot:H[k,joint]+=mg;H[joint,k]+=mg
        H[np.ix_(rot,rot)]+=mg*np.linalg.norm(b['inertial_offset'])
    H[0,:]=0;H[:,0]=0 # joint 1 is vertical, verified from source
    beta=1-np.max((H/np.sqrt(np.outer(K,K))).sum(axis=1))
    assert beta>0
    g=np.array(dyn['static']['gravity_gradient_reference'])
    energy=np.sum(g**2/K)/(2*beta);center=-g/(beta*K)
    barriers=.5*beta*K*np.maximum(0.,hw-np.abs(center))**2-energy
    return beta,barriers
def main():
    geo=R/'local_safe_domain/local_safe_domain_certificate.json'
    box=j(R/'local_safe_domain/local_safe_domain.json')
    proof=j(geo);assert proof['status']=='PASS'
    dyn_file=R/'reachable_sets/zero_step_dynamics.json'
    dyn=j(dyn_file);q=np.array(box['center']);hw=np.array(box['half_width_design'])
    assert np.array_equal(q,np.array(dyn['reference_q8']))
    beta,barriers=get_barrier(dyn,q,hw)
    E=float(min(barriers));kp=dyn['kp'][0]
    # Rationalized positive root of 4 a² + 5 h a - E/kp = 0.
    cap=(2*E/kp)/(5*hw[0]+math.sqrt((5*hw[0])**2+16*E/kp))
    amp=math.floor(.5*cap/1e-5)*1e-5
    assert 0<amp<cap
    work=kp*(5*hw[0]*amp+4*amp**2)
    assert 0<work<E
    vel_file=R.parent/'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315/configs/planning_limit_provenance.json'
    limits=j(vel_file)['axes'][:6]
    val=lambda k:np.array([float(x[k]) for x in limits])
    vel,acc,jerk=map(val,('planning_v_max','planning_a_max','research_jerk_limit'))
    delta=np.zeros(8);delta[0]=amp
    pre_post_hold_ticks=1 # one duplicated reference interval at each end, not a settled-state criterion
    path,legs=interpolate(q,delta,vel,acc,jerk,pre_post_hold_ticks)
    knots=np.r_[1,1+np.cumsum(legs)].astype(int)
    for j1,r in zip(knots,[0.,amp,-amp,0.]):assert abs((path[j1,0]-q[0])-r)<1e-14
    assert np.all(path[:,1:]==q[1:]) and np.array_equal(path[0],path[-1])
    assert np.all(path>box['lower']) and np.all(path<box['upper'])
    assert np.all(path>=box['command_min']) and np.all(path<=box['command_max'])
    hashes=save(OUT,path)
    derivatives=[]
    for i,(lo,hi) in enumerate(zip(knots,knots[1:])):
        T=(hi-lo)*DT;change=abs(path[hi,0]-path[lo,0])
        peak=[change*1.875/T,change*(10/math.sqrt(3))/T**2,change*60/T**3]
        assert np.all(np.array(peak)<=np.array([vel[0],acc[0],jerk[0]])+1e-12)
        derivatives.append(dict(leg=i+1,start_index=int(lo),end_index=int(hi),duration_s=T,J1_abs_max_v_a_j=peak))
    dump('bench_path_manifest.json',dict(scope='conditional geometric reference; zero executed rows',format='t_s float64, ref float64 [N,8]',files=hashes,
      q_reference=q.tolist(),nominal_halfgap_m=.025,axis_order=AXES,varying_axis='Joint1',dt_s=DT,rows=len(path),sim_reference_span_s=(len(path)-1)*DT,
      hold_ticks_at_each_end=1,reference_indices={'start':0,'end_initial_hold':int(knots[0]),'safe_waypoint_1':int(knots[1]),'safe_waypoint_2':int(knots[2]),'return':int(knots[3]),'end':len(path)-1},
      curves='rest-to-rest quintic, C2 including the two holds',legs=derivatives,
      amplitude_rad=amp,maximum_conditional_amplitude_rad=cap,selection='half of ideal positive amplitude cap rounded down to 10 microradian grid',
      minimum_ideal_face_barrier_J=E,energy_upper_J=work,remaining_energy_J=E-work,continuous_gravity_stiffness_beta=beta,
      ideal_axis_face_barriers_J=barriers.tolist(),evidence='ideal continuous unsaturated passive dynamics, no positive unaccounted work; physical coverage separately reviewed',
      input_hashes={str(p.relative_to(R)) if R in p.parents else str(p):sha(p) for p in [geo,dyn_file,vel_file,OUT/'path_design.py',Path(__file__).resolve()]}))
    gp=j(R/'local_safe_domain/geometry_proof.json')
    dump('bench_path_clearance_certificate.json',dict(nominal_continuous_reference='PASS',proof='convex local box; each scalar quintic is monotone on each leg, inclusion at both endpoints covers the entire segment',
      covered_grid_rows=len(path),covered_intervals=len(path)-1,required_pairs=gp['cell_pair_certificates'],min_continuous_geometry_bound_m=gp['conservative_minimum_m'],
      certified_for='every posture inside closed frozen local box, including nominal path',actual_reachable_coverage='see reachable_sets/stop_reachable_set_certificate.json',
      grants_integration=False,path_npz_sha256=hashes['bench_path.npz'],local_certificate_sha256=sha(geo)))
    print(len(path),knots.tolist(),amp,E,work,E-work)
if __name__=='__main__':main()
