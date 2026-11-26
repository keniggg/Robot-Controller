"""Isolated native planning, offline retiming, whole-scene FCL and tracking-error budgets."""
import csv,hashlib,itertools,json,math,os,subprocess,sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
OLD=ROOT.parent/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
sys.path.insert(0,str(OLD/'source_snapshot'))
import native_pair_routes as nt
from native_pair_routes import EXE,MODEL,CONF,PARENT,SOURCE,WORK,MOD,URDF,SRDF,read,save,ref,sha,loadmod
OUT=ROOT/'candidate_trajectories'
DIAG=OUT/'native_readonly_r2/native_measured'
TRACE=OLD/'raw/physics/formal_001/physics_trace.jsonl'
ORIG=OLD/'plans/native_formal_reference.npz'
FCL=OLD/'plans/fcl_frozen_AB/route_summary.json'
SPEC=OLD/'plans/native_formal_reference.json'
NAMES=['ORIG','SLOW','VIA_PITCH','VIA_YAW']
DT=.002


def fresh_inputs():
    R=read(FCL)
    return (np.array([R['endpoints'][v]['arm_rad'] for v in ('start','A','B')]),np.array(R['joint_radii_upper_m']+[1.,1.]))


def freeze():
    old=read(OLD/'configs/native_routes_frozen_AB.json')
    keys,radii=fresh_inputs();origin,A,B=keys; current=read(SOURCE)
    t=.89; linear=origin+t*(A-origin)
    via={'VIA_PITCH':(linear+np.array([0,.13,.04,0,0,0])).tolist(),
         'VIA_YAW':(linear+np.array([.14,.055,0,0,0,0])).tolist()}
    out=dict(original_A=A.tolist(),original_B=B.tolist(),initial_measured_arm=origin.tolist(),source=ref(SOURCE),previous_design=ref(OLD/'configs/native_routes_frozen_AB.json'),rules='Only two fixed waypoints; 89% linear progression approaching old bottleneck. Pitch (+0.13 J2,+0.04 J3) and lateral yaw (+0.14 J1,+0.055 J2) are prespecified design offsets in radians. All endpoints identical. No gain or collision change.',via=via,slow_scale=1.35,dt=DT,sample_stride=8,primary_budget='joint-radius displacement guarantee plus original FCL accepted positions and between-sample velocity bound',carton_evidence='recorded position + quaternion drift versus fixed original source',rigid_radius_m_per_rad_or_m=radii.tolist(),uncertainty='historical absolute maxima only; no confidence interpretation',native_route=ref(FCL),packet=ref(ORIG),inputs=[ref(TRACE),ref(MODEL),ref(URDF),ref(SRDF),ref(EXE),ref(CONF)])
    assert old['positions']['A']==out['original_A'] and old['positions']['B']==out['original_B']
    save(OUT/'design.json',out)
    err=[];steps=[];cw=[];spos=np.array(current['carton_free_qpos'][:3]);squat=np.array(current['carton_free_qpos'][3:])
    with np.load(ORIG,allow_pickle=False) as data: refs=data['refs']
    with TRACE.open() as rows:
        for ln in rows:
            x=json.loads(ln);k=x['step']
            if not k: continue
            assert k==x['applied_reference_index'] and list(refs[k])==x['ctrl']
            error=np.array(x['qpos'][:8])-refs[k]
            err.append(error);steps.append(k)
            q=np.array(x['qpos'][11:15]);q=q*np.sign(q@squat)
            # Quaternion chord gives a conservative rigid-vertex displacement 2*r*||q-q0||.
            radius=np.linalg.norm([.0392,.012855,.00625])
            cw.append(float(np.linalg.norm(np.array(x['qpos'][8:11])-spos)+2*radius*np.linalg.norm(q-squat)))
    E=np.array(err);m=np.max(abs(E),axis=0);assert len(steps)==22835
    # For each actual historical vector, all robot point motion <= sum rj |ej|. Including both fingers is conservative.
    empirical=abs(E)@radii
    ids=sorted(set([0,len(E)-1,int(np.argmax(empirical))]+np.argmin(E,axis=0).tolist()+np.argmax(E,axis=0).tolist()+np.linspace(0,len(E)-1,13,dtype=int).tolist()))
    save(OUT/'error_bounds.json',dict(formal_rows=len(E),radii=radii.tolist(),signed_min=E.min(0).tolist(),signed_max=E.max(0).tolist(),abs_max=m.tolist(),empirical_max_displacement_m=float(empirical.max()),empirical_max_source_step=int(steps[np.argmax(empirical)]),single_axis_displacement_m=float(max(radii*m)),joint_box_displacement_m=float(radii@m),carton_displacement_bound_m=max(cw),representative_source_rows=[dict(step=steps[j],delta=E[j].tolist()) for j in ids],scope='one trajectory + box closure, conservative spatial not statistical bounds',trace=ref(TRACE)))
    final=dict(actual=x['qpos'][:8],reference=x['ctrl'],target=x['qpos'][8:15],applied_reference_index=x['applied_reference_index'],simulation_time_s=x['simulation_time_s'],original_contacts=x['unexpected_pairs'])
    save(OUT/'stop_source.json',final)


def native_obj(directory,diagnostic=False):
    directory.mkdir(parents=True,exist_ok=True)
    lib=loadmod('original_native',MOD)
    return lib.Native(SimpleNamespace(native=DIAG if diagnostic else EXE,root=PARENT,config=CONF),MODEL,SOURCE,directory)


def quat_transform(q):
    p=np.eye(4);p[:3,3]=q[:3];w,x,y,z=q[3:]
    p[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]]
    return p.ravel().tolist()


def stop_check(out):
    st=read(OUT/'stop_source.json'); a=st['actual'];r=st['reference']
    rows=[r,a[:6]+r[6:],r[:6]+a[6:],a]
    query=native_obj(out/'stop_native',True).request('archive_fingers_carton','inspect_archived_or_counterfactual_states',detailed=True,carton_pose=quat_transform(st['target']),states=rows)
    checks=query['rows'];assert len(checks)==4 and [list(map(float,c['q8_readback'])) for c in checks]==rows
    save(out/'stop_actual_fcl.json',dict(rows=[dict(case=c,readback=x) for c,x in zip('ABCD',checks)],original_contact=st['original_contacts'],physical_step=st['applied_reference_index'],source=ref(OUT/'stop_source.json'),diagnostic_scope='original FCL scene and ACM, archived object pose and both fingers, diagnostic only, no planning permission'))


def nominal_plan(out):
    lib=loadmod('original_native_plan',MOD)
    cfg=read(OUT/'design.json')
    start,A,B=[cfg[k] for k in ('initial_measured_arm','original_A','original_B')]
    def solve(label):
        path=[start,*([cfg['via'][label]] if label in cfg['via'] else []),A,B]
        n=native_obj(out/label/'original_plans'); edges=[]
        for k,(u,v) in enumerate(zip(path,path[1:])):
            kw=dict(goal=v,planning_time_sec=5.,velocity_scaling=.15,acceleration_scaling=.20)
            if k: kw['anchor_start']=u
            rr=n.request('leg_'+str(k),'plan_post_anchor' if k else 'plan',**kw)
            if not lib.ispass(rr['solved']):return label,dict(passed=False,reason='ORIGINAL_PLANNING_REFUSAL',original=ref(n.out/('leg_%d_result.json'%k)))
            pts=lib.normalize_trajectory(rr)
            assert pts[0]['positions']==u and pts[-1]['positions']==v
            edges.append(dict(points=pts,goal_role='B' if k==len(path)-2 else ('A' if k==len(path)-3 else 'via'),receipt=ref(n.out/('leg_%d_result.json'%k)),dense_postcheck=int(rr['dense_postcheck_count'])))
        return label,dict(passed=True,edges=edges)
    with ThreadPoolExecutor(max_workers=3) as ex: result=dict(ex.map(solve,['ORIG','VIA_PITCH','VIA_YAW']))
    result['SLOW']=dict(result['ORIG'],identical_geometric_plan='ORIG')
    save(out/'native_path_planning.json',result)


def make_packet(label,plan):
    src=read(SOURCE);baseline=read(SPEC);policy=read(OUT/'design.json')
    vcap=np.array(baseline['limits']['arm_velocity_rad_s']);acap=np.array(baseline['limits']['arm_acceleration_rad_s2'])
    regs=read(OLD/'configs/native_reference_policy.json');control=np.asarray(src['ctrl'])
    pieces=[];samples=[];phases=[];intervals=[]
    def hold(q,n,h): samples.extend([q]*n);phases.extend([h]*n)
    def movement(a,b,T,h):
        a,b=np.asarray(a),np.asarray(b);d=b-a
        count=math.ceil(T/DT-1e-10);t=count*DT;u=np.arange(count)/count
        curve=u**3*(10+u*(-15+6*u));q=a+curve[:,None]*d
        vmax=1.875*abs(d)/t;amax=(10/math.sqrt(3))*abs(d)/t**2
        assert all(vmax<=vcap+1e-10) and all(amax<=acap+1e-10)
        intervals.append(dict(phase=h,begin_index=len(samples),count=count,vmax=vmax.tolist(),amax=amax.tolist(),from_q=a.tolist(),to_q=b.tolist(),T=t))
        samples.extend(q);phases.extend([h]*len(q))
    hold(control[:6],100,'source_hold')
    movement(control[:6],src['qpos'][:6],.5,'transition')
    for i,edge in enumerate(plan['edges']):
        pts=edge['points'];role=edge['goal_role']
        for j,(u,v) in enumerate(zip(pts,pts[1:])):
            dq=np.subtract(v['positions'],u['positions'])
            interval=v['time_from_start_sec']-u['time_from_start_sec']
            if label in ('ORIG','SLOW') and len(pts)==2:
                duration=baseline['stage_intervals']['outbound' if role=='A' else 'return']['scaled_duration_s']
            else:
                duration=max(interval,1.005*np.max(1.875*abs(dq)/vcap),
                    1.005*math.sqrt(np.max((10/math.sqrt(3))*abs(dq)/acap)))
            if label=='SLOW':duration*=policy['slow_scale']
            movement(u['positions'],v['positions'],duration,'move_'+role)
        if role in ('A','B'):hold(np.array(pts[-1]['positions']),667,'hold_'+role)
    q=np.asarray(samples);refs=np.column_stack([q,np.tile(control[6:],(len(q),1))]);phases=np.asarray(phases)
    assert len(refs)<=90001  # at most 180 s of offline design, no historical execution permission
    assert np.array_equal(refs[0],src['ctrl']) and np.all(refs[:,6:]==[-.025,.025])
    assert np.array_equal(q[phases=='hold_A'][0],policy['original_A']) and np.array_equal(q[-1],policy['original_B'])
    assert np.all(np.abs(np.diff(q,axis=0))/DT<=vcap+1e-7) and np.all(np.abs(np.diff(q,n=2,axis=0))/DT**2<=acap+1e-5)
    # Use the archived original byte-exact command rows for the baseline. Reconstructed analytic points have at most roundoff error.
    if label=='ORIG':
        with np.load(ORIG,allow_pickle=False) as f:
            assert len(refs)==len(f['refs']) and np.max(np.abs(f['refs']-refs))<1e-10
            refs=f['refs'];phases=f['phase']
    return refs,phases,intervals

