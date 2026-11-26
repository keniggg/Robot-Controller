"""Evaluate a registered finite family of new static references, never dispatch controls."""
from design_core import *
from functools import lru_cache
from itertools import product
def main():
    ids=checked();proto=read(D/'configs/design_protocol.json')
    save(D/'results/design_sources.json',dict(hashes=ids,registered_protocol=sha(D/'configs/design_protocol.json')))
    parent,phase,clock,E,st,A,B=data();types=np.array([i for i,val in enumerate(phase) if val=='move_B']);lo=int(types[0]);hi=int(types[-1]+1)
    gm=Geometry(st);rng=np.random.RandomState(proto['seed']);m=(A+B)*.5
    ar=gm.optical(A)['full_area_px2'];qlo,qhi=gm.g.qlo,gm.g.qhi
    mid_z=gm.optical(m)['camera_world_m'][2];mid_fg=gm.gaps(m)[1]
    def complete_opt(q):
        if np.any(q<qlo) or np.any(q>qhi):return False,None
        o=gm.optical(q)
        if o is None:return False,None
        ok=o['fov_ratio']>=.5 and o['full_area_px2']>=.4*ar and .08<=o['range_m']<=.22
        return ok,o
    def opt_min(q,errors):
        valid=0;vals=[]
        for e in errors:
            ok,o=complete_opt(q+e);valid+=int(ok)
            if o:vals.append([o['fov_ratio'],o['full_area_px2']/ar,o['range_m']])
        return dict(n=len(errors),valid=valid,minima=np.min(vals,axis=0).tolist() if vals else None,maxima=np.max(vals,axis=0).tolist() if vals else None)
    families=[]
    for j2,j3 in product((.02,.04,.06,.08,.10,.12),(0.,.025,.05)):
        w=m.copy();w[1]+=j2;w[2]+=j3;families.append(('A',len(families),w))
    for k in range(1024):
        w=A+rng.uniform(.30,.72)*(B-A)+rng.uniform(-1,1,6)*np.array([.045,.10,.075,.09,.09,.06]);w[1]+=.03
        families.append(('B',k,w))
    for k,(f,j2) in enumerate(product((.4,.5,.65),(.055,.095,.15)),1024):
        w=A+f*(B-A);w[1]+=j2;families.append(('B',k,w))
    @lru_cache(maxsize=131072)
    def gap(q):return min(gm.gaps(np.array(q))[0])
    def score(w,spatial,errors):
        bottleneck=float('inf');inner=float('inf')
        for leg,(a,b) in enumerate(((A,w),(w,B))):
            for u in spatial:
                x=(a+u*(b-a)) if 0<u<1 else (a if u==0 else b)
                mv=min(gap(tuple(x+e)) for e in errors)
                bottleneck=min(bottleneck,mv)
                if .1<(u+leg)/2<.9:inner=min(inner,mv)
        return bottleneck,inner
    co=[]; fine=[]
    nom=np.zeros((1,6));ecoarse=np.vstack([nom,E['corners'][0]])
    efine=np.vstack([nom,E['sampled'],E['corners']])
    for cat,k,w in families:
        opt,obs=complete_opt(w);rise=(obs['camera_world_m'][2]-mid_z) if obs else None
        finger=gm.gaps(w)[1]-mid_fg;length=np.linalg.norm(w-A)+np.linalg.norm(B-w)
        rec=dict(family=cat,i=k,q=w.tolist(),nominal_fov=obs['fov_ratio'] if obs else None,nominal_area_fraction=obs['full_area_px2']/ar if obs else None,range_m=obs['range_m'] if obs else None,camera_rise_m=rise,min_finger_rise_m=finger,eligible=False,estimated_min_m=None,estimated_inner_min_m=None,actual_numerical_path_length_rad=length)
        co.append(rec)
        if (cat=='A' and (rise is None or min(rise,finger)<=0)) or (cat=='B' and not opt):continue
        if cat=='B' and opt_min(w,E['sampled'])['valid']!=len(E['sampled']):continue
        rec['eligible']=True;rec['estimated_min_m'],rec['estimated_inner_min_m']=score(w,np.arange(1,8)/8,ecoarse)
    def rank(r):return (-round(r['estimated_min_m']/.00005),-r['estimated_inner_min_m'],r['actual_numerical_path_length_rad'],r['i'])
    for cat in ('A','B'):
        pool=sorted([r for r in co if r['family']==cat and r['eligible']],key=rank)
        if cat=='B':pool=pool[:12]
        for r in pool:
            low,mid=score(np.array(r['q']),np.linspace(0,1,13),efine)
            fine.append(dict(r,estimated_min_m=low,estimated_inner_min_m=mid))
    csv_write(D/'candidate_paths/design_coarse_roster.csv',co);csv_write(D/'candidate_paths/design_fine_roster.csv',fine)
    final={}
    spec=read(OLD/'plans/native_formal_reference.json');vc=np.array(spec['limits']['arm_velocity_rad_s']);ac=np.array(spec['limits']['arm_acceleration_rad_s2'])
    for cat in ('A','B','C'):
        pick=None
        if cat!='C':
            pool=sorted([r for r in fine if r['family']==cat],key=rank)
            if not pool:continue
            pick=pool[0];W=np.array(pick['q']);seq=[A,W,B]
        else:seq=[A,B]
        ns=[duration(a,b,vc,ac) for a,b in zip(seq,seq[1:])] if cat!='C' else [2*len(types)]
        legs=['A_to_'+cat+'_waypoint',cat+'_waypoint_to_B'] if cat!='C' else ['A_to_B_same_geometry']
        waypoint_rows=[np.r_[q,[-.025,.025]].tolist() for q in seq]
        final[cat]=dict(waypoints_q8=waypoint_rows,leg_names=legs,durations_s=[n*.002 for n in ns],duration_steps=ns,original_A_q8=waypoint_rows[0],original_B_q8=waypoint_rows[-1],choice=pick,start_index=lo,end_index=lo+sum(ns),interpolation='joint_straight_quintic_zero_endpoint_velocity_acceleration',no_new_physical_samples=True)
    assert set(final)=={'A','B','C'},"A/B search found no eligible waypoint"
    save(D/'candidate_paths/spatial_legs.json',dict(schema=1,candidates=final,original_move_B_start_index=lo,original_move_B_end_exclusive=hi,old_reference=sha(BASE/'offline_reference.npz'),nominal_fingers_m=[-.025,.025],mujoco_integrations=0,controller_writes=0,formula='q=a+(b-a)*(10*u^3-15*u^4+6*u^5); 0<=u<=1 per leg'))
    assert np.array_equal(gm.ctrl_at_init,gm.g.d.ctrl) and gm.g.d.time==0
    for cat in ('A','B','C'):
        print(cat,final[cat]['waypoints_q8'],final[cat]['durations_s'],flush=True)
if __name__=='__main__':main()