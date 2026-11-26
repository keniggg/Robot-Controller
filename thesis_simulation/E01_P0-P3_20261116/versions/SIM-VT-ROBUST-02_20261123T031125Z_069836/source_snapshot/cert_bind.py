"""Bind exact geometric certificates to the final offline quintic time map without changing a source file."""
import csv, functools,gzip,math,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent))
from cert_source import *

@functools.lru_cache(None)
def time_fraction(v):
    if v==0. or v==1.:return v
    lo,hi=0.,1.
    for _ in range(54):
        mid=(lo+hi)/2; s=mid**3*(10+mid*(-15+6*mid))
        if s<v:lo=mid
        else:hi=mid
    return (lo+hi)/2

def binding():
    plan=read(D/'candidate_paths/legs.json');spatial=read(D/'candidate_paths/spatial_legs.json')
    parent=BASERUN/'offline_reference.npz';assert sha(parent)==plan['old_reference']
    rows={}; original=np.load(parent);T0=original['time_s'];q0=original['q8'];p0=original['phase']
    output=D/'collision_analysis/station_profile_final.csv'
    with output.open('x') as out:
        wr=None
        for name,p in plan['candidates'].items():
            refpath=D/p['trajectory_path'];assert sha(refpath)==p['trajectory_sha256']
            z=np.load(refpath);q,t,ph=z['ref'],z['t_s'],z['phase']
            test=spatial['candidates'][name];P=np.asarray(p['waypoints_q8']);assert np.array_equal(P,test['waypoints_q8'])
            prefix,suffix=p['prefix_rows'],p['suffix_rows']
            assert np.array_equal(q[:prefix],q0[:prefix]) and np.array_equal(ph[:prefix],p0[:prefix]) and np.array_equal(t[:prefix],T0[:prefix])
            assert np.array_equal(q[-suffix:],q0[-suffix:]) and np.array_equal(ph[-suffix:],p0[-suffix:])
            assert np.all(q[:,6:]==[-.025,.025]) and np.all(np.abs(np.diff(t)-.002)<2e-14)
            assert np.all(np.asarray(p['durations_s'])>=np.asarray(test['durations_s']))
            err=[]
            for j,seg in enumerate(p['leg_global_index']):
                i,k=seg['begin_index'],seg['end_index_inclusive'];T=p['durations_s'][j]
                assert abs((k-i)*.002-T)<1e-12
                u=np.arange(k-i+1)/(k-i);v=u**3*(10+u*(-15+6*u))
                diff=np.max(np.abs(q[i:k+1]-(P[j]+v[:,None]*(P[j+1]-P[j]))))
                assert diff<1e-14;err.append(float(diff))
            if name=='C':
                first,last=p['leg_global_index'][0]['begin_index'],p['leg_global_index'][0]['end_index_inclusive'];assert np.array_equal(q[first:last+1:2],q0[first:first+(last-first)//2+1])
            rows[name]=dict(trajectory=ref(refpath),geometry=ref(D/'candidate_paths/spatial_legs.json'),final_manifest=ref(D/'candidate_paths/legs.json'),
                  full_n=len(q),identical_prefix_rows=prefix,identical_hold_B_suffix_rows=suffix,source_quintic_check_max_abs=err,
                  leg_bounds=p['leg_global_index'],preliminary_durations_s=test['durations_s'],final_durations_s=p['durations_s'],
                  phase_grid_s=.002,exact_line_waypoints_preserved=True,preliminary_halfstep_overbounds_final=True,
                  full_path_final_s=t[-1],all_final_fingers_exact_m=[-.025,.025],C_even_index_matches_entire_old_move='checked' if name=='C' else None)
            with (OUT/'station_fcl'/name/'stations_for_figure.csv').open() as inp:
                for row in csv.DictReader(inp):
                    j=int(row['segment']);v=float(row['leg_progress']);a=p['leg_global_index'][j]['begin_index'];u=time_fraction(v);l=u*p['durations_s'][j]
                    row['preliminary_replacement_s']=row.pop('replacement_s')
                    row['preliminary_complete_elapsed_s']=row.pop('complete_elapsed_s')
                    row['final_replacement_s']=sum(p['durations_s'][:j])+l
                    row['final_complete_elapsed_s']=a*.002+l;row['final_reference_fractional_index']=a+l/.002
                    if wr is None:wr=csv.DictWriter(out,fieldnames=row);wr.writeheader()
                    wr.writerow(row)
    save(OUT/'final_path_binding.json',dict(parent_trajectory=ref(parent),methods=rows,station_timeline=ref(output)))
def time_leaves():
    plans=read(D/'candidate_paths/legs.json')['candidates']; dest=OUT/'final_leaf_times';dest.mkdir(exist_ok=True)
    for name in ('A','B'):
        p=plans[name]
        for run in ('continuous','precision'):
            src=OUT/(run+'_'+name)
            for res in sorted(src.glob('*/positive_leaves.csv.gz')):
                result=dest/(run+'_'+name+'_'+res.parent.name+'.csv.gz')
                if result.exists():continue
                with gzip.open(res,'rt') as inp,gzip.open(result,'xt') as out:
                    rd=csv.DictReader(inp);wr=csv.writer(out);wr.writerow(['leg','v_lo','v_hi','error_cell','global_time_lo_s','global_time_hi_s','final_ref_index_lo','final_ref_index_hi','continuous_world_lower_m','continuous_self_lower_m'])
                    for row in rd:
                        j=int(row['leg']);a=p['leg_global_index'][j]['begin_index'];T=p['durations_s'][j]
                        t1=a*.002+time_fraction(float(row['v_lo']))*T;t2=a*.002+time_fraction(float(row['v_hi']))*T
                        wr.writerow([j,row['v_lo'],row['v_hi'],row['error_cell'],t1,t2,t1/.002,t2/.002,row['lower_world'],row['lower_self']])
if __name__=='__main__':
    if sys.argv[1]=='bind':binding()
    else:time_leaves()

