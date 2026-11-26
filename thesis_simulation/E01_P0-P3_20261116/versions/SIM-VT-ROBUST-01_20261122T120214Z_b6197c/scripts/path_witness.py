"""Generate per-point curves and identify the provenance of conservative bounds and direct FCL witnesses."""
import csv,gzip,json,sys
from pathlib import Path
import numpy as np
D=Path(__file__).resolve().parent;sys.path.insert(0,str(D))
from path_robust import RAD,GROUPS,error_groups
from path_native_grid import ROOT,OUT,FIELDS,S,read,ref,save
def identify(label):
    src=ROOT/'collision_analysis'/('path_robust_'+label);nomdir=ROOT/'collision_analysis'/('path_grid2_'+label)
    rec=read(src/'summary.json'); assert read(src/'isolation_result.json')['passed']
    err,base,mem=error_groups()
    with np.load(S) as x:E=x['e6'];steps=x['local_step']
    with np.load(nomdir/'nominal_each_2ms.npz') as x:dist=x['distance_m']; index=x['unique_query_index'];phase=x['phase'];ts=x['elapsed_s']
    with np.load(nomdir/'nominal_unique.npz') as x:pairs=x['nearest_pairs'];nomnearest=pairs[x['nearest_lookup']][index]
    with np.load(src/'coverage_map.npz') as x:
        owner=x['owner_by_2ms'];grid=x['temporal_centres'];active=grid[x['extra_fcl']];motion=x['grouped_motion_to_centre_m'];half=x['halfstep_original_curve_m']
    with np.load(OUT/('path_'+label)/'offline_reference.npz') as x:q=x['q8']
    output={}; detail=[]; matrices={}
    for name in GROUPS:
        with np.load(src/('coverage_'+name+'.npz')) as x:L=x['lower_m']; choice=x['used_cell_for_limiting_bound'];headroom=x['mechanical_margin_rad']
        matrices[name]=L
        offsets,radii,labels=err[name]
        pr=src/('probe_'+name+'.npz')
        with np.load(pr) as x:probeq=x['q8'];direct=x['distance_m'];pairs=x['nearest_pairs'][x['nearest_lookup']];refindex=x['center_time_index'];eg=x['delta_group']
        raw_worst={};bound_worst={}
        for col,field in enumerate(FIELDS):
            it=int(np.argmin(L[:,col]));iz=int(choice[it,col]);pidx=int(grid[owner[it]])
            # The attaining query's state is not necessarily the worst member inside its cell.
            if iz>=0:
                kk=int(np.flatnonzero((refindex==pidx)&(eg==iz))[0]);pair=str(pairs[kk,col]) if col<2 else field
                source_identity=int(labels[iz]);shift=offsets[iz];state=probeq[kk]
                far=None
                if name=='empirical':
                    inds=np.flatnonzero(mem['empirical_error_to_cluster']==iz)
                    far=int(steps[inds[np.argmax(abs(E[inds]-shift)@RAD)]])
                boundtype='FCL time/error centre minus weighted error and time movement'
            else:
                pair=str(nomnearest[it,col]) if col<2 else field
                source_identity=int(steps[np.argmax(abs(E)@RAD)]) if name=='empirical' else None
                shift=np.zeros(6);state=q[it];far=None;boundtype='same-time nominal FCL minus whole-set radius and halfstep'
            bound_worst[field]=dict(bound_m=float(L[it,col]),ref_index=it,time_s=float(ts[it]),stage=str(phase[it]),nominal_q8=q[it].tolist(),pair_at_bound_anchoring_query=pair,formula=boundtype,centre_query_reference_index=pidx if iz>=0 else it,centre_error_id=source_identity,actual_cluster_farthest_observed_local_step=far,centre_shift=shift.tolist(),centre_query_q8=state.tolist(),half_step_robot_motion_m=float(half[it]),temporal_centre_motion_m=float(motion[it]) if iz>=0 else 0.)
            k=int(np.argmin(direct[:,col]));j=int(refindex[k]);group=int(eg[k]);raw_worst[field]=dict(reported_m=float(direct[k,col]),ref_index=j,time_s=float(ts[j]),stage=str(phase[j]),error_id=int(labels[group]),error_rad=offsets[group].tolist(),q8=probeq[k].tolist(),pair=str(pairs[k,col]) if col<2 else field,scope='lowest directly queried centre; full-set lower bound recorded separately')
        output[name]=dict(bounds=bound_worst,lowest_direct_probes=raw_worst)
        for phase_name in dict.fromkeys(phase.tolist()):
            sl=np.flatnonzero(phase==phase_name); i=int(sl[np.argmin(L[sl,0])])
            detail.append(dict(path=label,error_set=name,phase=phase_name,count=len(sl),first_ref=int(sl[0]),last_ref=int(sl[-1]),worst_ref=i,worst_time_s=float(ts[i]),world_lower_mm=float(L[i,0])*1000,self_lower_mm=float(L[sl,1].min())*1000,
                Link7_table_lower_mm=L[sl,2].min()*1000,Link7_carton_lower_mm=L[sl,3].min()*1000,Link8_table_lower_mm=L[sl,4].min()*1000,Link8_carton_lower_mm=L[sl,5].min()*1000,limit_headroom_rad=float(headroom[sl].min())))
    save(ROOT/'collision_analysis'/('path_witness_'+label+'.json'),output)
    dest=ROOT/'collision_analysis'/('path_per_point_'+label+'.csv.gz')
    with gzip.open(dest,'wt') as f:
        w=csv.writer(f);w.writerow(['reference_index','simulation_elapsed_s','phase','grid_cell','half_step_m','temporal_offset_m']+['nominal_'+lab+'_m' for lab in FIELDS]+[name+'_'+lab+'_lower_m' for name in GROUPS for lab in FIELDS])
        for i in range(len(q)): w.writerow([i,ts[i],phase[i],owner[i],half[i],motion[i]]+dist[i].tolist()+[v for name in GROUPS for v in matrices[name][i]])
    dest=ROOT/'collision_analysis'/('path_stage_'+label+'.csv')
    with dest.open('x') as f:w=csv.DictWriter(f,fieldnames=list(detail[0]));w.writeheader();w.writerows(detail)
    return rec
if __name__=='__main__':identify(sys.argv[1])

