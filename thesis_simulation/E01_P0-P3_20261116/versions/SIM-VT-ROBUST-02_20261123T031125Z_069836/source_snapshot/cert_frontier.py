"""Give every precision-budget frontier cell a valid lower bound using archived FCL centre distances."""
import csv,gzip,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0,str(Path(__file__).resolve().parent))
from cert_source import *
FIELDS=['world','self','Link7_table','Link7_carton','Link8_table','Link8_carton']
SCALE=np.array([1.,2.,1.,1.,1.,1.])

def resolve(name):
    dest=OUT/('precision_'+name);src=dest/'signed_box';fine=read(src/'result.json')
    coarse=read(OUT/('continuous_'+name)/'signed_box/result.json');base=np.array(coarse['minimum_complete_by_field_m'])
    output=D/'collision_analysis'/('precision_frontier_'+name+'.json');rule=ref(Path(__file__).resolve())
    if fine['pass_positive']:
        return save(output,dict(method=name,target_m=fine['target_floor_m'],first_precision_unresolved=0,new_fcl_queries=0,
                        lower_m=fine['minimum_complete_by_field_m'],whole_domain_positive=True,all_cells_at_target=True,algorithm=rule))
    assert not fine['total_direct_collisions'] and coarse['pass_positive']
    design=read(D/'candidate_paths/legs.json')['candidates'][name];P=np.asarray(design['waypoints_q8'])[:,:6];dq=P[1:]-P[:-1]
    R=np.array(read(OUT/'common_check.json')['radii_m']);travel=abs(dq)@R;one_ms=travel*1.875/np.asarray(design['durations_s'])*.001
    centers=[];dists=[];refs=[];reg=None;positive_min=None
    for trial,tag in [(OUT/('continuous_'+name),'coarse'),(dest,'precise')]:
        with gzip.open(trial/'signed_box/error_region_membership.jsonl.gz','rt') as f:regions=[json.loads(l) for l in f]
        if tag=='precise':reg=regions
        with gzip.open(trial/'signed_box/positive_leaves.csv.gz','rt') as f:
            for index,r in enumerate(csv.DictReader(f)):
                k=int(r['leg']);v=(float(r['v_lo'])+float(r['v_hi']))/2;err=regions[int(r['error_cell'])]
                centers.append(P[k]+v*dq[k]+np.asarray(err['center']));dists.append([float(r['observed_'+c]) for c in FIELDS])
                refs.append((tag,index))
                if tag=='precise':
                    fv=np.array([float(r['lower_'+c]) for c in FIELDS])
                    positive_min=fv if positive_min is None else np.minimum(positive_min,fv)
    with np.load(OUT/'station_fcl'/name/'verification_inputs.npz') as s:
        ns=len(s['q6']); centers.extend(s['q6']);dists.extend(s['field_distance_m']);refs.extend(('station',i) for i in range(ns))
    centers=np.asarray(centers);D0=np.asarray(dists)
    tree=cKDTree(centers*R)
    k=min(len(D0),96);lim=positive_min.copy();remaining=0;frontier=0
    with gzip.open(src/'unresolved.csv.gz','rt') as f:cells=list(csv.DictReader(f))
    with gzip.open(D/'collision_analysis'/('precision_frontier_'+name+'.csv.gz'),'xt') as f:
        out=csv.writer(f);out.writerow(['leg','v_lo','v_hi','error_cell','path_half_m','err_half_m','extra_1ms_m','raw_nearby_lower_world_m','applied_lower_world_m','world_seed','world_seed_index','world_seed_dist_m','distance_to_seed_bound_m','covered_without_new_fcl']+['final_'+c+'_m' for c in FIELDS])
        for start in range(0,len(cells),256):
            seg=cells[start:start+256];i=np.array([int(r['leg']) for r in seg]);a=np.array([float(r['v_lo']) for r in seg]);b=np.array([float(r['v_hi']) for r in seg]);e=[reg[int(r['error_cell'])] for r in seg]
            q=P[i]+(a+b)[:,None]*.5*dq[i]+np.array([r['center'] for r in e]);er=np.array([r['rad'] for r in e]);tm=(b-a)*travel[i]/2
            dst,ix=tree.query(q*R,k=k,p=1)
            # Recompute with direct binary64 formula to match the archived displacement proof.
            dst=np.sum(abs(centers[ix]-q[:,None,:])*R,axis=2)
            local=er+tm+one_ms[i]
            bnds=D0[ix]-(dst+local[:,None])[:,:,None]*SCALE-1e-8
            near=bnds.max(1);y=np.maximum(near,base);y[:,2:]=np.maximum(y[:,2:],y[:,:1])
            lim=np.minimum(lim,y.min(0));remaining+=int(np.count_nonzero(y[:,0]<=fine['target_floor_m']))
            win=bnds[:,:,0].argmax(1)
            for j,r in enumerate(seg):
                w=win[j];n=ix[j,w];out.writerow([*r.values(),tm[j],er[j],one_ms[i[j]],near[j,0],y[j,0],*refs[n],D0[n,0],dst[j,w],True,*y[j]])
            frontier+=len(seg)
    assert frontier==fine['unresolved_leaves'] and np.all(lim>0)
    save(output,dict(method=name,target_m=fine['target_floor_m'],first_precision_unresolved=frontier,new_fcl_queries=0,
                 lower_m=np.maximum(lim,base).tolist(),whole_domain_positive=True,all_cells_at_target=remaining==0,cells_below_precision_target=remaining,
                 reused_observed_fcl_centres=len(centers),nearest_centres_per_cell=k,proof='For each unresolved entire space-time cell, bound from independently queried original global FCL distance minus weighted angular distance to its centre minus full cell radii, time reserve and numerical reserve. Also apply full coarse certificate if stronger. Other certified fine leaves retained.',algorithm=rule))
if __name__=='__main__':
    for name in sys.argv[1:]:resolve(name)

