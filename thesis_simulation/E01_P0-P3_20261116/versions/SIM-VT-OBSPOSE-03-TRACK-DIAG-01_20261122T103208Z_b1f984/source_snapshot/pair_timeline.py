"""Reconstruct every available physical sample and its verbatim reference against the same carton."""
import csv,json,datetime
from collections import Counter
from convex_pair import *
cfgdiag=json.loads((D/'collision_analysis/diagnostic_settings.json').read_bytes())
g=PairGeometry()
src=P/'raw/physics/formal_001/physics_trace.jsonl';ref=P/'plans/native_formal_reference.npz'
source_sha=readonly(src,P);pack_sha=readonly(ref,P)
def vec(d,prefix,data,names):
    d.update({prefix+'_'+k:float(v) for k,v in zip(names,data)})
def dump(name,obj):
    with (D/name).open('x') as f:json.dump(obj,f,indent=2,allow_nan=False);f.write('\n')
with np.load(ref,allow_pickle=False) as z:
    pack=z['refs'].copy();phase=z['phase'].astype(str)
stats=[];rowdata=[];counts=Counter();maxgap=0;events=[];window=[]
pos='x y z'.split();quat='w x y z'.split()
with src.open() as fi,(D/'collision_analysis/pair_distance_timeline.csv').open('x',newline='') as fo:
    wr=None
    for line in fi:
        r=json.loads(line);k=r['step'];q=np.array(r['qpos']);ref8=pack[k];assert np.array_equal(ref8,r['ctrl']) and k==len(stats)
        if k==0:initial=q.copy()
        nominal=combine(q,ref8,ref8[:6],ref8[6:]);obs=g.query(q);pl=g.query(nominal)
        d=dict(step=k,source_step=r['source_step'],phase=r['phase'],clock_s=r['simulated_seconds'],monotonic_ns=r['monotonic_ns'],
              actual_pair_m=obs['distance'],reference_pair_m=pl['distance'],margin_eroded_m=pl['distance']-obs['distance'],
              actual_cert_m=obs['certificate_gap'],reference_cert_m=pl['certificate_gap'],actual_solver=obs['kind'],reference_solver=pl['kind'])
        assert np.allclose(q[8:11],r['target_pos_m'],rtol=0,atol=1e-14) and np.allclose(q[11:15],r['target_quaternion_wxyz'],rtol=0,atol=1e-14)
        for prefix,pair in [('actual_Link8',obs),('reference_Link8',pl)]:
            vec(d,prefix+'_world_p_m',pair['body_pos'],pos);vec(d,prefix+'_world_quat',pair['body_quat'],quat)
            for id,name in enumerate(['link8','carton']):
                if pair['witness'] is not None:vec(d,prefix+'_nearest_'+name+'_m',pair['witness'][id],pos)
                else:d.update({prefix+'_nearest_'+name+'_m_'+c:None for c in pos})
        vec(d,'carton_world_p_m',q[8:11],pos);vec(d,'carton_world_quat',q[11:],quat)
        vec(d,'error_rad',q[:6]-ref8[:6],['J'+str(i) for i in range(1,7)])
        c=[v for v in r['all_pairs'] if {v['geom1'],v['geom2']}=={g.g,g.b}]
        active=[v for v in c if v['efc_address']>=0];d.update(contact_records=len(c),active_constraints=len(active),solver_contact_dist_m=None,
            solver_depth_m=None,normal_force_n=None,efc_address=None,geom1=None,geom2=None,guard_code=r['guard_failure'])
        for col in ['contact_world_p_m','contact_normal_world']:d.update({col+'_'+n:None for n in pos})
        if active:
            assert len(active)==1
            v=active[0];d.update(solver_contact_dist_m=v['distance_m'],solver_depth_m=max(0,-v['distance_m']),normal_force_n=v['normal_force_n'],
                efc_address=v['efc_address'],geom1=v['geom1'],geom2=v['geom2'])
            vec(d,'contact_world_p_m',v['position_m'],pos);vec(d,'contact_normal_world',v['normal_contact_frame'],pos);events.append(dict(d))
        assert (bool(active)==(obs['distance'] < 0)) or abs(obs['distance'])<1e-10
        if wr is None:wr=csv.DictWriter(fo,d.keys());wr.writeheader()
        wr.writerow(d);stats.append((k,r['simulated_seconds'],obs['distance'],pl['distance'],pl['distance']-obs['distance']))
        counts[obs['kind']]+=1;counts[pl['kind']]+=1;maxgap=max(maxgap,obs['certificate_gap'],pl['certificate_gap'])
        if k>=22834:window.append((q,ref8,obs,pl))
assert len(stats)==22836 and len(events)==1
arr=np.array(stats);last=stats[-1];seg=arr[arr[:,0]>=350];steps=seg[:,0].astype(int)
def describe(a):
    i=int(np.argmin(a));diff=np.diff(a)
    return dict(minimum_m=float(a[i]),min_step=int(steps[i]),min_clock_s=float(seg[i,1]),total_adjacent_differences=len(diff),
      decreasing_gt_1nm=int(sum(diff<-1e-9)),increasing_gt_1nm=int(sum(diff>1e-9)),within_1nm=int(sum(abs(diff)<=1e-9)),
      total_change_m=float(a[-1]-a[0]))
threshold=[]
for level in cfgdiag['thresholds_m']:
    row=dict(level_m=level)
    for col,name in [(2,'actual'),(3,'reference')]:
        ids=np.flatnonzero(seg[:,col]<=level)
        row.update({name+'_first_step':int(steps[ids[0]]) if len(ids) else None,
                    name+'_first_clock_s':float(seg[ids[0],1]) if len(ids) else None,
                    name+'_lead_to_stop_s':float((last[0]-steps[ids[0]])*.002) if len(ids) else None,
                    name+'_samples_below':len(ids)})
    threshold.append(row)
with (D/'collision_analysis/distance_crossings.csv').open('x',newline='') as f:
    w=csv.DictWriter(f,threshold[0].keys());w.writeheader();w.writerows(threshold)
data={}
for (q,a,ob,pl),idx in zip(window,['before','at_stop']):
    data[idx+'_reference_vertices']=moved(g.v,pl['geom_tf']);data[idx+'_actual_vertices']=moved(g.v,ob['geom_tf'])
    data[idx+'_carton_vertices']=moved(g.corner,ob['box_tf'])
    data[idx+'_reference_witness']=pl['witness'];data[idx+'_actual_witness']=ob['witness'] if ob['witness'] is not None else np.empty((0,3))
data.update(hull_faces=g.faces,box_faces=g.boxfaces,stop_contact_world=r['unexpected_pairs'][0]['position_m'],
            stop_normal_world=r['unexpected_pairs'][0]['normal_contact_frame'])
np.savez_compressed(D/'collision_analysis/terminal_geometry.npz',**data)
# Separately evaluate references not yet executed against the original settled planning carton.
# This table contains no physical observation of the future.
extra=[]
with (D/'collision_analysis/full_reference_only.csv').open('x',newline='') as f:
    w=csv.writer(f);w.writerow(['packet_step','phase','execution_scope','pair_distance_m','certificate_gap_m'])
    for i,row in enumerate(pack):
        v=g.query(combine(initial,row,row[:6],row[6:]));extra.append(v['distance'])
        w.writerow([i,phase[i],'reference_with_frozen_planning_object',v['distance'],v['certificate_gap']])
mi=int(np.argmin(extra))
s=dict(model_sha256=cfg['model_sha256'],source_sha256=source_sha,trajectory_sha256=pack_sha,records=len(stats),formal_intervals=len(stats)-1,
  independent_physical_source_groups=1,new_steps=0,solver_counts=counts,max_certificate_width_m=maxgap,
  geom_ids=[g.g,g.b],compiled_hull_vertices=len(g.v),compiled_hull_triangles=len(g.faces),frozen_stl_sha256=g.stl_sha,
  positive_distance='closed convex hull/OBB Euclidean clearance certified by witness separation bound; not the monitored contact force',
  negative_distance='origin-to-boundary signed minimum translation of convex Minkowski difference; original MuJoCo signed distance is independently logged',
  stop_contact_row=events[0],last_two=[list(z) for z in stats[-2:]],minimum_strictly_precontact_m=float(arr[:-1,2].min()),
  move_A_actual=describe(seg[:,2]),move_A_reference=describe(seg[:,3]),crossings=threshold,
  full_reference_min_m=float(extra[mi]),full_reference_min_step=mi,full_reference_min_phase=phase[mi],old_native_all_pairs_coverage=json.loads((P/'plans/fcl_actual_references/reference_coverage.json').read_bytes())['continuous_world_lower_m'])
dump('collision_analysis/distance_summary.json',s)
print(json.dumps({k:s[k] for k in ['last_two','move_A_actual','crossings','full_reference_min_step','full_reference_min_m','max_certificate_width_m']}))

