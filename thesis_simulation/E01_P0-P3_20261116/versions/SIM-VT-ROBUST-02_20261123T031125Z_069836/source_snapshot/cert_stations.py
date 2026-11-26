"""Direct FCL at preregistered fractions and explicit original-clock transfer counterexamples."""
import csv,gzip,sys,os
from pathlib import Path
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE))
from cert_native import *
DESIGN=D/'candidate_paths/spatial_legs.json'
def time_at(v):
    if v==0:return 0.
    if v==1:return 1.
    lo,hi=0.,1.
    for _ in range(53):
        u=(lo+hi)/2
        if u**3*(10+u*(-15+6*u))<v:lo=u
        else:hi=u
    return (lo+hi)/2
def fixed_profile(out):
    runs=read(DESIGN);sets=np.load(SETS);E=sets['e6'];K=sets['corners'];X=sets['single'];subset=sets['sampled'];ids=sets['sampled_steps']
    e_old=np.array(read(BASECERT/'joint_box_receipt.json')['fcl_collision_witness']['delta_rad'])
    assert np.all(e_old>=sets['lo']) and np.all(e_old<=sets['hi'])
    offsets=np.vstack([np.zeros(6),X,K,subset,e_old[None,:]])
    cats=['nominal']+['single']*len(X)+['corners']*len(K)+['historical25']*len(subset)+['known_interior']
    errid=np.r_[[-1],np.arange(len(X)),np.arange(len(K)),ids,[-11]]
    with np.load(BASERUN/'offline_reference.npz') as p:oldq=p['q8'];oldphase=p['phase']; simtime=p['time_s']
    roles=read(BASERUN/'segments.json')
    cl=out/'common_other';cl.mkdir()
    prefixpoints=np.array([s['from_q'] for s in roles]+[roles[-1]['to_q']])
    # Include the baseline A->B solely for C; the per-segment field allows exact prefix/suffix extraction.
    bounded_other(prefixpoints,[s['phase'] for s in roles],cl)
    summary={}
    for name,design in runs['candidates'].items():
        dd=out/name;dd.mkdir();points=np.array(design['waypoints_q8']);legs=design['leg_names'];Ts=design['durations_s'];prefix_index=runs['original_move_B_start_index']
        assert np.all(points[:,6:]==[-.025,.025]) and np.array_equal(points[0],oldq[prefix_index]) and np.array_equal(points[-1],oldq[-1])
        rows=[];qprobe=[];desc=[]
        for k,(a,b,T) in enumerate(zip(points[:-1,:6],points[1:,:6],Ts)):
            for j,v in enumerate(np.linspace(0.,1.,17)):
                q=a+v*(b-a);t=time_at(v);tr=sum(Ts[:k])+t*T
                for ei,(e,knd,eid) in enumerate(zip(offsets,cats,errid)):
                    qprobe.append(q+e);desc.append([k,legs[k],v,t,tr,knd,int(eid),ei])
        dist,limits,pairs,contacts=scene_query(qprobe,3);assert limits.all()
        with gzip.open(dd/'station_queries.csv.gz','wt') as f:
            wr=csv.writer(f);wr.writerow(['leg','leg_name','joint_line_fraction','quintic_local_time_fraction','replacement_elapsed_s','category','error_id','offset_lookup']+FIELDS+['world_pair','self_pair','contacts'])
            for m,ddist,pr,c in zip(desc,dist,pairs,contacts):wr.writerow(m+ddist.tolist()+pr.tolist()+[json.dumps(c)])
        with (dd/'stations_for_figure.csv').open('x') as f:
            wr=csv.DictWriter(f,fieldnames=['method','segment','leg_name','leg_progress','local_time_fraction','replacement_s','complete_elapsed_s','category','direct_queries','lowest_world_mm','lowest_self_mm','Link7_table_min_mm','Link7_carton_min_mm','Link8_table_min_mm','Link8_carton_min_mm','limiting_error_id','critical_pair','direct_overlaps']);wr.writeheader()
            for g in range(0,len(desc),len(offsets)):
                leg,nm,v,t,elapsed,*_=desc[g]
                for cat in dict.fromkeys(cats):
                    members=np.array([i+g for i,c in enumerate(cats) if c==cat]);z=dist[members];wi=int(members[np.argmin(z[:,0])]);floor=z.min(0)*1000
                    wr.writerow(dict(method=name,segment=leg,leg_name=nm,leg_progress=v,local_time_fraction=t,replacement_s=elapsed,complete_elapsed_s=prefix_index*.002+elapsed,category=cat,direct_queries=len(members),lowest_world_mm=floor[0],lowest_self_mm=floor[1],Link7_table_min_mm=floor[2],Link7_carton_min_mm=floor[3],Link8_table_min_mm=floor[4],Link8_carton_min_mm=floor[5],limiting_error_id=desc[wi][-2],critical_pair=pairs[wi,0],direct_overlaps=sum(bool(contacts[i]) for i in members)))
        np.savez_compressed(dd/'verification_inputs.npz',q6=np.array(qprobe),offsets=offsets,field_distance_m=dist,field_names=FIELDS,categories=cats,error_ids=errid)
        ob=bounded_other(points[:,:6],legs,dd) if name!='C' else read(cl/'other_certificates.json')['nonfinger_global_lower_m']
        summary[name]=dict(geometry=ref(DESIGN),named_legs=legs,station_count=17*len(legs),actual_native_rows=len(desc),nonfinger_whole_box_other_lower_m=ob,min_field_sample_readout_m=dist.min(0).tolist(),contacts=sum(map(bool,contacts)),native_results=ref(dd/'station_queries.csv.gz'))
    c=runs['candidates']['C']; assert len(c['waypoints_q8'])==2 and np.array_equal(c['waypoints_q8'][0],oldq[prefix_index]) and np.array_equal(c['waypoints_q8'][-1],oldq[-1])
    t0=roles[-1]['begin_index'];oldT=roles[-1]['count']*.002;trace=[]
    for cls in ['corners','joint_box']:
        z=read(BASECERT/(cls+'_receipt.json'))['fcl_collision_witness']; k=z['reference_index'];t=(k-t0)*.002; u=t/oldT;v=u**3*(10+u*(-15+6*u));qbar=oldq[k,:6];e=np.array(z['delta_rad'])
        qa,qb=np.array(c['waypoints_q8'])[:,:6]; assert np.max(np.abs(qbar-(qa+v*(qb-qa))))<1e-12
        s,ok,pr,ct=scene_query([qbar+e]); assert ct[0] and ok[0]
        trace.append(dict(category=cls,original_ref_index=k,original_replacement_elapsed_s=t,new_replacement_elapsed_s=u*c['durations_s'][0],joint_line_fraction=v,reference_q6=qbar.tolist(),error6=e.tolist(),new_static_q8=[*(qbar+e).tolist(),-.025,.025],pair=pr[0].tolist(),collision=ct[0],actual_distance= s[0].tolist(),previous_receipt=ref(BASECERT/(cls+'_receipt.json'))))
    save(out/'C_counterexamples.json',dict(new_queries=trace,retime_ratio=c['durations_s'][0]/oldT,unchanged_joint_segment_endpoints=True,closed_path_position_set_identical=True))
    save(out/'profile_summary.json',summary)
if __name__=='__main__':
    if sys.argv[1]=='launch':launch('station_fcl',Path(__file__).resolve(),[],deps()+[DESIGN])
    else:
        assert os.environ.get('INTEGRATED_SANDBOX')=='1';fixed_profile(Path(os.environ['SIMULATION_VALIDATION_OUTPUT']))

