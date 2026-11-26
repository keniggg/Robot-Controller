"""Supplement inherited rows only; closed time and joint-error box proof from one native FCL process."""
import csv,gzip,heapq,itertools,json,os,subprocess,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from baseline_io import D,R,C,PATH,GR,verified,rd,save,sha
import numpy as np
ROOT=D/'continuous_certificates/common_tighter'
PARAM=dict(goal_m=.003245505,max_new_native_rows=16384,block_rows=160,floating_reserve_m=1e-8,scope='only inherited rows with world lower bound below target; each closed original half-step interval mapped through original quintic, full signed six-axis box, exact nominal slides',policy='prior original 16 disjoint error cells, split largest surface displacement between path-parameter and weighted joint widths, lowest world lower bound first; leave accepted and inherited positive bounds untouched')
def run(out):
    assert os.environ.get('INTEGRATED_SANDBOX')=='1'
    verified();opt=rd(ROOT/'protocol.json');assert opt==PARAM
    sys.path.insert(0,str(R/'scripts'))
    from endpoint_native import EXE,URDF,SRDF,CONF,ASSET,SOURCE
    c=np.load(GR/'coverage_map.npz');old=np.load(GR/'coverage_joint_box.npz')['lower_m'];q=np.load(PATH/'offline_reference.npz');phase=q['phase'];ref=q['q8']
    rad=np.array(rd(GR/'summary.json')['joint_radius_m']);factor=np.array([1,2,1,1,1,1]);names=rd(GR/'summary.json')['fields'];goal=opt['goal_m'];eps=opt['floating_reserve_m']
    prior=np.load(D/'continuous_certificates/common_bounds.npz');idx=prior['source_index'];assert np.allclose(prior['joint_box'],old[idx],rtol=0,atol=1e-13)
    weak=idx[old[idx,0]<goal];weakmove=weak[phase[weak]=='move_A'];hold=weak[phase[weak]=='hold_A'];assert len(weakmove)==619 and len(hold)==667 and len(weak)==len(weakmove)+len(hold)
    cuts=np.split(weakmove,np.flatnonzero(np.diff(weakmove)!=1)+1)+[hold]
    seg=next(v for v in rd(PATH/'segments.json') if v['phase']=='move_A')
    start=seg['begin_index'];count=seg['count'];qa=np.array(seg['from_q']);dq=np.array(seg['to_q'])-qa
    def p(t):
        x=np.clip((np.asarray(t)-start)/count,0,1)
        return x**3*(10+x*(-15+6*x))
    def qarm(v):return qa+dq*v
    # Fixed neighboring holds extend the constant endpoint outside the move_A polynomial.
    ua=p(weak-.5);ub=p(weak+.5);assert np.all(ub>=ua-1e-14)
    assert np.array_equal(ref[weak][:,6:],np.tile([-.025,.025],(len(weak),1)))
    assert np.max(np.abs(qarm(p(weak)[:,None])-ref[weak,:6]))<1e-13
    # Floating evaluation of the original scalar polynomial can differ by a few ulps from the endpoint.
    # Add a uniform outward one-trillionth of path progress to the closed extent; bound it with the same rigid radius.
    travel=float(abs(dq)@rad);scalar_roundoff=1e-12
    eb_lo=c['cell_low'];eb_hi=c['cell_high'];z=np.load(R/'error_sets/sets.npz');low=z['lo'];high=z['hi']
    assert np.all(eb_lo>=low) and np.all(eb_hi<=high) and abs(np.sum(np.prod((eb_hi-eb_lo)/(high-low),axis=1))-1)<1e-13
    window=[];nodes=[];todo=[];counter=itertools.count()
    def new(w,a,b,elo,ehi,parent,lb):
        k=len(nodes);nodes.append(dict(w=w,a=a,b=b,lo=elo,hi=ehi,parent=parent,lower=lb.copy(),children=None,query=-1));heapq.heappush(todo,(lb[0],next(counter),k));return k
    for w,ii in enumerate(cuts):
        a,b=map(float,(p(ii[0]-.5),p(ii[-1]+.5)));lo=float(min(a,b));hi=float(max(a,b))
        lo=max(0,lo-scalar_roundoff);hi=min(1,hi+scalar_roundoff)
        window.append(dict(first=int(ii[0]),last=int(ii[-1]),u0=lo,u1=hi,base_min=old[ii].min(axis=0).tolist(),phase=str(phase[ii[0]])))
        for l,h in zip(eb_lo,eb_hi):new(w,0.,1.,l,h,-1,old[ii].min(0))
    cache={};newcount=0;rawrows=[];passes=0
    guard=rd(D/'collision_analysis/baseline_native_import_r2/replayed.json')['scene_and_acm'];rsha=sha(SOURCE)
    with (out/'native.stderr.log').open('w') as err,subprocess.Popen([str(x) for x in [EXE,URDF,SRDF,CONF,ASSET,SOURCE]],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err,text=True,bufsize=1) as worker:
        while todo and newcount<opt['max_new_native_rows']:
            chosen=[];keys={};headroom=opt['max_new_native_rows']-newcount
            target=min(opt['block_rows'],headroom)
            while todo and len(chosen)<target:
                _,__,k=heapq.heappop(todo);node=nodes[k];w=window[node['w']]
                center=(node['a']+node['b'])/2;u=w['u0']+(w['u1']-w['u0'])*center
                qs=qarm(u)+(node['lo']+node['hi'])/2;key=qs.tobytes();chosen.append((k,key))
                if key not in cache:keys[key]=qs
            if keys:
                inp=[np.r_[v,[-.025,.025]].tolist() for v in keys.values()]
                worker.stdin.write(json.dumps(dict(operation='inspect_archived_or_counterfactual_states',source_sha256=rsha,detailed=True,states=inp))+'\n');worker.stdin.flush()
                while True:
                    line=worker.stdout.readline()
                    if not line:raise RuntimeError('native ended before diagnostic results')
                    if line.startswith('SIM_RESULT '):break
                receipt=json.loads(line[11:]);found=receipt['rows']
                for field in ('source_sha256','mujoco_model_sha256','collision_acm_before','collision_acm_after','world_objects','hardware_connected','planning_permission','ros_connections'):
                    assert receipt[field]==guard[field],field
                assert len(found)==len(inp)
                for key,req,r in zip(keys,inp,found):
                    assert r['bounds']=='true' and r['collision']=='false' and np.array_equal(np.array(r['q8_readback'],float),req)
                    dist=np.array([float(r['world']),float(r['self'])]+[float(r['pairs'][f]) for f in names[2:]])
                    assert np.min(dist)>0
                    cache[key]=(newcount,dist);rawrows.append([newcount,*req,*dist,r['world_a']+'/'+r['world_b'],r['self_a']+'/'+r['self_b']]);newcount+=1
            for k,key in chosen:
                n=nodes[k];w=window[n['w']];query,ds=cache[key];n['query']=query
                weights=rad*(n['hi']-n['lo'])/2;time_rad=travel*(w['u1']-w['u0'])*(n['b']-n['a'])/2
                den=time_rad+weights.sum()+scalar_roundoff*travel;updated=ds-factor*den-eps
                # All collision-free world pairs have the same world-minimum lower floor.
                updated[2:]=np.maximum(updated[2:],updated[0]);n['lower']=np.maximum(n['lower'],updated)
                if n['lower'][0]>=goal:passes+=1;continue
                if n['parent']>=0 and min(ds[0],ds[1])<goal:
                    # A queried admissible centre upper-bounds the best possible minimum. Preserve current lower.
                    n['centre_below_goal']=True;continue
                axis=int(np.argmax(weights));a,b=n['a'],n['b'];lo=n['lo'];hi=n['hi'];lb=n['lower']
                if time_rad>weights[axis]:
                    v=(a+b)/2;args=[(a,v,lo,hi),(v,b,lo,hi)]
                else:
                    mid=(lo[axis]+hi[axis])/2;left=hi.copy();right=lo.copy();left[axis]=right[axis]=mid
                    args=[(a,b,lo,left),(a,b,right,hi)]
                n['children']=[new(n['w'],*s,k,lb) for s in args]
        worker.stdin.close();assert worker.wait(timeout=30)==0
    outlow=old.copy();states=0;leafrows=[];coverage=np.zeros(len(window));failed=0
    # Every terminal leaf, including budget residuals, already carries a valid ancestral/inherited bound.
    local=[np.full_like(old[ii],np.inf) for ii in cuts]
    for i,n in enumerate(nodes):
        if n['children'] is not None:continue
        w=n['w'];win=window[w];a=win['u0']+(win['u1']-win['u0'])*n['a'];b=win['u0']+(win['u1']-win['u0'])*n['b']
        ii=cuts[w];p0=np.clip(p(ii-.5)-scalar_roundoff,0,1);p1=np.clip(p(ii+.5)+scalar_roundoff,0,1)
        mask=(p0<=b+1e-15)&(p1>=a-1e-15);local[w][mask]=np.minimum(local[w][mask],n['lower'])
        volume=np.prod((n['hi']-n['lo'])/(high-low));coverage[w]+=(n['b']-n['a'])*volume
        failed+=int(n['lower'][0]<goal)
        leafrows.append([i,w,n['a'],n['b'],volume,n['query'],*(n['lower'].tolist()),*n['lo'].tolist(),*n['hi'].tolist(),n['parent']])
    assert np.allclose(coverage,1.,atol=1e-10,rtol=0)
    for ii,loc in zip(cuts,local):
        assert np.isfinite(loc).all()
        outlow[ii]=np.maximum(outlow[ii],loc)
    untouched=np.setdiff1d(idx,weak);assert np.array_equal(outlow[untouched],old[untouched])
    globalmin=outlow[idx].min(0);weakmin=outlow[weak].min(0)
    for file,head,rows in [('native_rows.csv.gz',['query']+['q%d'%j for j in range(1,9)]+names+['world_pair','self_pair'],rawrows),('terminal_cells.csv.gz',['node','window','local_u_lo','local_u_hi','error_mass','direct_query']+['lower_'+k for k in names]+['elo%d'%j for j in range(1,7)]+['ehi%d'%j for j in range(1,7)]+['parent'],leafrows)]:
        with gzip.open(out/file,'wt') as f:ww=csv.writer(f);ww.writerow(head);ww.writerows(rows)
    # Preserve ancestral certificate provenance, including nodes from which budgeted leaves inherited their bounds.
    with gzip.open(out/'tree.jsonl.gz','wt') as f:
        for i,node in enumerate(nodes):
            record={k:(v.tolist() if hasattr(v,'tolist') else v) for k,v in node.items()};record['id']=i;f.write(json.dumps(record,separators=(',',':'))+'\n')
    np.savez_compressed(out/'strengthened_common.npz',source_index=idx,world_self_and_pairs_m=outlow[idx],inherited_lower_m=old[idx],phase=phase[idx],field_names=names)
    save(out/'result.json',dict(passed_positive=bool(np.min(globalmin)>0),goal_proved_complete=bool(globalmin[0]>=goal),source_time_rows=len(idx),weak_rows=len(weak),unchanged_rows=len(untouched),
       new_native_processes=1,new_native_center_rows=newcount,terminal_cells=len(leafrows),unresolved_goal_cells=failed,window_mass_by_local_progress_x_box=coverage.tolist(),windows=window,minimum_by_field_m=globalmin.tolist(),prior_minimum_by_field_m=old[idx].min(0).tolist(),weak_minimum_m=weakmin.tolist(),
       field_names=names,world_argmin_source_row=int(idx[np.argmin(outlow[idx,0])]),self_argmin_source_row=int(idx[np.argmin(outlow[idx,1])]),world_minimum_by_stage_m={s:float(outlow[idx[phase[idx]==s],0].min()) for s in np.unique(phase[idx])},goal_rows_before=int((old[idx,0]>=goal).sum()),goal_rows_after=int((outlow[idx,0]>=goal).sum()),budget=opt,physical_steps=0,control_writes=0))
def launch():
    ROOT.mkdir();save(ROOT/'protocol.json',PARAM)
    inputs=rd(D/'configs/frozen_sources_fcl_roster_import_r2.json')['canonical_source_sha256'];inputs.update({str(x.resolve()):sha(x) for x in [Path(__file__),ROOT/'protocol.json',D/'continuous_certificates/common_bounds.npz',D/'collision_analysis/baseline_native_import_r2/replayed.json']})
    roster=ROOT/'source_roster.json';save(roster,dict(canonical_source_sha256=inputs));cpus=sorted(os.sched_getaffinity(0));cmd=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(ROOT/'isolated'),'--source-manifest',str(roster),'--storage-backend','ssd','--cpus',str(cpus[0]),'--timeout-sec','1300','--',str(Path(__file__).resolve()),'child']
    env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1','OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'};env.pop('PYTHONPATH',None)
    with (ROOT/'launch.log').open('x') as f:subprocess.run(cmd,cwd=HERE/'baseline_platform',env=env,stdout=f,stderr=subprocess.STDOUT,timeout=1320,check=True)
if __name__=='__main__':run(Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])) if sys.argv[-1]=='child' else launch()
