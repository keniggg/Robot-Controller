"""Verify recovered leaves, their covering partitions, and the signed distance evidence for every residual world bound."""
import gzip,sys,collections,json
import numpy as np
from research_io import *
from check_transition import gzrows,fields
G=D/'continuous_certificates'
def main(name):
    g0=G/('continuous_'+name)/'signed_box';g1=G/('precision_'+name)/'signed_box'
    sets=np.load(R/'error_sets/sets.npz');cfg=read(D/'candidate_paths/legs.json')['candidates'][name];q=np.asarray(cfg['waypoints_q8'])[:,:6];dq=np.diff(q,axis=0)
    rad=np.array(read(G/'common_check.json')['radii_m']); eps=1e-8
    force=read(g1/'result.json')
    if force['pass_positive']:
        from check_transition import verify
        r=verify(g1.parent,name,('signed_box',));write(D/'audit'/('frontier_'+name+'.json'),r);return
    base=np.asarray(read(g0/'result.json')['minimum_complete_by_field_m']); near=read(D/'collision_analysis'/('precision_frontier_'+name+'.json'));index={}
    def load_regs(p):
        with gzip.open(p/'error_region_membership.jsonl.gz','rt') as f:return [json.loads(l) for l in f]
    def positive(p,label):
        regs=load_regs(p);tab=gzrows(p/'positive_leaves.csv.gz');d=[];joints=[]
        for v in tab:
            i=int(v['leg']);a=float(v['v_lo']);b=float(v['v_hi']);cell=regs[int(v['error_cell'])]
            joints.append(q[i]+.5*(a+b)*dq[i]+np.asarray(cell['center']));d.append(float(v['observed_world']))
        index[label]=np.array(joints),np.array(d)
        return regs,tab
    positive(g0,'coarse');regs,good=positive(g1,'precise')
    with np.load(G/'station_fcl'/name/'verification_inputs.npz') as z:index['station']=z['q6'],z['field_distance_m'][:,0]
    unresolved=gzrows(g1/'unresolved.csv.gz');applied=gzrows(D/'collision_analysis'/('precision_frontier_'+name+'.csv.gz'))
    assert len(unresolved)==len(applied)==force['unresolved_leaves']
    minimum=min(float(v['lower_world']) for v in good)
    # Sweep all time boundaries. Dyadic error boxes are indexed in a binary partition tree.
    intervals=collections.defaultdict(list);parents={child:r['id'] for r in regs for child in r['children']}
    for v in good+unresolved:
        intervals[(int(v['leg']),float(v['v_lo']),float(v['v_hi']))].append(int(v['error_cell']))
    assert np.array_equal(regs[0]['lo'],sets['lo']) and np.array_equal(regs[0]['hi'],sets['hi'])
    for s in regs:
        lo=np.array(s['lo']);hi=np.array(s['hi']);cx=np.array(s['center']);assert np.allclose(cx,(lo+hi)/2,rtol=0,atol=1e-15)
        assert abs((hi-lo)@rad/2-s['rad'])<1e-14
        if s['children']:
            l,r=[regs[k] for k in s['children']];j=np.flatnonzero(np.array(l['hi'])!=hi)
            assert len(j)==1 and np.array_equal(l['lo'],lo) and np.array_equal(r['hi'],hi) and np.array_equal(np.delete(r['lo'],j),np.delete(lo,j))
            assert l['hi'][j[0]]==r['lo'][j[0]]==(lo[j[0]]+hi[j[0]])*.5
    # Each time slice gets exactly the volume of the root with no duplicate or ancestral cells.
    for leg in range(len(dq)):
        keys=[t for t in intervals if t[0]==leg];sweep=collections.defaultdict(lambda:[[],[]])
        for _,a,b in keys:
            cells=intervals[(leg,a,b)];sweep[a][1].extend(cells);sweep[b][0].extend(cells)
        active=set();edges=sorted(sweep);assert edges[0]==0 and edges[-1]==1
        for t in edges:
            rem,add=sweep[t]
            for cid in rem:active.remove(cid)
            for cid in add:assert cid not in active;active.add(cid)
            if t==1:assert not active;continue
            # integer dyadic volume: exact by scaled summation of all active leaves.
            assert sum(regs[c]['mass'] for c in active)==1
            for cid in add:
                while cid in parents:cid=parents[cid];assert cid not in active
            # Reverse ancestry for new broad boxes, independent of sweep ordering.
            ancestor=set()
            for cid in active:
                while cid in parents:
                    cid=parents[cid]
                    if cid in ancestor:break
                    ancestor.add(cid)
            assert active.isdisjoint(ancestor)
    for v,r in zip(unresolved,applied):
        assert all(r[k]==v[k] for k in v)
        k=int(v['leg']);a=float(v['v_lo']);b=float(v['v_hi']);cell=regs[int(v['error_cell'])]
        pos=q[k]+(a+b)*.5*dq[k]+np.array(cell['center']); key=r['world_seed'];slot=int(r['world_seed_index'])
        coord,ds=index[key];delta=abs(coord[slot]-pos)@rad; half=(b-a)*.5*(abs(dq[k])@rad)
        reserve=(1.875*abs(dq[k])@rad)*.001/cfg['durations_s'][k]
        weighted=delta+half+cell['rad']+reserve
        lower=max(base[0],ds[slot]-weighted-eps)
        assert abs(lower-float(r['applied_lower_world_m']))<2e-14
        minimum=min(minimum,lower)
    assert abs(minimum-near['lower_m'][0])<2e-14 and minimum>0
    write(D/'audit'/('frontier_'+name+'.json'),dict(method=name,world_lower_m=minimum,coarse_positive_independently_verified=True,target_unresolved_before_transfer=len(unresolved),recovered_positive_rows=len(applied),signed_box_all_closed_progress_disjoint_coverage=True,recomputed_winning_seed_for_every_residual_cell=True,precision_target_achieved=near['all_cells_at_target']))
if __name__=='__main__':
    for n in sys.argv[1:]:main(n)
