"""Independent arithmetic and coverage checks on the new native continuous-collision certificates."""
import csv,gzip
import numpy as np
from research_io import *
fields=['world','self','Link7_table','Link7_carton','Link8_table','Link8_carton']
factor=np.array([1.,2.,1.,1.,1.,1.])
def gzrows(p):
    with gzip.open(p,'rt') as f:return list(csv.DictReader(f))
def verify(root,method,sets=('signed_box','single','nominal','empirical','corners','registered25','known_interior')):
    cv=read(D/'candidate_paths/legs.json')['candidates'][method];q=np.array(cv['waypoints_q8'])[:,:6];qc=np.diff(q,axis=0)
    rad=np.array(read(D/'continuous_certificates/common_check.json')['radii_m']);eps=1e-8; rec=[]
    arfile=R/'error_sets/sets.npz'
    with np.load(arfile) as z: E=z['e6'];corn=z['corners'];single=z['single'];l=z['lo'];h=z['hi'];sam=z['sampled']
    for name in sets:
        base=root/name;summary=read(base/'result.json');data=gzrows(base/'positive_leaves.csv.gz')
        with gzip.open(base/'error_region_membership.jsonl.gz','rt') as f: regs=[json.loads(x) for x in f]
        parents={j:r['id'] for r in regs for j in r['children']}
        roots=[r for r in regs if r['id'] not in parents]
        if name=='signed_box':
            assert len(roots)==1 and np.array_equal(roots[0]['lo'],l) and np.array_equal(roots[0]['hi'],h)
        if name=='empirical':assert sorted(j for r in roots for j in r['error_set_indices'])==list(range(len(E)))
        for r in regs:
            a,b,mid=np.array(r['lo']),np.array(r['hi']),np.array(r['center'])
            if name=='empirical':
                v=E[r['error_set_indices']];Rerr=np.max(np.abs(v-mid)@rad);assert np.array_equal(E[r['label']-1],mid)
            elif name=='signed_box':Rerr=((b-a)/2)@rad;assert np.allclose(mid,(a+b)/2,rtol=0,atol=1e-15)
            else:
                arr={'single':single,'corners':corn,'registered25':sam}.get(name)
                if arr is not None:assert np.array_equal(arr[r['error_set_indices'][0]],mid)
                Rerr=0
            assert abs(Rerr-r['rad'])<2e-14
            if not r['children']:continue
            left,right=[regs[j] for j in r['children']]
            if name=='signed_box':
                assert np.array_equal(a,left['lo']) and np.array_equal(b,right['hi'])
                assert np.array_equal(left['hi'],right['hi']) is False
                axis=np.where(b!=np.array(left['hi']))[0];assert len(axis)==1
                v=axis[0];assert left['hi'][v]==right['lo'][v] and np.array_equal(np.delete(right['lo'],v),np.delete(a,v))
            elif name=='empirical':
                assert sorted(left['error_set_indices']+right['error_set_indices'])==sorted(r['error_set_indices'])
        if not summary['pass_positive']:
            rec.append(dict(category=name,complete=False,open=summary['unresolved_leaves']));continue
        assert not gzrows(base/'unresolved.csv.gz') and summary['total_direct_collisions']==0
        # Check exact geometric disjointness, not only the floating point sum of leaf volumes.
        for k in range(len(qc)):
            leaves=[v for v in data if int(v['leg'])==k]
            boundaries=sorted(set(float(v[field]) for v in leaves for field in ['v_lo','v_hi']))
            assert boundaries[0]==0 and boundaries[-1]==1
            for sa,sb in zip(boundaries,boundaries[1:]):
                active=[int(v['error_cell']) for v in leaves if float(v['v_lo'])<=sa and float(v['v_hi'])>=sb]
                assert len(set(active))==len(active)
                nodes=set(active)
                assert abs(sum(regs[i]['mass'] for i in nodes)-1)<1e-11
                for i in active:
                    while i in parents:
                        i=parents[i];assert i not in nodes
        m=np.full(6,np.inf);actual=np.full(6,np.inf)
        for v in data:
            k=int(v['leg']); rr=regs[int(v['error_cell'])];dr=(float(v['v_hi'])-float(v['v_lo']))*0.5*(abs(qc[k])@rad)
            assert abs(float(v['path_half_arc_m'])-dr)<2e-14
            assert abs(float(v['error_radius_m'])-rr['rad'])<2e-14
            extra=float(v['one_ms_extra_m']);assert extra+1e-14>=1.875*abs(qc[k])@rad/cv['durations_s'][k]*.001
            d=np.array([float(v['observed_'+s]) for s in fields]);lower=d-factor*(dr+rr['rad']+extra)-eps
            lower[2:]=np.maximum(lower[2:],lower[0])
            assert np.allclose(lower,[float(v['lower_'+s]) for s in fields],rtol=0,atol=2e-14)
            assert min(lower)>0
            m=np.minimum(lower,m);actual=np.minimum(d,actual)
        assert np.allclose(m,summary['minimum_complete_by_field_m'],atol=1e-14,rtol=0)
        rec.append(dict(category=name,complete=True,covered_legs=len(qc),error_domain_roots=len(roots),leaves=len(data),unresolved=0,lower_m=m.tolist(),sampled_centres_min_m=actual.tolist()))
    return rec
if __name__=='__main__':
    import sys
    base=D/'continuous_certificates'
    if len(sys.argv)>2:
        key,n=sys.argv[1:3];dest=base/key;output=verify(dest,n,('signed_box',))
    else:
        output={n:verify(base/('continuous_'+n),n) for n in 'AB'};key='both_methods'
    write(D/'audit'/('independent_'+key+'.json'),output)
