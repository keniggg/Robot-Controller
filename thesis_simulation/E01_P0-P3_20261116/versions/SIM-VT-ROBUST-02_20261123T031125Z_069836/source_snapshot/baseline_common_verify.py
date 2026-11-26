"""Walk the saved binary cover and reconstruct the positive common-path bounds from raw FCL."""
import csv,gzip,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from baseline_io import D,R,GR,PATH,sha,rd,save
import numpy as np
def main():
    home=D/'continuous_certificates/common_tighter';out=home/'isolated'
    assert rd(out/'isolation_result.json')['passed']
    s=rd(out/'result.json');win=s['windows'];f=s['field_names'];eps=s['budget']['floating_reserve_m'];factor=np.array([1,2,1,1,1,1]);r=np.array(rd(GR/'summary.json')['joint_radius_m']);seg=rd(PATH/'segments.json')[-2];assert seg['phase']=='move_A'
    q=np.array(seg['from_q']);delta=np.array(seg['to_q'])-q;travel=abs(delta)@r;orig=np.load(GR/'coverage_joint_box.npz')['lower_m']
    probes=list(csv.DictReader(gzip.open(out/'native_rows.csv.gz','rt')));seen=set();top={};active={}
    entries=[json.loads(l) for l in gzip.open(out/'tree.jsonl.gz','rt')]
    wid=0;maxdiff=0;worst_q=0
    for i,n in enumerate(entries):
        assert i==n['id'];w=win[n['w']];p=n['parent'];lo=np.asarray(n['lo']);hi=np.asarray(n['hi']);a,b=n['a'],n['b']
        if p>=0:
            anc=entries[p];assert i in anc['children'];assert anc['a']<=a<=b<=anc['b'] and (lo>=anc['lo']).all() and (hi<=anc['hi']).all()
            inherited=np.array(anc['lower'])
        else:
            inherited=orig[w['first']:w['last']+1].min(0)
        if n['query']>=0:
            j=n['query'];rr=probes[j];seen.add(j);assert int(rr['query'])==j
            v=w['u0']+(w['u1']-w['u0'])*(a+b)/2;qc=q+delta*v+(lo+hi)/2
            in8=np.array([float(rr['q%d'%j])for j in range(1,9)])
            worst_q=max(worst_q,float(abs(qc-in8[:6]).max()));assert np.array_equal(in8[6:],[-.025,.025])
            displacement=(hi-lo)@r/2+travel*((w['u1']-w['u0'])*(b-a)/2+1e-12)
            raw=np.array([float(rr[z])for z in f]);bound=raw-displacement*factor-eps;bound[2:]=np.maximum(bound[2:],bound[0]);bound=np.maximum(bound,inherited)
        else:bound=inherited
        maxdiff=max(maxdiff,float(abs(bound-n['lower']).max()))
        if n['children'] is not None:
            l,h=[entries[j]for j in n['children']]
            # Exactly one of the seven coordinates is split at its midpoint.
            f0=np.r_[a,lo];f1=np.r_[b,hi];l0=np.r_[l['a'],l['lo']];l1=np.r_[l['b'],l['hi']];h0=np.r_[h['a'],h['lo']];h1=np.r_[h['b'],h['hi']]
            assert np.array_equal(l0,f0) and np.array_equal(h1,f1)
            z=np.flatnonzero(l1!=f1);assert len(z)==1;z=z[0]
            assert l1[z]==h0[z] and f0[z]<l1[z]<f1[z] and np.array_equal(np.delete(h0,z),np.delete(f0,z))
        else:active[i]=bound
    assert maxdiff<5e-14 and worst_q<5e-14 and len(seen)==len(probes)
    with np.load(out/'strengthened_common.npz') as z:
        idx=z['source_index'];res=z['world_self_and_pairs_m'];old=z['inherited_lower_m'];assert np.array_equal(old,orig[idx]) and np.all(res>=old)
    assert np.allclose(res.min(0),s['minimum_by_field_m'],atol=1e-15,rtol=0)
    for n in ('native_rows.csv.gz','tree.jsonl.gz','terminal_cells.csv.gz','strengthened_common.npz','result.json','isolation_result.json'):top[n]=sha(out/n)
    summary=dict(passed=True,raw_native_states=len(probes),all_probes_referenced=len(seen),tree_nodes_checked=len(entries),terminal_cells=len(active),each_binary_split_checked=True,max_abs_q_readback_rad=worst_q,max_abs_bound_reconstruction_m=maxdiff,non_weaker_all_elements=True,new_integrations=0,files_sha256=top);save(home/'independent_verification.json',summary)
if __name__=='__main__':main()
