"""Extract original closest-pair receipts, preserving full-path and achieved-prefix denominators."""
import csv,json
import numpy as np
from parent_identity import D,P,h,read
def main():
    receipt=read(P/'plans/fcl_actual_references/reference_coverage.json')
    with np.load(P/'plans/native_formal_reference.npz') as z:
        refs=z['refs'];phase=z['phase']
    seen={};sources=[]
    for b in receipt['native_batches']:
        p=__import__('pathlib').Path(b['native_result']['path']);assert h(p)==b['native_result']['sha256']
        sources.append(dict(path=str(p),sha256=h(p)))
        a=read(p);assert a['verified'] in (True,'true')
        for k,r in enumerate(a['reference_checks'],b['first']):
            assert r['valid'] in (True,'true') and np.array_equal(np.asarray(r['positions'],float),refs[k,:6])
            z=(k,k+128,(k+128)*.002,phase[k],float(r['world_distance_m']),r['world_pair_1'],r['world_pair_2'],float(r['self_distance_m']),r['self_pair_1'],r['self_pair_2'])
            if k in seen:assert seen[k]==z
            seen[k]=z
    assert len(seen)==35665
    keys=['index','source_step','planned_clock_s','phase','min_world_m','world_a','world_b','min_self_m','self_a','self_b']
    data=list(seen.values())
    with (D/'collision_analysis/reference_native_minima.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(keys);w.writerows(data)
    def entry(r):return dict(zip(keys,r))
    out=dict(batch_sources=sources,unique_reference_rows=len(data),source_groups=1,full_path_min=entry(min(data,key=lambda r:r[4])),
        executed_prefix_min=entry(min(data[:22836],key=lambda r:r[4])),last_before_contact=entry(data[22834]),at_physical_stop=entry(data[22835]),
        continuous_world_lower_m=receipt['continuous_world_lower_m'],physical_steps_added=0,
        scope='Original FCL minimum over all checked world pairs; use as pair-specific distance only if returned closest pair is Link8/diagnostic_target.')
    (D/'results/reference_native_readback.json').write_text(json.dumps(out,indent=2)+'\n')
    print(out['full_path_min'],out['executed_prefix_min'],out['at_physical_stop'])
if __name__=='__main__':main()
