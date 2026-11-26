"""Read the sealed proof inputs and recalculate domain coverage, metric ordering and trajectory identities."""
import csv,gzip,json,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent))
from cert_source import *
def readback():
    inp=D/'collision_analysis/certificate_comparison.csv';rows=list(csv.DictReader(inp.open()));assert len(rows)==21
    runs=('station_fcl','continuous_A','continuous_B','precision_A','precision_B')
    results={}
    for trial in runs:
        iso=read(OUT/trial/'isolation_result.json');assert iso['passed'] and iso['returncode']==0
        assert not any(iso[k] for k in ('source_changed','import_violations','boundary_attempts'))
        results[trial]=dict(wall_seconds=iso['wall_sec'],receipt=ref(OUT/trial/'isolation_result.json'))
    moments={}
    for name in 'AB':
        s=read(D/'collision_analysis'/('precision_frontier_'+name+'.json'))
        assert s['whole_domain_positive']
        p=OUT/('precision_'+name)/'signed_box';meta=read(p/'result.json')
        budget_mass=np.array(meta['audit_mass_certified_by_leg']);initial=budget_mass.copy()
        with gzip.open(p/'error_region_membership.jsonl.gz','rt') as f: region=[json.loads(a) for a in f]
        with gzip.open(p/'unresolved.csv.gz','rt') as f:
            for c in csv.DictReader(f): budget_mass[int(c['leg'])]+=(float(c['v_hi'])-float(c['v_lo']))*region[int(c['error_cell'])]['mass']
        assert np.allclose(budget_mass,1,rtol=0,atol=1e-10)
        if s['first_precision_unresolved']:
            z=D/'collision_analysis'/('precision_frontier_'+name+'.csv.gz')
            with gzip.open(z,'rt') as f:
                frows=list(csv.DictReader(f));assert len(frows)==s['first_precision_unresolved'] and all(float(r['applied_lower_world_m'])>0 for r in frows)
            mass=np.array(initial)
            for c in frows:mass[int(c['leg'])]+=(float(c['v_hi'])-float(c['v_lo']))*region[int(c['error_cell'])]['mass']
            assert np.allclose(mass,1,rtol=0,atol=1e-10)
        r=next(x for x in rows if x['method']==name and x['category']=='signed_box')
        assert 0<float(r['full_path_lower_mm'])<=float(r['transition_lower_mm'])<=float(r['transition_direct_probed_upper_mm'])
        moments[name]=dict(continuous_positive_mass_by_leg=budget_mass.tolist(),adaptive_target_closed_mass_by_leg=initial.tolist(),first_precision_unresolved=s['first_precision_unresolved'],
                  loose_bound_certifies_every_cell=True,full_path_lower_mm=float(r['full_path_lower_mm']),transition_signed_box_lower_mm=float(r['transition_lower_mm']))
    for v in read(OUT/'station_fcl/C_counterexamples.json')['new_queries']:
        assert v['collision'] and float(v['collision'][0][2])>0
    assert all(row['coverage_status']=='REFUTED_BY_FCL' for row in rows if row['method']=='C' and row['category'] in ('corners','known_interior','signed_box'))
    save(OUT/'scientific_readback.json',dict(all_passed=True,original_isolation=results,summary_rows=len(rows),certificate=ref(inp),cover=moments,motion_permission=False))
if __name__=='__main__':readback()

