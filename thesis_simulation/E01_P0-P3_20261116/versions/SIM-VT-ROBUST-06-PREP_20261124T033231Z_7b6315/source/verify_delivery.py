"""Cross-check gate decisions, key numeric values and figure lineage before sealing."""
import ast,csv,hashlib,json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def h(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def j(rel):return json.loads((ROOT/rel).read_bytes())
def verify():
    for p in ROOT.rglob('*.py'):ast.parse(p.read_text())
    assert (ROOT/'audit/parent_before.csv').read_bytes()==(ROOT/'audit/parent_after.csv').read_bytes()
    dec=j('results/decision.json')
    assert dec['first_integration']=='BLOCKED' and all(x==0 for x in dec['zeros'].values()) and dec['formal_M0_M6']=='HOLD'
    run=dec['static_pipeline']
    rr=j(run+'/pipeline.json');assert rr['checked_pairs']==85 and rr['dispatched_references']==0
    assert j(run+'/exit.json')['returncode']==0 and rr['source_state_integration_sha256']==rr['final_state_integration_sha256']
    receipt=j(run+'/measured/metrics.json')['stops'][0];assert receipt['freeze_to_settled_travel']['status']=='UNKNOWN'
    for key,val in j(run+'/launch.json')['source_sha256'].items():
        paths=list((ROOT/'source').glob(key))+list((ROOT/'geometry').glob(key))+list((ROOT/'models/stop_bench').glob(key))
        assert len(paths)==1 and h(paths[0])==val,(key,val)
    archive=j('measurement/archive_fk.json');assert archive['historical_state_count']==420 and archive['physics_steps']==0
    assert archive['maximum_absolute_difference_against_sealed_six_axis_drift_rad']==archive['maximum_absolute_difference_against_sealed_six_axis_displacement_rad']==0
    g=j('geometry/range_receipt.json')
    assert sum(r['checked_pairs'] for r in g['states'].values())==255 and g['states']['counterexample']['hits']==6
    assert j('owner_audit/test_summary.json')['passed']==36 and not j('measurement/software_tests.json')['errors']
    assert len(j('tests/shadow_handoff_results.json'))==5 and all(r['result']=='PASS' for r in j('tests/shadow_handoff_results.json'))
    figures=j('figures/figure_manifest.json')
    assert len(figures)==6
    for f in figures:
        for name,d in f['files'].items():assert h(ROOT/name)==d,name
        src=j('figures/numerical_sources/F%d.json'%f['figure'])
        for name,d in src['parents'].items():assert h(ROOT/name)==d,name
    for group in ['before','after']:
        rows=list(csv.DictReader((ROOT/('audit/parent_'+group+'.csv')).open()));assert len(rows)==16 and all(a['result']=='MATCH' for a in rows)
    return dict(status='PASS',parent_files_matched=16,source_hashes_baseline='owner_audit/source_identities.json',static_e2e=run,
        primary_owner_fault_scenarios=36,pending_ticket_scenarios=5,measurement_unit_tests=9,
        verified_figures=6,static_fcl_reference_witness_rows=255,independent_dynamic_groups_added=0)
if __name__=='__main__':
    import sys
    out=verify()
    if '--archive' in sys.argv:
        with (ROOT/'audit/final_readback.json').open('x') as f:json.dump(out,f,indent=2)
    print(json.dumps(out))
