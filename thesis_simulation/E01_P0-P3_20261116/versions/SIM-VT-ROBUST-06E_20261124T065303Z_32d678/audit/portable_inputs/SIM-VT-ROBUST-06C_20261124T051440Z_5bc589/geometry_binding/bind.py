"""Bind certified closed domain, selected real-equation root and the research control path."""
import csv, hashlib, json, sys
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
sys.path.insert(0,str(ROOT/'equilibrium'))
from design import PRE,A,B,sealed,sha,read,save,write_table

def main():
    ref=read(ROOT/'equilibrium/bound_candidate.json')
    static=read(ROOT/'equilibrium/three_equilibria.json')
    cert=read(HERE/'geometry_proof.json')
    domain=read(HERE/'local_safe_domain.json')
    old=read(sealed(A/'local_safe_domain/local_safe_domain.json'))
    attached=read(sealed(PRE/'geometry/local_geometry_domain.json'))['observed_q_rectangle']
    diagnostic=np.array([[i['lo'],i['hi']] for i in attached])
    original=np.array([old['lower'],old['upper']]).T
    actual=np.array([domain['lower'],domain['upper']]).T
    assert np.array_equal(actual.view('u8'),original.view('u8'))
    prep_sources=read(sealed(PRE/'geometry/source_hashes.json'))
    urdf=sealed(next(Path(s['path']) for s in prep_sources if s['path'].endswith('.urdf')))
    srdf=sealed(next(Path(s['path']) for s in prep_sources if s['path'].endswith('.srdf')))
    assets=read(sealed(PRE/'models/stop_bench/scene_contract.json'))['asset_sha256']
    for name,h in assets.items():assert sha(sealed(PRE/'models/stop_bench/assets'/name))==h
    holders=[sealed(PRE/'source/stop_owner.py'),sealed(PRE/'source/stop_owner_adapter.py'),sealed(A/'controller_integration/boundary.py'),sealed(A/'controller_integration/native_port.py')]
    components={p.name:sha(p) for p in holders}
    controller_identity=hashlib.sha256(json.dumps(components,sort_keys=True,separators=(',',':')).encode()).hexdigest()
    rows=[]
    for label,s in static.items():
        for i,q in enumerate(s['q8']):
            rows.append(dict(configuration=label,axis=domain['axes'][i],actual=q,reference=s['reference_q8'][i],offset=q-s['reference_q8'][i],
                prep_lo=diagnostic[i,0],prep_hi=diagnostic[i,1],within_PREP=bool(diagnostic[i,0]<=q<=diagnostic[i,1]),
                cert_lo=actual[i,0],cert_hi=actual[i,1],within_certified=bool(actual[i,0]<=q<=actual[i,1])))
    write_table('geometry_binding/three_states_by_domain.csv',rows)
    assert all(x['within_certified'] for x in rows)
    assert [x['axis'] for x in rows if x['configuration']=='A_original_reference' and not x['within_PREP']]==['Joint2','Joint3']
    with np.load(ROOT/'equilibrium_search/bench_path.npz') as new, np.load(sealed(A/'bench_trajectory/bench_path.npz')) as prev:
        assert np.array_equal(new['t_s'].view('u8'),prev['t_s'].view('u8'))
        assert np.array_equal(new['ref'][:,0].view('u8'),prev['ref'][:,0].view('u8'))
        assert np.all(new['ref'][0,1:]==new['ref'][:,1:])
        ref_box=ref['reference_range'];assert np.all(new['ref']>=np.array(ref_box)[:,0]) and np.all(new['ref']<=np.array(ref_box)[:,1])
    assert cert['cell_pair_certificates']==85 and cert['unresolved_pairs']==cert['unresolved_cells']==0
    item=dict(status='PASS',model_hash=ref['model_sha256'],scene_hash=ref['scene_sha256'],local_domain_hash=sha(HERE/'local_safe_domain.json'),
        equilibrium_hash=sha(ROOT/'equilibrium/bound_candidate.json'),equilibrium_root_certificate_hash=sha(ROOT/'equilibrium/root_certificate.json'),
        path_hash=ref['path_sha256'],controller_hash=controller_identity,controller_hash_schema='SHA256 of UTF-8 sorted compact JSON of controller_files; original owner/adapter/boundary/static port',
        controller_files=components,source_state_hash=ref['state_vector_sha256'],old_state_hash=ref['parent_raw_state_sha256'],
        old_path_hash=ref['parent_path_sha256'],continuous_certificate_hash=sha(HERE/'geometry_proof.json'),
        roster_hash=sha(sealed(PRE/'geometry/pair_roster.csv')),urdf_hash=sha(urdf),srdf_hash=sha(srdf),compiled_model_assets=assets,
        interval_pairs=85,unresolved=0,continuous_lower_m=cert['conservative_minimum_m'],limiting_pair=cert['limiting_pair'],
        original_box_preserved_bitwise=True,old_command_sequence_retained=False,timestamps_and_J1_retained_bitwise=True,
        P0='PASS_STATIC_WITH_DISTINCT_NEW_INITIAL',P6='PASS',motion_authorized=False)
    save('geometry_binding/binding.json',item)
    print('Geometry and source binding',item['continuous_lower_m'])
if __name__=='__main__':main()
