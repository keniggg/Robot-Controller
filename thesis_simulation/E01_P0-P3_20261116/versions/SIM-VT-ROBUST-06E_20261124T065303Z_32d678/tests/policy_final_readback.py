"""Independent artifact and cross-clock verification for the zero-motion work product."""
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'controller_integration'))
from source06e import *
from bench_contract import actual_identity,compare_identity,check,ClosedTrial
def verify():
    signed=read(ROOT/'bench_single_axis/preflight_receipt.json')
    physical=('native_steps','hardware','requested_actions','permitted_native_steps')
    assert all(signed[k]==0 for k in physical)
    assert signed['legal_trial_id'] is None and signed['authorised_motion'] is False
    actual=actual_identity()
    assert len(actual)==len(signed['identities'])==10 and compare_identity(signed['identities'],actual)['consistent']
    for key in actual:
        changed=dict(actual);changed[key]='0'*64
        assert compare_identity(actual,changed)['changed']==[key]
        del changed[key];assert compare_identity(actual,changed)['missing']==[key]
    native=check();assert native['status']=='BOUND_ZERO_MOTION' and native['permitted_native_steps']==0 and not native['physical_motion_permitted']
    assert ClosedTrial().request_resume(True,'new self-declared permit').startswith('BLOCKED')
    root=ROOT/'prefix_final_audit';cov=read(root/'final_coverage.json')
    per=rows(root/'986_subcases.csv');branch=rows(root/'493_branches.csv');prefix=rows(root/'247_prefixes.csv')
    assert [int(p['prefix']) for p in prefix]==list(range(247))
    assert [int(b['branch']) for b in branch]==list(range(493))
    identities={(int(p['prefix']),int(p['pending_reference']),int(p['freeze_offset'])) for p in per}
    assert identities=={(k,p,i) for k in range(247) for p in range(1 if k==246 else 2) for i in range(2)}
    with np.load(ROOT/cov['membership_relative_path']) as z:selected=z['contained'].copy()
    subset=read(root/'A_R32_finite.json')
    assert len({p['sha256'] for p in prefix})==247
    for p in prefix:
        cert=ROOT/p['certificate'];assert digest(cert)==p['sha256']
        proof=read(cert);assert proof['prefix']==int(p['prefix']) and len(proof['timing_rows'])==int(p['subcases'])
        assert proof['frozen_sources']==cov['source_hashes']
    for name,h in cov['source_hashes'].items():assert digest(VERS/name)==h
    for r in per:
        j=int(r['last_reference_row']);off=int(r['freeze_offset'])
        assert j==int(r['prefix'])+int(r['pending_reference']) and (r['at_freeze_in']=='True')==selected[j,off]
        first=off+int(np.flatnonzero(selected[j,off:])[0])
        assert abs(float(r['entry_s'])-(first-off)*.002)<1e-12
        assert float(r['native_early_all_settled_s'])<float(r['hold_start_s'])<float(r['all_settled_s'])
        assert abs(float(r['native_hold_end_s'])-float(r['hold_start_s'])-.200)<1e-12
        beg=off+int(round(float(r['terminal_hold_start_s'])/.002));end=off+int(round(float(r['terminal_hold_end_s'])/.002))
        assert end-beg==100 and selected[j,beg:end+1].all()
        assert float(r['minimum_static_domain_clearance_lower_m'])>0 and int(r['mujoco_steps'])==0
        assert (r['complete']=='True')==bool(cov['membership_all_set_invariance'])
    assert subset['extended_finite_200ms_candidate_window_subcases']==986 and subset['original_0p202_to_0p402_entire_candidate_branches']==59
    assert cov['prefixes']['finite_hold']==247 and cov['branches']['finite_hold']==493 and cov['subcases']['finite_hold']==986
    answer=dict(result='PASS',sampled_trajectories_received=0,unique_prefix_files=247,unique_stop_orderings=493,unique_offset_subcases=986,
      readback_hashes=len(cov['source_hashes']),identity_hashes=10,individually_rejected_alterations=10,individually_rejected_missing=10,
      finite_window_dwell_and_hold_coverage='247/493/986',complete_whole_set=cov['membership_all_set_invariance'],mode='signed offline readback',native_steps=0)
    if '--archive' in sys.argv:stamp('tests/policy_final_readback.json',answer)
    print(answer)
if __name__=='__main__':verify()
