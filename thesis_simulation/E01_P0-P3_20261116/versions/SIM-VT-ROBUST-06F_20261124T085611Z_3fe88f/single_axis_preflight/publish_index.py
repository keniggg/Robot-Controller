from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'native_launcher_06f'))
from common import *
def main():
    B=V/'SIM-VT-ROBUST-06B_20261124T045009Z_1f3921';layout=src(B,'initial_state_identity/readback/108_slots.csv')
    frozen=read_csv(layout);current=read_csv(S/'restoration_108.csv')
    assert len(frozen)==len(current)==108
    fields=[]
    for r,h in zip(current,frozen):
        assert r['i']==h['index0']
        fields.append(dict(index0=r['i'],field=h['field'],field_index=h['field_index'],source_bits_little_endian=r['source_bits'],
           primary_restored_bits_little_endian=r['restored_bits'],primary_after_sibling_bits_little_endian=r['readback_after_sibling_forward_bits'],
           evaluation_after_forward_bits_little_endian=r['evaluation_sibling_bits']))
    dump_csv(S/'native_layout_108.csv',fields)
    summary=read(S/'receipt.json');oid=read(S/'faults.json')['normal_id'];normal=W/'sessions'/oid
    evidence=[S/'receipt.json',S/'faults.csv',S/'faults.json',S/'restoration_108.csv',S/'native_layout_108.csv',S/'static_fcl_comparison.csv',S/'identities_10.csv',
       W/'receipt.json',W/'per_request_outcomes.csv',W/'monitor_death.json',N/'initial.bin',N/'identity_receipt.json',N/'build_receipt.json',N/'readonly.cpp',N/'readonly.so',
       N/'backend.py',N/'launcher.py',N/'ownership.py',W/'monitor.py',W/'bench_clock.py',N/'pins.py',N/'grants.json',
       normal/'private_state.json',normal/'native_fcl.csv',normal/'native_fcl.json',normal/'ack.json',normal/'outcome.json',N/'development_attempt_01/failed_preflight.json']
    store(S/'evidence_index.json',dict(final_normal=oid,records={str(p.relative_to(ROOT)):sha(p) for p in evidence},
      original_sealed_state_layout_sha256=sha(layout),terminal_shape=summary['identity']['terminal_set_hash'],model_principal_readback_slots=108,
      legacy_replay_or_hardware_authority=False,development_guard_failures_retained=1))
if __name__=='__main__':main()
