"""Read known sealed file paths only. No archive search, simulator or model loader."""
import hashlib
import json
from pathlib import Path
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey
ROOT=Path(__file__).resolve().parents[1]
PARENT=ROOT.parent
NAMES={'A':'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20','B':'SIM-VT-ROBUST-06B_20261124T045009Z_1f3921','F':'SIM-VT-ROBUST-06F_20261124T085611Z_3fe88f','H':'SIM-VT-ROBUST-06H_20261124T113958Z_95ce06','I':'SIM-VT-ROBUST-06I_20261124T124347Z_aadca7'}
PIN='d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645'
RELEASE='564b5b76f98c0f69cb62e6c6862a69ecc10c5e13869f3592d4d5aea2c2f2ff7a'
KEY='2f9edc7d660b270efa74136efb52cbd4b54c15313e6b90059f8013ab33b77a08'
def sha(raw):return hashlib.sha256(raw).hexdigest()
def put(path,raw):
    path.parent.mkdir(parents=True,exist_ok=True)
    if path.exists():
        if path.read_bytes()!=raw:raise ValueError(str(path))
    else:
        with path.open('xb') as f:f.write(raw)
def main():
    inventories={}
    sources=[]
    for k,n in NAMES.items():
        raw=(PARENT/n/'SHA256SUMS').read_bytes()
        inventories[k]={p.removeprefix('./') if hasattr(p,'removeprefix') else (p[2:] if p.startswith('./') else p):h for h,p in
                        (line.split('  ',1) for line in raw.decode().splitlines())}
    def bind(k,rel):
        p=PARENT/NAMES[k]/rel
        raw=p.read_bytes();digest=sha(raw)
        if inventories[k][rel]!=digest:raise ValueError(str(p))
        dest=Path('historical_evidence')/k/rel
        put(ROOT/dest,raw)
        sources.append(dict(parent=NAMES[k],relative=rel,sha256=digest,bytes=len(raw),snapshot=dest.as_posix()))
        return raw
    provenance=json.loads(bind('I','mjb_provenance/evidence.json'))
    origin=bind('A','controller_integration/native_port.py').decode()
    assert 'mj.mj_saveModel(m,None,buf)' in origin and 'return hashlib.sha256(buf.tobytes()).hexdigest()' in origin
    receipts=[]
    for s in provenance['sources']:
        if s['role']!='stored_digest_only':continue
        relative=Path(s['path']).relative_to(PARENT/NAMES['A']).as_posix()
        raw=bind('A',relative); assert sha(raw)==s['sha256'] and json.loads(raw)['compiled_mjb_sha256']==PIN
        receipts.append(dict(path=relative,record_sha256=sha(raw),field='compiled_mjb_sha256',value=PIN))
    assert len(receipts)==4
    manifest=bind('H','release_candidate/RELEASE_CANDIDATE_MANIFEST.json')
    pub=bind('H','trust_anchor/release_candidate.pub')
    sig=json.loads(bind('H','trust_anchor/RELEASE_CANDIDATE_SIGNATURE.json'))
    assert sha(manifest)==RELEASE and sha(pub)==KEY
    assert sig['claim']==dict(domain='SIM-VT-ROBUST-06H/RELEASE_CANDIDATE/v1',manifest_sha256=RELEASE,purpose='RELEASE_EVIDENCE_ONLY')
    Ed25519PublicKey.from_public_bytes(pub).verify(bytes.fromhex(sig['signature_hex']),json.dumps(sig['claim'],sort_keys=True,separators=(',',':'),ensure_ascii=True).encode())
    m=json.loads(manifest);assert len(m['members'])==76 and len(m['dependencies'])==19 and m['model_import']['expected_sha256']==PIN
    assert 'inputs/frozen_stop_bench.mjb' not in m['members']
    rec=json.loads(bind('I','mjb_recovery/final_receipt.json'))
    check=json.loads(bind('I','admission/decision.json'))
    expected=json.loads(bind('I','audit/input_identity.json'))
    assert rec['target_sha256']==PIN and (rec['exact_matches'],rec['unresolved_read_exceptions'])==(0,0)
    assert check['effective_step_budget']==0 and check['M0_M6']=='HOLD' and check['candidate_release_sha256']==RELEASE
    correction=json.loads(bind('H','atomic_preflight/qualification_receipt.json'))
    asm=bind('H','atomic_preflight/incident_xml_compiler/TryCompile_objdump.txt').decode()
    assert '2cf55f:' in asm and '<mj_step@plt>' in asm and '<mj_deleteData@plt>' in asm
    bind('H','release_candidate/native/native.cpp');bind('H','release_candidate/native/geometry.cpp');bind('H','release_candidate/driver_native.py')
    for n in ['engine_forward.c','engine_io.c']:
        bind('B','native_discrete_model/upstream_3.2.3/src/engine/'+n)
    bind('F','admission/future_edge_review.json');bind('F','single_axis_preflight/receipt.json')
    for n in ['final_elf_preflight/file_identity.json','audit/certificate_binding.json','same_state_fcl/receipt.json','off_guest_witness/deployment_status.json','final_deadline/timing.json','runtime_dependencies/summary.json']:
        bind('I',n)
    state=dict(expected_historical_mjb_sha256=PIN,expected_relative_path='inputs/frozen_stop_bench.mjb',old_blob_bytes=None,
        recovered_historical_path=None,expected_original_size_bytes=None,
        source_implementation={'function':'SimulationSink.__init__.compiled_hash','destination':'in-memory uint8 buffer','persisted_by_function':False},
        four_archived_receipts=receipts,unique_result_file_hashes=len({s['record_sha256'] for s in receipts}),
        release_manifest_sha256=RELEASE,release_signature_verified=True,release_key_sha256=KEY,
        signed_members=len(m['members']),signed_dependencies=len(m['dependencies']),mjb_in_signed_members=False,
        linux_final_search_status=rec['status'],inherited_search_counts=rec['ssd_counters'],linux_unresolved=rec['unresolved_read_exceptions'],
        linux_exact_matches=rec['exact_matches'],linux_backup_roots=rec['backup_locations_count'],new_ssd_searches=0,
        historical_06H={'global_mj_step_lower_bound':correction['total_real_mj_step_calls_lower_bound'],
                        'global_exact':correction['exact_count_from_global_entry_instrumentation'],
                        'primary_steps':correction['primary_state_mj_step_calls'],'formal_trials':correction['true_native_authorized_trial_count']},
        current_frozen_lib=correction['actual_library_sha256'],
        parent_manifest_sha256={k:sha((PARENT/n/'SHA256SUMS').read_bytes()) for k,n in NAMES.items()},
        sources=sources)
    put(ROOT/'historical_mjb_identity.json',(json.dumps(state,ensure_ascii=False,indent=2)+'\n').encode())
    print('Verified four archived digest records, candidate signature and final search receipt.')
if __name__=='__main__':main()
