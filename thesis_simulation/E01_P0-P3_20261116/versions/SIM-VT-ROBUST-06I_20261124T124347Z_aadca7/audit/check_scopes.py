"""Independent offline checks of the source inventory and evidence scopes in either ZIP."""
import csv
import hashlib
import json

def check(root, require):
    def j(s):return json.loads((root/s).read_bytes())
    def h(s):return hashlib.sha256((root/s).read_bytes()).hexdigest()
    release_path='inputs/06H/release_candidate/RELEASE_CANDIDATE_MANIFEST.json'
    manifest=j(release_path)
    sign=j('inputs/06H/trust_anchor/RELEASE_CANDIDATE_SIGNATURE.json')['claim']
    require(sign['manifest_sha256']==h(release_path) and sign['purpose']=='RELEASE_EVIDENCE_ONLY','release pin')
    for name,sig in manifest['members'].items():
        require(h('inputs/06H/'+name)==sig,'signed member '+name)
    recovery=j('mjb_recovery/final_receipt.json')
    require(recovery['exact_matches']==0 and recovery['unresolved_read_exceptions']==0,'recovery')
    require(recovery['status']=='MISSING_IN_SEARCHED_SCOPE','recovery scope')
    require(recovery['interrupted_pass']['repaired']['original_rows']==recovery['interrupted_pass']['repaired']['resolved_rows'],'exception repair')
    w=j('off_guest_witness/deployment_status.json')
    require(w['authority_status']=='UNBOUND' and w['receipt_sha256']==h('trust_anchor/qualification_receipt.json'),'trust status')
    require(len(j('trust_anchor/qualification_receipt.json')['tests'])==w['local_fixture_cases']==39,'software cases')
    require(all(r['passed'] for r in j('trust_anchor/qualification_receipt.json')['tests']),'software tests')
    with (root/'runtime_dependencies/dependency_matrix.csv').open(encoding='utf-8-sig') as f:deps=list(csv.DictReader(f))
    copies=0
    for d in deps:
        require(manifest['dependencies'][d['path']]==d['sha256']==d['current_sha256'],'runtime pin')
        if (root/d['archive_copy']).exists():
            require(h(d['archive_copy'])==d['sha256'],'packaged dependency')
            copies+=1
    require(len(deps)==19 and copies in (0,19),'dependency inventory')
    require(all(sum(x[k]=='True' for x in deps)==14 for k in ['one_preinit_maps','zero_preinit_maps']),'loader scope')
    require(j('final_deadline/timing.json')['actual_final_worker_times_ns'] is None,'time scope')
    require(j('same_state_fcl/receipt.json')['collision_count'] is None and j('mjb_zero_step_load/receipt.json')['counter_after'] is None,'measurement scope')
    return dict(signed_member_hashes=76,dependency_copies_verified=copies,search_exceptions_remaining=0)
