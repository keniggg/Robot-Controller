"""Portable domain checks. Reads bytes, JSON and CSV; never imports any model code."""
import argparse
import csv
import hashlib
import json
import re
from collections import Counter
from pathlib import Path
PIN='d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645'
def require(v,s):
    if not v:raise ValueError(s)
def readback(root):
    def j(p):return json.loads((root/p).read_bytes())
    def rows(p):
        with (root/p).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
    def sha(p):return hashlib.sha256((root/p).read_bytes()).hexdigest()
    a=j('historical_mjb_identity.json');w=j('windows_external_search_receipt.json');m=j('model_sources/static_audit_receipt.json')
    d=j('plans/stage_decision.json');b=j('bench_evidence/bench_binding.json');new=j('model_sources/new_model_identity_design.json')
    require(all(d['actual_06J'][k]==0 for k in d['actual_06J']),'06J work counts')
    require(d['decision']=='B_FROZEN_XML_REQUALIFICATION_DESIGN' and not d['compilation_authorized'] and d['effective_step_budget']==0 and d['formal_M0_M6']=='HOLD','scope')
    require(a['expected_historical_mjb_sha256']==w['target_sha256']==d['historical_mjb']==PIN,'pin')
    require(len(a['four_archived_receipts'])==4 and a['release_signature_verified'] and a['linux_exact_matches']==a['new_ssd_searches']==0,'historical counts')
    for s in a['sources']:require(sha(s['snapshot'])==s['sha256'],'source '+s['relative'])
    for s in a['four_archived_receipts']:require(j('historical_evidence/A/'+s['path'])['compiled_mjb_sha256']==PIN,'historical receipt')
    sign=j('historical_evidence/H/trust_anchor/RELEASE_CANDIDATE_SIGNATURE.json')['claim']
    require(sign['manifest_sha256']==sha('historical_evidence/H/release_candidate/RELEASE_CANDIDATE_MANIFEST.json')==a['release_manifest_sha256'] and sign['purpose']=='RELEASE_EVIDENCE_ONLY','candidate')
    require(w['historical_windows_coverage']['total_archives']==21 and w['windows_target_hit_count_in_old_receipt']==0 and w['current_full_windows_match_count'] is None,'windows search scope')
    for r in w['read_only_evidence_members']:require(sha('external_search/historical/'+r['name'])==r['sha256'],'windows evidence')
    require(m['new_mjb_sha256'] is None and new['new_mjb_sha256'] is None and new['build_instance_id'] is None and d['new_mjb_sha256'] is None,'unbuilt runtime')
    raw={}
    for k,v in new.items():
        if k=='source_recipe_sha256':break
        raw[k]=v
    rec=hashlib.sha256(json.dumps(raw,sort_keys=True,separators=(',',':'),ensure_ascii=True).encode()).hexdigest()
    require(rec==new['source_recipe_sha256']==d['source_recipe_sha256'],'static recipe')
    n=0
    for p,h in new['bench_inputs'].items():
        f=root/'model_sources/qualified_inputs'/p
        if f.exists():require(sha(f)==h,'static input '+p);n+=1
        else:require(p.endswith('.STL'),'missing non-mesh '+p)
    require(n in (1,11),'incomplete mesh selection')
    require(m['pair_count']==136==sum(m['pair_classes'].values()) and m['pair_classes']['must_check']==85 and not m['scene_has_carton'],'collision roster')
    refs=rows('bench_evidence/reference_247.csv');require(len(refs)==247,'reference rows')
    require(b['reference']['source_rows']==len(refs) and all(float(r['left_m'])==-.02499 and float(r['right_m'])==.02499 for r in refs),'double fingers')
    require([int(r['index']) for r in refs]==list(range(247)) and len({r['q1_rad'] for r in refs})>1 and all(len({r[k] for r in refs})==1 for k in ['q2_rad','q3_rad','q4_rad','q5_rad','q6_rad']),'J1 reference')
    cert=rows('certificate_rebinding_matrix.csv'); require(len(cert)==14 and dict(Counter(i['classification'] for i in cert))==d['certificate_class_counts'],'certificate matrix')
    for r in j('audit/certificate_sources_portable.json'):require(sha(r['snapshot'])==r['sha256'],'certificate source '+r['source_key'])
    require(len(j('audit/certificate_sources_portable.json'))==len(j('bench_evidence/source_hashes.json')['files'])==42,'source coverage')
    route=rows('plans/requalification_gates.csv')
    require([int(x['order']) for x in route]==list(range(1,16)) and all(all(x.values()) for x in route),'binding route')
    figures=j('figures/manifest.json'); require(len(figures)==4,'figure count')
    for f in figures:
        for p,h in f['files'].items():require(sha('figures/'+p)==h,'figure member')
        for p,h in j('figures/numerical_sources/'+f['id']+'.json')['sources'].items():require(sha(p)==h,'figure source')
    for p in ['technical_report.md','model_requalification_plan.md','next_stage_readiness.md','Windows交接说明.md','single_axis_requalification_plan.md','historical_mjb_provenance.md','compiler_step_accounting_plan.md']:
        for link in re.findall(r'\]\(([^)]+)\)',(root/p).read_text(encoding='utf-8')):
            require((root/link).is_file(),'broken relative report link: '+link)
    require(not list(root.rglob('*.mjb')),'unexpected generated model artifact')
    return dict(status='PASS',route='B',old_hash_receipts=4,prior_windows_archives=21,new_windows_host_scan=False,
                packaged_stl=n-1,reference_rows=247,certificate_source_files=42,classification_rows=14,requalification_gates=15,
                figures=4,effective_step_budget=0)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);print(json.dumps(readback(p.parse_args().root)))
