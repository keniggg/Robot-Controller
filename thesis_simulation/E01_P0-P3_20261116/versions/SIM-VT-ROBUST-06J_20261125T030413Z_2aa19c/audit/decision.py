"""Determine the documentary disposition from the scoped receipts."""
import csv
import hashlib
import json
from collections import Counter
from pathlib import Path
R=Path(__file__).resolve().parents[1]
def data(name):return json.loads((R/name).read_bytes())
def main():
    old=data('historical_mjb_identity.json'); w=data('windows_external_search_receipt.json'); m=data('model_sources/static_audit_receipt.json')
    b=data('bench_evidence/bench_binding.json')
    with (R/'certificate_rebinding_matrix.csv').open(encoding='utf-8-sig',newline='') as f: counts=dict(Counter(x['classification'] for x in csv.DictReader(f)))
    if w['windows_target_hit_count_in_old_receipt']!=0 or old['linux_exact_matches']!=0 or w['original_signed_model_supplied']:
        raise ValueError('Original bytes or a matching receipt require separate provenance review.')
    if m['status']!='STATIC_RECIPE_VERIFIED' or m['stl_files']!=10 or m['joints']!=8 or m['servos']!=8 or m['new_mjb_sha256'] is not None:
        raise ValueError('Source assumptions of route B not demonstrated.')
    assert sum(counts.values())==14 and b['reference']['source_rows']==247
    status={'decision':'B_FROZEN_XML_REQUALIFICATION_DESIGN','scope':'source recipe and preparation only',
        'historical_mjb':old['expected_historical_mjb_sha256'],'historical_recovery':'UNRECOVERABLE_IN_VERIFIED_ACCESSIBLE_SCOPE',
        'uninspected_windows_storage':'UNKNOWN','new_build_status':'NOT_BUILT','new_mjb_sha256':None,
        'source_recipe_sha256':m['source_recipe_sha256'],'certificate_class_counts':counts,
        'first_step':'BLOCKED','effective_step_budget':0,'compilation_authorized':False,
        'zero_motion_native_preflight':'DESIGNED_NOT_RUN','formal_M0_M6':'HOLD','method_B_motion_authorized':False,
        'actual_06J':dict.fromkeys(['mj_step_calls','mujoco_integration_steps','formal_trials','actuator_dispatches','hardware_connections','rgbd_exposures',
                                   'yolo_forwards','official_authorizations_issued','official_authorizations_consumed','simulator_xml_loads',
                                   'xml_compilations','new_mjb_generated','native_model_loads','native_preflights','native_fcl_queries','unix_entire_ssd_rescans'],0)}
    (R/'plans/stage_decision.json').write_text(json.dumps(status,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
if __name__=='__main__':main()
