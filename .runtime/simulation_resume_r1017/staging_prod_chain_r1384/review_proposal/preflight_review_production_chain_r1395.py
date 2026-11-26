"""Print read-only structural checks; never configure or execute review.main."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import sys


EXPECTED_REVIEW_SHA256='035d37e2b36053920431941df129bc0e1e6114ddc0c816e5fd30f30625505391'


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reviewer',type=Path,required=True)
    args=parser.parse_args()
    path=args.reviewer.resolve(strict=True)
    if hashlib.sha256(path.read_bytes()).hexdigest()!=EXPECTED_REVIEW_SHA256:
        raise ValueError('preflight reviewer SHA differs from the frozen prepared artifact')
    spec=importlib.util.spec_from_file_location('production_chain_review1395_preflight',path)
    module=importlib.util.module_from_spec(spec)
    sys.modules[spec.name]=module
    spec.loader.exec_module(module)
    # Top-level review definitions load only their normal infrastructure imports.
    # None of these functions starts physics, imports either candidate module,
    # writes records, configures a task, controls services or runs review.main.
    manifest,record_ref,record,binding=module.production_candidate_binding()
    lineage=module.finger_source_lineage()
    checks=module.verify_loader_checks(binding)
    pause=module.verify_timed_pause_request()
    result=dict(structural_preflight_success=True,reviewer=dict(path=str(path),sha256=EXPECTED_REVIEW_SHA256),
        source_manifest=module.reference(module.MANIFEST),source_transition_count=len(lineage['transitions']),
        candidate_record=record_ref,loader_checks=checks['summary'],
        actual_unit_cases=checks['total_cases'],new_loader_cases=checks['new_loader_cases'],
        retained_consumer_cases=checks['retained_consumer_cases'],
        actual_constructed_probe_calls=len(checks['actual_import_probe']['calls']),
        timed_pause=pause,full_review_main_executed=False,task_configured=False,
        source_or_evidence_written=False,services_controlled=False,physics_started=False,
        fresh_qualification_reviewed=False,full_task_success_claimed=False)
    print(json.dumps(result,sort_keys=True,ensure_ascii=False))
    return 0


if __name__=='__main__':
    raise SystemExit(main())
