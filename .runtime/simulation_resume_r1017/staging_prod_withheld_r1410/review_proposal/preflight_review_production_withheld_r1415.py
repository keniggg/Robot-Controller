"""Pure-read withheld-B structural proof; never configure or execute main."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import sys

EXPECTED_REVIEW_SHA256='358f49cd44f9f247feb687dd92b81cf2a860c6171dffc41cbbd10a5219058f5f'


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reviewer',type=Path,required=True)
    args=parser.parse_args();path=args.reviewer.resolve(strict=True)
    if hashlib.sha256(path.read_bytes()).hexdigest()!=EXPECTED_REVIEW_SHA256:
        raise ValueError('withheld reviewer differs from frozen preflight artifact')
    spec=importlib.util.spec_from_file_location('production_withheld_review1415_preflight',path)
    module=importlib.util.module_from_spec(spec);sys.modules[spec.name]=module
    spec.loader.exec_module(module)
    manifest,record_ref,record,binding=module.production_candidate_binding()
    lineage=module.finger_source_lineage()
    checks=module.verify_loader_checks(binding)
    pause=module.verify_timed_pause_request()
    history=module.verify_withheld_history()
    deadline_owner=module.verify_withheld_deadline_binding()
    print(json.dumps(dict(structural_preflight_success=True,reviewer=dict(path=str(path),sha256=EXPECTED_REVIEW_SHA256),
        source_manifest=module.reference(module.MANIFEST),source_transition_count=len(lineage['transitions']),
        candidate_record=record_ref,retained_unit_cases=checks['total_cases'],
        retained_constructed_probe_calls=len(checks['actual_import_probe']['calls']),
        paired_control_review=history['paired_control_review'],baseline_review=history['baseline_review'],
        withheld_initial_scene=history['original_b_case']['initial_scene'],
        qualification_source_count=history['current_qualification_source_count'],
        timed_pause=pause,deadline_owner_binding=deadline_owner,full_review_main_executed=False,task_configured=False,
        source_or_ssd_evidence_written=False,services_controlled=False,physics_started=False,
        tests_reexecuted=False,qualification_reexecuted=False,new_b_task_success_claimed=False),
        sort_keys=True,ensure_ascii=False))
    return 0


if __name__=='__main__':
    raise SystemExit(main())
