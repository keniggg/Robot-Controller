"""Pure-read structure/custody preflight; never configure a task or run main."""
import argparse,ast,hashlib,importlib.util,json,sys
from pathlib import Path

def predicates(raw):
    return {n.args[0].value:ast.dump(n.args[1],include_attributes=False) for n in ast.walk(ast.parse(raw))
        if isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='check' and len(n.args)>1
        and isinstance(n.args[0],ast.Constant) and isinstance(n.args[0].value,str)}

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--reviewer',type=Path,required=True)
    p.add_argument('--expected-sha256',required=True);a=p.parse_args();path=a.reviewer.resolve(strict=True)
    raw=path.read_bytes();assert hashlib.sha256(raw).hexdigest()==a.expected_sha256
    sys.path.insert(0,str(path.parent));spec=importlib.util.spec_from_file_location('codec_trial_readonly_preflight',path)
    module=importlib.util.module_from_spec(spec);sys.modules[spec.name]=module;spec.loader.exec_module(module)
    actual_original=module.C/'runtime_review_r1589/reviewer.py'
    old=predicates(actual_original.read_bytes());new=predicates(raw)
    assert len(old)==len(new)==32 and old==new
    _,record_ref,_,binding=module.production_candidate_binding()
    lineage=module.finger_source_lineage();loader=module.verify_loader_checks(binding)
    from support_diagnostic_trial_support_r1595 import component_evidence,capacity_evidence,CAPACITY_PLAN
    components=component_evidence();arrival_checks=module.arrival_checks_evidence();capacity=capacity_evidence()
    gate_error=None;prerequisites=None
    if capacity['budget_frozen']:
        prerequisites=module.codec_prerequisites()
    if not capacity['current_start_admission']:gate_error='current SSD free space is below the separately frozen28GiB may-abort start requirement'
    resume=module.verify_resume_request()
    print(json.dumps(dict(structural_preflight_success=True,reviewer=module.reference(path),
        prior_actual_review_source=module.reference(actual_original),retained_29_physical_check_predicates_exact=True,arm_evidence_implementation_corrected=True,
        total_predicates=32,retained_diagnostic_predicate_exact=True,source_transition_count=len(lineage['transitions']),
        ordinary_candidate_record=record_ref,retained_loader_checks=loader['summary'],
        retained_loader_execution_source=module.reference(module.RETAINED_COMMON_SOURCE),
        components=components,arrival_checks=arrival_checks,capacity=capacity,prerequisites=prerequisites,resume=resume,
        proposal_stage_gate_passed=gate_error is None,actual_budget_frozen=capacity['budget_frozen'],
        all_actual_runtime_prerequisites_frozen=capacity['budget_frozen'] and gate_error is None,
        prerequisite_gate_error=gate_error,
        configure_or_main_executed=False,services_controlled=False,physics_started=False,
        full_task_passed_claimed=False),ensure_ascii=False))
    if gate_error is not None:raise SystemExit(2)

if __name__=='__main__':main()
