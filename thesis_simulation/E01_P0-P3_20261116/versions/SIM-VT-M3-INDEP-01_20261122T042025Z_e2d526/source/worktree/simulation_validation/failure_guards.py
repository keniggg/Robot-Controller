"""Re-execute evidenced failure guards without constructing a hardware node.

Historical failures remain failures. The transaction test stops at the real
configuration guard; the codec test uses retained producer-derived canonical
inputs, not invented geometry and not a complete near-field task execution.
"""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import sys

from .catalog import load_catalog, verify_record
from .evidence import checked_path, digest, read_json, reference, write_new
from .transport import ReplayTransport


def load_module(name, ref):
    path = checked_path(ref)
    spec = importlib.util.spec_from_file_location(name,str(path))
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    checked_path(ref)
    return module


def transaction(case, receipt_ref):
    receipt = read_json(receipt_ref)
    if (Path(receipt['record']).name != case['record_id'] or
            receipt['references']['startup_configuration']['sha256'] != case['params_ref']['sha256'] or
            receipt['references']['startup_configuration']['path'] != case['params_ref']['path']):
        raise ValueError('transaction failure receipt belongs to different recorded inputs')
    params = read_json(case['params_ref'])['parameters']
    source = Path(__file__).resolve().parents[1]/'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py'
    module = load_module('_simulation_original_motion_guard',reference(source))
    outcomes = []
    # Neither the gateway constructor nor a lease/service/publisher is created.
    # If the original early configuration guard does not reject, the incomplete
    # fixture cannot proceed: AttributeError is a test failure, never success.
    for _ in range(2):
        transport = ReplayTransport(params,case['record_minimum_stamp_ns']).install()
        try:
            gateway = object.__new__(module.MotionGateway)
            try:
                gateway._physical_reference_transaction_hold(None,None,None,None)
            except module.ObservationPathError as exc:
                outcomes.append(dict(rejected=True,reason=str(exc)))
            else:
                raise RuntimeError('original transaction guard unexpectedly admitted recorded configuration')
            if transport.publications or transport.calls:
                raise RuntimeError('configuration replay attempted an external boundary')
        finally:
            transport.close()
    expected = 'PHYSICAL_TRANSACTION_TIMING_INVALID'
    passed = (outcomes[0]==outcomes[1] and outcomes[0]['reason']==expected
              and expected in receipt['actual_failure']['reason'])
    return dict(kind='original_transaction_configuration_guard_replay',passed=passed,
        case_id=case['id'],record_id=case['record_id'],receipt=receipt_ref,
        parameters=case['params_ref'],production_source=reference(source),
        observed_configuration=receipt['observed_configuration'],outcomes=outcomes,
        input_timestamp_used_only_as_transport_clock=True,
        physical_transaction_executed=False,gateway_constructor_executed=False,
        production_configuration_changed=False,all_downstream_inputs_available=False)


def codecs(case, receipt_ref, label):
    from alicia_flexible_grasp.grasp import contact_evidence_wire as current
    receipt = read_json(receipt_ref)
    audit_ref = receipt[label]['audit']
    if audit_ref not in [{k:r[k] for k in ('path','sha256')} for r in case['current_audit_refs']]:
        raise ValueError('producer-derived inputs are not bound to this attempt')
    checked_path(audit_ref)
    if receipt[label]['parameters'] != {k:case['params_ref'][k] for k in ('path','sha256')}:
        raise ValueError('original producer parameters differ')
    binding = receipt['source_bindings'][
        'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/grasp/contact_evidence_wire.py']
    historical_ref = binding['archive']
    if historical_ref['sha256'] != binding['original_release_sha256']:
        raise ValueError('historical codec does not match deployment release')
    historical = load_module('_simulation_historical_contact_codec',historical_ref)
    trials = [t for t in receipt['trials'] if t['label']==label and t['codec']=='original']
    expected = {(p['track_id'],p['variant_index']) for p in receipt['declared_candidates'][label]['strict_row_bound']}
    if {(t['track_id'],t['variant_index']) for t in trials} != expected or len(trials)!=len(expected):
        raise ValueError('missing or duplicate bound candidate inputs')
    results = []
    for trial in trials:
        if len(trial['wire_calls'])!=1:
            raise ValueError('ambiguous original canonical input')
        raw_ref = trial['wire_calls'][0]['canonical']
        raw = checked_path(raw_ref).read_text()
        repeats = []
        for _ in range(2):
            try:
                historical.encode_contact_evidence_wire(raw)
            except ValueError as exc:
                old = dict(rejected=True,reason=str(exc))
            else:
                old = dict(rejected=False)
            encoded = current.encode_contact_evidence_wire(raw)
            decoded = current.decode_contact_evidence_wire(encoded)
            envelope = json.loads(encoded)
            changed = dict(envelope,raw_json_sha256=('0' if envelope['raw_json_sha256'][0]!='0' else '1')
                           +envelope['raw_json_sha256'][1:])
            try:
                current.decode_contact_evidence_wire(json.dumps(changed,sort_keys=True,separators=(',',':')))
            except ValueError as exc:
                corruption = dict(rejected=True,reason=str(exc))
            else:
                corruption = dict(rejected=False)
            repeats.append(dict(historical=old,current_wire_chars=len(encoded),
                current_encoding=envelope['encoding'],wire_sha256=digest(encoded),
                exact_roundtrip=decoded==raw,corrupted_digest=corruption))
        passed = bool(repeats[0]==repeats[1] and repeats[0]['historical']['rejected']
            and repeats[0]['historical']['reason']==trial['exception']['message']
            and repeats[0]['exact_roundtrip'] and repeats[0]['corrupted_digest']['rejected'])
        results.append(dict(track_id=trial['track_id'],variant_index=trial['variant_index'],
            canonical_source=raw_ref,input_kind='canonical_input_reconstructed_by_original_producer',
            original_lineage=trial['lineage'],raw_bytes=len(raw.encode()),passed=passed,repeats=repeats))
    return dict(kind='historical_and_current_contact_codec_replay',passed=bool(results) and all(r['passed'] for r in results),
        case_id=case['id'],record_id=case['record_id'],producer_receipt=receipt_ref,
        original_audit=audit_ref,historical_codec=historical_ref,
        current_codec=reference(Path(current.__file__)),results=results,
        unavailable_original_candidates=receipt['declared_candidates'][label]['unavailable'],
        full_geometry_producer_reexecuted_this_run=False,
        geometric_safety_validation_replaced=False,wire_limits_changed=False,
        all_original_candidates_reexecuted=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--kind',choices=('transaction','codecs'),required=True)
    parser.add_argument('--catalog',type=Path,required=True)
    parser.add_argument('--case',required=True)
    parser.add_argument('--receipt',type=Path,required=True)
    parser.add_argument('--label')
    args = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('kernel-isolated entry required')
    case = next(c for c in load_catalog(args.catalog)['cases'] if c['id']==args.case)
    verify_record(case)
    if args.kind=='transaction':
        result = transaction(case,reference(args.receipt))
    else:
        if not args.label:
            raise ValueError('explicit retained producer label required')
        result = codecs(case,reference(args.receipt),args.label)
    result.update(schema=1,full_task_state_machine_executed=False,
        mujoco_mj_step_executed=False,complete_robot_model_test=False,
        safety_gates_modified=False,hardware_or_external_service_connected=False,
        end_to_end_grasp_success=False)
    write_new(Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])/'failure_guard_result.json',result)
    print(json.dumps(dict(kind=result['kind'],case_id=args.case,passed=result['passed'],
        outcomes=result.get('outcomes'),reconstructed_candidates=len(result.get('results',[]))),ensure_ascii=False))
    return 0 if result['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
