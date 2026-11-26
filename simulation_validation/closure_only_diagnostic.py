"""User-scoped physical validation ending at original loaded opposed closure.

Reuse the original rollout, including every preceding IK/path/control/contact
check. Never call lift, never manufacture a full protocol gate response and
never qualify a task model. Retain unexecuted lift as null/not_evaluated.
"""
import argparse
import json
import math
import os
from pathlib import Path
import time
import uuid

from .evidence import reference, write_new, plain


def closure_response(measurement, stages):
    grip = measurement['gripper']
    if ('loaded_opposed_closure' not in stages
            or measurement['classification']['two_sided'] is not True
            or min(grip['left_object_normal_force_n'], grip['right_object_normal_force_n']) <= 0.):
        raise ValueError('original loaded opposed closure has not passed')
    return dict(kind='closure_only_measurement', partial_simulation_success=True,
        contact_success=True, lift_tested=False, lift_success=None,
        simulation_ok=None, full_task_success=None, failure_code='', failure_reason='',
        evaluation_scope='through_closure', original_full_protocol_response=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=['diagnostic'])
    for name in ('scene-manifest', 'parameter-record', 'request'):
        parser.add_argument('--'+name, type=Path, required=True)
    parser.add_argument('--now-sec', type=float, required=True)
    parser.add_argument('--timeout-sec', type=float, required=True)
    parser.add_argument('--display-run-id')
    args = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel isolation required')
    if not math.isfinite(args.timeout_sec) or not 0 < args.timeout_sec <= 120.:
        raise ValueError('finite original wall budget required')
    from .a_twin_evaluator import ADynamicTwinEvaluator, _Rollout, MeasuredTimings, PredictionStop
    root = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    out = root/'diagnostic'; out.mkdir()
    payload = json.loads(args.request.read_bytes()); write_new(out/'request.json', payload)
    owner = ADynamicTwinEvaluator(scene_manifest=reference(args.scene_manifest),
                                  parameter_record=reference(args.parameter_record))
    owner.assert_sources_current()
    timers = MeasuredTimings(); started = time.monotonic(); rollout = None
    response = None; failure = None
    try:
        normalized = owner.engine._validate_v3_payload(payload, now_sec=args.now_sec,
            max_snapshot_age_sec=owner.backend.max_snapshot_age_sec)
        if (normalized['model_choice'] != 'unknown_tabletop'
                or normalized['object_model']['mass_kg'] != owner.params['/mujoco_digital_twin/unknown_object_mass_bound/maximum_mass_kg']
                or normalized['object_model']['friction'] != owner.params['/mujoco_digital_twin/object_model/friction_lower_bound']):
            raise PredictionStop('A_TWIN_OBJECT_DYNAMICS_POLICY_MISMATCH', 'original unknown-object dynamics policy required')
        rollout = _Rollout(owner, normalized, out, started+args.timeout_sec,
            cancel_requested=lambda:(root/'display_stop.json').exists(),
            timings=timers, display_run_id=args.display_run_id, stop_after_closure=True)
        _, response = rollout.run()
        if response.get('failure_code'):
            failure = dict(code=response['failure_code'], reason=response['failure_reason'], phase=rollout.phase)
    except Exception as exc:
        failure = dict(code=getattr(exc, 'code', 'CLOSURE_DIAGNOSTIC_ERROR'), reason=str(exc),
                       phase=getattr(rollout, 'phase', 'request_validation'))
        response = dict(failure_code=failure['code'], failure_reason=failure['reason'], partial_simulation_success=False)
    finally:
        if rollout is not None:
            rollout.close()
    response.update(lift_tested=False, lift_success=None, full_task_success=None,
                    simulation_ok=None, original_full_protocol_response=False)
    if failure is not None:
        response['partial_simulation_success'] = False
    summary = rollout.summary(response) if rollout is not None else dict(
        prediction_mj_step_calls=0, simulation_time_sec=0., stages_completed=[],
        qpos_written_during_dynamic_steps=False)
    report = dict(schema=1, kind='closure_only_prediction_diagnostic',
        run_id=args.display_run_id or 'mujoco-'+uuid.uuid4().hex,
        request=reference(out/'request.json'), scene_manifest=reference(args.scene_manifest),
        parameter_record=reference(args.parameter_record), configuration=owner.configuration(),
        evaluation_scope='through_closure', requested_endpoint='loaded_opposed_closure',
        lift_tested=False, lift_success=None, post_lift_hold_tested=False,
        first_failure=failure, response=response, original_gate=None,
        gate_not_called_reason='partial observation result is not a complete production protocol response',
        gate_qualification_eligible=False, full_task_success=None, complete_task_trials=0,
        hardware_connected=False, now_sec=args.now_sec, timeout_sec=args.timeout_sec,
        wall_sec=time.monotonic()-started, measured_timings=timers.report(owner.np), **summary)
    write_new(out/'result.json', plain(report))
    write_new(out/'performance.json', dict(timers.report(owner.np), evaluation_wall_sec=time.monotonic()-started))
    print(json.dumps(dict(run_id=report['run_id'], partial_simulation_success=response.get('partial_simulation_success'),
        lift_tested=False, lift_success=None, first_failure=failure, real_mj_step_calls=summary['prediction_mj_step_calls'])))


if __name__ == '__main__':
    main()
