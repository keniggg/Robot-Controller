"""Explicit instance-local bridge for the authorized simulation closure phase.

No production file is edited. Production replies still use their original
validator. Only a reply issued by this qualified boundary can use the separate
phase validator. This module never receives world contacts or target truth.
"""
import inspect
import io
import json
import os
from pathlib import Path
import types
import threading

from .closure_phase import KIND,PhaseValidation,validate_phase_response
from .evidence import checked_path,reference,write_new


def validator(original,boundary):
    def validate(response,expected_plan_id,min_score,expected_candidate_source=None,
                 expected_candidate_source_lineage=None,require_lift_success=True):
        if not isinstance(response,dict) or response.get('kind')!=KIND:
            return original(response,expected_plan_id,min_score,
                expected_candidate_source=expected_candidate_source,
                expected_candidate_source_lineage=expected_candidate_source_lineage,
                require_lift_success=require_lift_success)
        try:
            if (require_lift_success is not False or not boundary.closure_phase
                    or not boundary.available or not boundary.evaluator.phase_qualified):
                raise ValueError('explicit qualified no-lift phase is required')
            encoded=json.dumps(response,sort_keys=True,allow_nan=False)
            if boundary.phase_responses.get(expected_plan_id)!=encoded:
                raise ValueError('reply was not issued by this current prediction boundary')
            owner=boundary.evaluator;owner.assert_sources_current()
            report=json.loads(checked_path(response['report']).read_bytes())
            if report['response']!={k:v for k,v in response.items() if k!='report'}:
                raise ValueError('phase reply differs from immutable physical report')
            request=json.loads(checked_path(report['request']).read_bytes())
            if (request['plan_id']!=expected_plan_id
                    or report['request']['sha256']!=response['request_sha256']):
                raise ValueError('phase request identity differs')
            return validate_phase_response(response,expected_plan_id,binding=owner.binding,
                candidate_source=expected_candidate_source,
                candidate_source_lineage=list(expected_candidate_source_lineage or ()))
        except (KeyError,TypeError,ValueError,AttributeError) as exc:
            return PhaseValidation(False,'SIMULATION_CLOSURE_BOUNDARY_INVALID',str(exc))
    return validate


def finish_without_lift(task,plan,gcfg,graph,output):
    """Retain original checkpoints and terminal HOLDING; ask owner to evaluate."""
    from alicia_flexible_grasp.grasp.grasp_state_machine import GraspStages
    if not task._execution_checkpoint(plan,gcfg,'hold after closure'):return False
    if not task._execution_checkpoint(plan,gcfg,'hold result acknowledgement'):return False
    row=dict(kind='simulation_closure_endpoint_requested',plan_id=str(plan.plan_id),
        source_stamp_ns=graph.bus.now_ns,original_production_success=False,
        original_task_terminal_state='HOLDING',simulation_contact_verification='pending_physics_owner',
        real_tactile_claim=False,lift_tested=False,lift_success=None,full_task_success=None)
    wire=io.BytesIO();plan.serialize(wire);path=output/'closed_plan.bin';path.write_bytes(wire.getvalue())
    row.update(plan_wire=reference(path),plan_source_stamp_ns=plan.header.stamp.to_nsec(),
        refinement_status=str(plan.refinement_status),fused_view_count=int(plan.fused_view_count),
        candidate_source=str(plan.candidate_source),target_track_id=str(plan.target_track_id))
    graph.closure_endpoint=write_new(output/'endpoint_request.json',row)
    task.set_state(GraspStages.HOLDING,
        'SIMULATION_CLOSURE_ENDPOINT: awaiting independent MuJoCo contact/chain evaluation; no lift',False)
    return False


def endpoint_recorder(original,record):
    """Observe the original bound signature without changing its decision."""
    signature=inspect.signature(original)
    def arrived(*args,**kwargs):
        plan=signature.bind(*args,**kwargs).arguments['plan']
        value=original(*args,**kwargs)
        record('original_observation_endpoint_check',passed=value is True,plan_id=str(plan.plan_id))
        return value
    return arrived


def install(graph,parameters,output):
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    boundary=graph.twin_boundary
    if not boundary.closure_phase or not boundary.available:raise ValueError('qualified separate phase required')
    if (parameters.get('/mujoco_digital_twin/unknown_lift_gate_enabled') is not False
            or parameters.get('/grasp/unknown_lift_after_close_enabled') is not False):
        raise ValueError('original no-lift policy must already be configured')
    output=Path(output);output.mkdir();saved=[];seen=set();graph.closure_endpoint=None
    for name in ('remote','task'):
        node=graph.nodes[name]
        for _,method in inspect.getmembers(type(node),inspect.isfunction):
            globals_=method.__globals__
            if id(globals_) in seen or 'validate_mujoco_gate_response' not in globals_:continue
            seen.add(id(globals_));original=globals_['validate_mujoco_gate_response']
            saved.append((globals_,original));globals_['validate_mujoco_gate_response']=validator(original,boundary)
    if len(saved)!=2:
        for globals_,original in saved:globals_['validate_mujoco_gate_response']=original
        raise ValueError('expected exactly the original remote and task validator bindings')
    task=graph.nodes['task'];old_finish=task._finish_grasp_without_lift
    task._finish_grasp_without_lift=types.MethodType(
        lambda self,plan,gcfg:finish_without_lift(self,plan,gcfg,graph,output),task)
    observed=[];counter=[0];lock=threading.Lock()
    def record(event,**fields):
        with lock:
            counter[0]+=1
            if counter[0]>128:return
            write_new(output/('chain_%03d.json'%counter[0]),dict(event=event,
                source_stamp_ns=graph.bus.now_ns,world_truth_received=False,**fields))
    remote=graph.nodes['remote']
    original=remote._resolve_reached_view_observation
    def reached(msg):
        value=original(msg)
        record('reached_view_rgbd_resolved',resolved=value is not None,
            source_frame_stamp_ns=int(value.stamp_ns) if value is not None else None,
            phase_id=int(msg.phase_id),reference_source_stamp_ns=msg.reference_source_stamp.to_nsec())
        return value
    observed.append((remote,'_resolve_reached_view_observation',original))
    remote._resolve_reached_view_observation=reached
    original_arrived=task._converge_far_field_observation_endpoint
    observed.append((task,'_converge_far_field_observation_endpoint',original_arrived))
    task._converge_far_field_observation_endpoint=endpoint_recorder(original_arrived,record)
    write_new(output/'configuration.json',dict(kind='explicit_simulation_closure_phase_adapter',
        source=reference(__file__),qualification=boundary.evaluator.phase_qualification_ref,
        original_production_validation_preserved=True,typed_phase_validation_bindings=len(saved),
        original_final_checkpoints_preserved=True,real_tactile_claim=False,lift_tested=False,
        original_task_success_never_fabricated=True,world_truth_received=False,hardware_connected=False))
    def restore():
        task._finish_grasp_without_lift=old_finish
        for owner,name,value in observed:setattr(owner,name,value)
        for globals_,original in saved:globals_['validate_mujoco_gate_response']=original
    return restore
