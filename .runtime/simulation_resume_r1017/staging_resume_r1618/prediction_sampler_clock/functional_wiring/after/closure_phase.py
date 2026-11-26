"""Explicit simulation-only prediction contract ending at loaded closure.

This is not a production MuJoCo response or real tactile confirmation. The
user authorized this separate phase on 2026-11-08. Production validation stays
unchanged; a qualified, explicitly selected local adapter is required to use
this protocol. All dynamics reuse the existing checked ctrl-only rollout.
"""
from dataclasses import dataclass
import ast
from functools import lru_cache
import hashlib
import json
import math
import os
from pathlib import Path
import time
import xml.etree.ElementTree as ET

from .evidence import checked_path, reference, write_new, plain
from .closure_horizon import POLICY as HORIZON_POLICY, validate as validate_horizon

KIND='simulation_loaded_closure_prediction_v1'
SCOPE='through_loaded_closure'
DETACHED_SAMPLER_CLOCK='actual_detached_prediction_steps'
REQUIRED_STAGES=('original_sampled_reference_collision_check','opening',
                 'pregrasp','approach','grasp','loaded_opposed_closure')


@lru_cache(maxsize=4)
def source_limits(source_sha):
    """Read literal limits from the hash-bound source, without loading a server."""
    path=Path(__file__).resolve().parents[1]/'tools/mujoco_digital_twin_server.py'
    checked_path(dict(path=str(path),sha256=source_sha))
    names=('CARTESIAN_LIFT_POSITION_TOLERANCE_M',
           'CARTESIAN_LIFT_ORIENTATION_TOLERANCE_RAD',
           'MAX_OPPOSED_CONTACT_NORMAL_ANGLE_DEG','MAX_DYNAMIC_LIFT_SAMPLES',
           'MAX_INNER_GAP_M')
    result={}
    for node in ast.parse(path.read_bytes()).body:
        if isinstance(node,ast.Assign):
            for target in node.targets:
                if isinstance(target,ast.Name) and target.id in names:
                    result[target.id]=ast.literal_eval(node.value)
    if set(result)!=set(names):raise ValueError('original physical limits unavailable')
    return result


def current_limits():
    path=Path(__file__).resolve().parents[1]/'tools/mujoco_digital_twin_server.py'
    return source_limits(reference(path)['sha256'])


@dataclass(frozen=True)
class PhaseValidation:
    ok: bool
    code: str
    reason: str
    score: float=0.0  # No lift-dependent aggregate score is invented.


def finite(value):
    if type(value) not in (int,float) or not math.isfinite(value):
        raise ValueError('finite numeric evidence required')
    return float(value)


def loaded_opposed_contact(measurement):
    """Independently recheck the original loaded opposed contact geometry."""
    c=measurement['classification'];g=measurement['gripper']
    if c['two_sided'] is not True or c['disallowed_collision'] is not False:
        raise ValueError('loaded two-sided collision-free closure required')
    gap=finite(g['measured_inner_gap_m'])
    limits=current_limits()
    if not 0.<gap<=limits['MAX_INNER_GAP_M']:
        raise ValueError('measured gap outside original physical aperture')
    axis=[finite(v) for v in g['jaw_axis_base']]
    if len(axis)!=3 or abs(math.sqrt(sum(v*v for v in axis))-1.)>1e-3:
        raise ValueError('unit jaw axis required')
    norm=math.sqrt(sum(v*v for v in axis));axis=[v/norm for v in axis]
    center=[finite(v) for v in measurement['object_position_m']]
    if len(center)!=3:raise ValueError('object contact reference must be three-dimensional')
    for side in ('left','right'):
        if finite(g[side+'_object_normal_force_n'])<=0.:
            raise ValueError('both fingers must carry positive object force')
    contacts={'left':[],'right':[]}
    for ct in g['finger_object_contacts']:
        side=ct.get('finger')
        if side not in contacts:continue
        position=[finite(v) for v in ct['position_base_m']]
        normal=[finite(v) for v in ct['normal_base']]
        if len(position)!=3 or len(normal)!=3:
            raise ValueError('three-dimensional contact geometry required')
        nn=math.sqrt(sum(v*v for v in normal))
        if abs(nn-1.)>1e-3:continue
        cosine=sum(a*n for a,n in zip(axis,normal))/nn
        if abs(cosine)<math.cos(math.radians(limits['MAX_OPPOSED_CONTACT_NORMAL_ANGLE_DEG'])) or finite(ct['normal_force_n'])<=0.:
            continue
        contacts[side].append((sum((p-c)*a for p,c,a in zip(position,center,axis)),cosine))
    if not any(left[0]*right[0]<0. and left[1]*right[1]<0.
               for left in contacts['left'] for right in contacts['right']):
        raise ValueError('no loaded opposed contact pair')
    return True


def validate_phase_response(response,plan_id,*,binding,candidate_source,candidate_source_lineage):
    """Validate only this typed phase; never reinterpret a production reply."""
    try:
        json.dumps(response,allow_nan=False)
        if (response.get('kind')!=KIND or response.get('evaluation_scope')!=SCOPE
                or response.get('binding')!=binding or response.get('plan_id')!=plan_id
                or not isinstance(plan_id,str) or not plan_id):
            raise ValueError('phase, model/source binding or plan identity mismatch')
        if (response.get('candidate_source')!=candidate_source
                or response.get('candidate_source_lineage')!=candidate_source_lineage):
            raise ValueError('candidate provenance mismatch')
        from alicia_flexible_grasp.grasp.rich_plan_integrity import validate_candidate_source
        validate_candidate_source(candidate_source,candidate_source_lineage)
        if (response.get('hardware_connected') is not False
                or response.get('original_full_protocol_response') is not False
                or response.get('lift_tested') is not False or response.get('lift_success') is not None
                or response.get('full_task_success') is not None):
            raise ValueError('phase must not claim hardware, lift or full-task success')
        if type(response.get('phase_ok')) is not bool:
            raise ValueError('explicit phase verdict required')
        if not response['phase_ok']:
            code=response.get('failure_code')
            if not isinstance(code,str) or not code:
                raise ValueError('failed phase must name its actual failure')
            return PhaseValidation(False,code,str(response.get('failure_reason','')))
        if response.get('failure_code')!='':
            raise ValueError('successful phase cannot retain a failed component')
        summary=response['physics']
        if (summary['qpos_written_during_dynamic_steps'] is not False
                or type(summary['prediction_mj_step_calls']) is not int
                or summary['prediction_mj_step_calls']<=0
                or not 0.<finite(summary['simulation_time_sec'])
                or tuple(summary['stages_completed'])!=REQUIRED_STAGES):
            raise ValueError('complete actual pre-lift rollout required')
        if response.get('application_deadline_evidence') is None:
            if not 0.<=finite(response['wall_sec'])<=finite(response['timeout_sec'])<=120.:
                raise ValueError('original prediction deadline exceeded')
        else:
            from .prediction_clock import validate_receipt
            validate_receipt(response['application_deadline_evidence'],plan_id=plan_id,
                timeout_sec=finite(response['timeout_sec']),wall_sec=finite(response['wall_sec']))
        ik=response['ik_results']
        limits=current_limits()
        if [r['name'] for r in ik]!=['pregrasp','approach','grasp','lift']:
            raise ValueError('original four kinematic checks required')
        for r in ik:
            if (r['success'] is not True
                    or not 0.<=finite(r['position_error_m'])<=limits['CARTESIAN_LIFT_POSITION_TOLERANCE_M']
                    or not 0.<=finite(r['orientation_error'])<=limits['CARTESIAN_LIFT_ORIENTATION_TOLERANCE_RAD']):
                raise ValueError('original strict IK evidence failed')
        close=response['close_evidence'];count=close['requested_phase_samples']
        if (type(count) is not int or not 0<count<=limits['MAX_DYNAMIC_LIFT_SAMPLES'] or close['preparation_samples']!=count
                or close['close_samples']!=count):
            raise ValueError('complete support preparation and closure samples required')
        from .closure_contact_reference import CONTACTS, POLICY as CONTACT_POLICY, validate as validate_contact_horizon
        policy = binding.get('simulation_horizon_policy')
        if policy == HORIZON_POLICY:
            if binding.get('contact_reference_policy') not in (None, 'joint_target'):
                raise ValueError('contact reference and horizon bindings disagree')
            validate_horizon(summary['simulation_horizon'], actual_steps=summary['prediction_mj_step_calls'],
                simulation_time_sec=summary['simulation_time_sec'], close_samples=count)
        elif policy == CONTACT_POLICY and binding.get('contact_reference_policy') == CONTACT_POLICY:
            validate_contact_horizon(summary['simulation_horizon'], actual_steps=summary['prediction_mj_step_calls'],
                simulation_time_sec=summary['simulation_time_sec'], close_samples=count,
                maximum_contact_samples=limits['MAX_DYNAMIC_LIFT_SAMPLES'])
            if binding.get('stationary_sampler_clock_policy') == DETACHED_SAMPLER_CLOCK:
                for segment in summary['simulation_horizon']['segments']:
                    if segment['name'] in CONTACTS:
                        sampler=segment['reference']['stable_capture']['original_bounded_sampler']
                        if (sampler.get('sampling_deadline_clock') != DETACHED_SAMPLER_CLOCK
                                or sampler.get('original_sampling_budget_sec') != 2.
                                or sampler.get('independent_rollout_wall_and_cancel_checks_retained') is not True):
                            raise ValueError('bound detached stationary sampling clock required')
        else:
            raise ValueError('derived closure horizon policy binding required')
        loaded_opposed_contact(close['close_final_state'])
        return PhaseValidation(True,'SIMULATION_LOADED_CLOSURE_VERIFIED',
            'Actual checked prediction through loaded opposed closure; no lift or hardware claim')
    except (KeyError,TypeError,ValueError,AttributeError,OverflowError) as exc:
        return PhaseValidation(False,'SIMULATION_CLOSURE_EVIDENCE_INVALID',str(exc))


def robot_signature(scene,assets):
    """Bind every robot/support/camera value; discard only private target body.

    Prediction reconstructs that target from the measured request, exactly as
    ADynamicTwinEvaluator does. This permits different unknown world shapes
    without inheriting their private dimensions or changing robot qualification.
    """
    root=ET.fromstring((Path(scene)/'model.xml').read_text())
    world=root.find('worldbody');target=world.find("body[@name='diagnostic_target']")
    if target is None:raise ValueError('one canonical private target body required')
    world.remove(target)
    value=dict(xml=ET.tostring(root,encoding='unicode'),assets=assets)
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':')).encode()).hexdigest()


def acceptance_envelope(envelope):
    if envelope.get('kind')!='simulation_closure_phase_acceptance':
        raise ValueError('separate simulation phase acceptance envelope required')
    isolation=json.loads(checked_path(envelope['isolation_result']).read_bytes())
    command=json.loads(checked_path(envelope['command']).read_bytes())
    if (isolation.get('passed') is not True or isolation.get('returncode')!=0
            or isolation.get('source_changed') or isolation.get('boundary_attempts')
            or isolation.get('import_violations')
            or isolation.get('source_manifest_sha256')!=command.get('manifest_sha256')):
        raise ValueError('phase qualification isolation/source audit failed')
    argv=command.get('command',[])
    if not any(argv[i:i+3]==['-m','simulation_validation.closure_phase','qualify'] for i in range(len(argv))):
        raise ValueError('wrong finite phase qualification entry')
    return json.loads(checked_path(envelope['qualification']).read_bytes())


def qualification_checks(reports):
    if len(reports)!=4:
        return dict(qualified=False,reason='positive, repeat, collision and no-contact cases required')
    first,repeat,collision,contact=reports
    checks=dict(
        binding_equal=all(r['binding']==first['binding'] for r in reports),
        positive_loaded_closure=all(r['phase_validation']['ok'] is True for r in (first,repeat)),
        repeat_same_input=first['request']['sha256']==repeat['request']['sha256'],
        repeat_same_final_state=bool(first.get('final_state_sha256')) and first.get('final_state_sha256')==repeat.get('final_state_sha256'),
        repeat_same_every_physical_sample=bool(first.get('physical_trace_sha256')) and first.get('physical_trace_sha256')==repeat.get('physical_trace_sha256'),
        collision_rejected=collision['phase_validation']['ok'] is False and collision['response']['failure_code']=='MUJOCO_COLLISION',
        physical_no_contact_rejected=contact['phase_validation']['ok'] is False and contact['response']['failure_code']=='MUJOCO_CONTACT_FAILED' and contact.get('prediction_mj_step_calls',0)>0,
        no_lift=all(r['response'].get('lift_tested') is False and
                    not any(s in ('lift','lift_hold','lift_diagnostics_completed') for s in r.get('stages_completed',[])) for r in reports),
        no_state_prescription=all(r.get('qpos_written_during_dynamic_steps') is False for r in reports),
        deadlines=all(0.<=r['wall_sec']<=r['return_wall_sec']<=r['timeout_sec']<=120. for r in reports))
    return dict(qualified=all(checks.values()),checks=checks)


def trace_identity(report):
    """Hash every physical field, excluding only measured CPU step duration."""
    from .prediction_records import open_prediction_trace
    trace=checked_path(report['trace']);count=0;previous=0.;digest=hashlib.sha256()
    with open_prediction_trace(trace,'rt') as stream:
        for line in stream:
            row=json.loads(line);count+=1
            if row['step']!=count or row['simulation_time_sec']<=previous or row['phase'] in ('lift','lift_hold'):
                raise ValueError('physical trace sequence/time/scope differs')
            previous=row['simulation_time_sec'];row.pop('mj_step_wall_ns')
            digest.update(json.dumps(row,sort_keys=True,separators=(',',':'),allow_nan=False).encode()+b'\n')
    checked_path(report['trace'])
    if count!=report['prediction_mj_step_calls'] or previous!=report['simulation_time_sec']:
        raise ValueError('physical trace and report disagree')
    return digest.hexdigest()


@lru_cache(maxsize=1)
def evaluator_class():
    # Keep geometry validation importable without initializing MuJoCo or ROS.
    from .a_twin_evaluator import ADynamicTwinEvaluator,_Rollout,MeasuredTimings,PredictionStop
    class SimulationClosureEvaluator(ADynamicTwinEvaluator):
        evaluation_scope=SCOPE

        def __init__(self,*,scene_manifest,parameter_record,qualification_record=None,aperture_projection='cached',
                     contact_reference_policy=None,stationary_sampler_clock_policy=None):
            if aperture_projection not in ('original','cached'):raise ValueError('unknown aperture projection contract')
            from .closure_contact_reference import POLICY as CONTACT_POLICY, LEGACY
            proof_binding={}
            if qualification_record and (contact_reference_policy is None or stationary_sampler_clock_policy is None):
                proof=acceptance_envelope(json.loads(checked_path(qualification_record).read_bytes()))
                proof_binding=proof.get('binding',{})
            if contact_reference_policy is None:
                contact_reference_policy=proof_binding.get('contact_reference_policy',LEGACY)
            if contact_reference_policy not in (LEGACY, CONTACT_POLICY):
                raise ValueError('unknown contact reference prediction contract')
            if stationary_sampler_clock_policy is None:
                stationary_sampler_clock_policy=proof_binding.get('stationary_sampler_clock_policy','host_monotonic')
            if (stationary_sampler_clock_policy not in ('host_monotonic',DETACHED_SAMPLER_CLOCK)
                    or (stationary_sampler_clock_policy==DETACHED_SAMPLER_CLOCK and contact_reference_policy!=CONTACT_POLICY)):
                raise ValueError('detached stationary sampling requires source-following closure prediction')
            self.contact_reference_policy = contact_reference_policy
            self.detached_stationary_sampler_clock=stationary_sampler_clock_policy==DETACHED_SAMPLER_CLOCK
            super().__init__(scene_manifest=scene_manifest,parameter_record=parameter_record,
                allow_measured_policy_derivation=True)
            self.aperture_projection=aperture_projection
            self.source_hashes[str(Path(__file__).resolve())]=reference(__file__)['sha256']
            horizon=Path(__file__).with_name('closure_horizon.py')
            self.source_hashes[str(horizon.resolve())]=reference(horizon)['sha256']
            adapter=Path(__file__).with_name('closure_phase_adapter.py')
            if adapter.exists():self.source_hashes[str(adapter.resolve())]=reference(adapter)['sha256']
            cache=Path(__file__).with_name('cad_aperture.py')
            self.source_hashes[str(cache.resolve())]=reference(cache)['sha256']
            clock_source=Path(__file__).with_name('prediction_clock.py')
            self.source_hashes[str(clock_source.resolve())]=reference(clock_source)['sha256']
            if self.manifest.get('mimic_solver_contrast'):
                from .mimic_solver_contrast import validate_audit
                validate_audit(self.manifest['mimic_solver_contrast'],self.source_model,self.mj,self.np)
                implementation=Path(__file__).with_name('mimic_solver_contrast.py')
                self.source_hashes[str(implementation.resolve())]=reference(implementation)['sha256']
            self.binding=dict(kind=KIND,robot_sha256=robot_signature(self.scene,self.assets),
                parameter_sha256=self.parameter_ref['sha256'],sources=dict(self.source_hashes),
                aperture_projection=aperture_projection,simulation_horizon_policy=HORIZON_POLICY,
                constraint_diagnostics_policy='phase_and_terminal')
            if contact_reference_policy == CONTACT_POLICY:
                implementation = Path(__file__).with_name('closure_contact_reference.py')
                self.source_hashes[str(implementation.resolve())] = reference(implementation)['sha256']
                self.binding.update(contact_reference_policy=CONTACT_POLICY,
                    simulation_horizon_policy=CONTACT_POLICY, sources=dict(self.source_hashes))
            if self.detached_stationary_sampler_clock:
                self.binding['stationary_sampler_clock_policy']=DETACHED_SAMPLER_CLOCK
            self.phase_qualification_ref=dict(qualification_record) if qualification_record else None
            self.phase_qualified=False
            self.qualification_ref=None
            self.qualified_for_gate=False  # Never claims original full-protocol qualification.
            if qualification_record:
                self.phase_qualified=self.validate_phase_qualification(
                    json.loads(checked_path(qualification_record).read_bytes()))
                if not self.phase_qualified:raise ValueError('phase qualification is incomplete or changed')

        def configuration(self):
            return dict(kind=KIND,evaluation_scope=SCOPE,binding=self.binding,
                phase_qualified=self.phase_qualified,phase_qualification=self.phase_qualification_ref,
                qualified_for_gate=False,original_full_protocol_response=False,
                hardware_connected=False,lift_tested=False,full_task_success=None)

        def validate_phase_qualification(self,envelope):
            self.assert_sources_current();proof=acceptance_envelope(envelope)
            if proof.get('qualified') is not True or proof.get('binding')!=self.binding:return False
            cases=proof.get('cases',[])
            if [c.get('role') for c in cases]!=['positive','repeat','collision_negative','contact_negative']:return False
            reports=[]
            for case in cases:
                r=json.loads(checked_path(case['result']).read_bytes())
                if r.get('binding')!=self.binding:return False
                request=json.loads(checked_path(r['request']).read_bytes())
                final=checked_path(r['final_state'])
                if reference(final)['sha256']!=r.get('final_state_sha256'):return False
                key=(r['trace']['path'],r['trace']['sha256'])
                checked_path(r['trace'])
                if key not in self._verified_trace_sequences:
                    self._verified_trace_sequences[key]=trace_identity(r)
                r['physical_trace_sha256']=self._verified_trace_sequences[key]
                if case.get('physical_trace_sha256')!=r['physical_trace_sha256']:return False
                if any(r.get(k)!=v for k,v in r['response']['physics'].items()):return False
                validation=validate_phase_response(r['response'],request['plan_id'],binding=self.binding,
                    candidate_source=request['candidate_source'],candidate_source_lineage=request['candidate_source_lineage'])
                if plain(validation)!=r['phase_validation']:return False
                r['return_wall_sec']=case['return_wall_sec'];reports.append(r)
            probes=proof.get('protocol_negatives',[])
            if [p.get('role') for p in probes]!=['stale','future','source_invalid']:return False
            for probe in probes:
                r=json.loads(checked_path(probe['result']).read_bytes())
                request=json.loads(checked_path(r['request']).read_bytes())
                if r['binding']!=self.binding or r['response']['phase_ok'] or r['prediction_mj_step_calls']!=0:return False
                try:
                    self.engine._validate_v3_payload(request,now_sec=r['now_sec'],max_snapshot_age_sec=self.backend.max_snapshot_age_sec)
                except self.engine.ProtocolValidationError as exc:
                    if exc.code!=r['response']['failure_code']:return False
                else:return False
            return qualification_checks(reports)['qualified']

        def evaluate(self,payload,*,now_sec,timeout_sec,output,cancel_requested=None,task_budget=None):
            started=time.monotonic();started_cpu=time.process_time();timeout=finite(timeout_sec)
            if not 0.<timeout<=self.params['/mujoco_digital_twin/timeout_sec']<=120.:
                raise ValueError('unchanged original prediction deadline required')
            deadline=started+timeout;cancel=cancel_requested
            if self.detached_stationary_sampler_clock and self.phase_qualified and task_budget is None:
                raise ValueError('qualified detached stationary sampling requires parent physical task clock')
            if task_budget is not None:
                from .prediction_clock import Reader
                from .evidence import digest
                if (not isinstance(task_budget,Reader) or not self.phase_qualified
                        or task_budget.contract['payload_digest']!=digest(payload)
                        or task_budget.contract['plan_id']!=payload.get('plan_id')
                        or task_budget.contract['timeout_sec']!=timeout):
                    raise ValueError('qualified same-request physical prediction clock required')
                deadline=task_budget.contract['resource_deadline_ns']/1e9
                cancel=lambda:bool((cancel_requested and cancel_requested()) or task_budget.expired())
            finite(now_sec);output=Path(output);output.mkdir()
            raw=json.dumps(payload,allow_nan=False).encode();payload=json.loads(raw)
            (output/'request.json').write_bytes(raw);timers=MeasuredTimings();rollout=None;rows=[];failure=None;close={}
            if not self.lock.acquire(blocking=False):raise RuntimeError('phase prediction already owned')
            try:
                self.assert_sources_current()
                normalized=self.engine._validate_v3_payload(payload,now_sec=now_sec,max_snapshot_age_sec=self.backend.max_snapshot_age_sec)
                if (normalized['model_choice']!='unknown_tabletop'
                    or normalized['object_model']['mass_kg']!=self.params['/mujoco_digital_twin/unknown_object_mass_bound/maximum_mass_kg']
                    or normalized['object_model']['friction']!=self.params['/mujoco_digital_twin/object_model/friction_lower_bound']):
                    raise PredictionStop('A_TWIN_OBJECT_DYNAMICS_POLICY_MISMATCH','original measured-object dynamics policy required')
                from .closure_contact_reference import LEGACY, rollout_class
                rollout_type = _Rollout if self.contact_reference_policy == LEGACY else rollout_class()
                rollout=rollout_type(self,normalized,output,deadline,cancel,timings=timers,
                    stop_after_closure=True,trajectory_horizon=True,constraint_diagnostics='phase_and_terminal')
                rows,result=rollout.run();close=result.get('close_evidence',{})
                if result.get('failure_code'):
                    failure=dict(code=result['failure_code'],reason=result.get('failure_reason',''),phase=rollout.phase)
                elif result.get('partial_simulation_success') is not True:
                    failure=dict(code='SIMULATION_CLOSURE_INCOMPLETE',reason='closure did not finish',phase=rollout.phase)
            except Exception as exc:
                failure=dict(code=getattr(exc,'code','SIMULATION_CLOSURE_ERROR'),reason=str(exc),phase=getattr(rollout,'phase','validation'))
            finally:
                if rollout:rollout.close()
                self.lock.release()
            summary=(rollout.summary({}) if rollout else dict(prediction_mj_step_calls=0,simulation_time_sec=0.,
                qpos_written_during_dynamic_steps=False,stages_completed=[],final_state_sha256=None))
            wall=time.monotonic()-started
            deadline_evidence=None
            if task_budget is None:
                if wall>timeout:failure=dict(code='MUJOCO_PREDICTION_TIMEOUT',reason='original prediction deadline exceeded',phase=getattr(rollout,'phase','validation'))
            else:
                from .prediction_clock import validate_receipt
                try:
                    deadline_evidence=task_budget.receipt()
                    validate_receipt(deadline_evidence,plan_id=payload.get('plan_id'),timeout_sec=timeout,wall_sec=wall)
                except Exception as exc:
                    code=('MUJOCO_PREDICTION_TIMEOUT' if 'deadline exceeded' in str(exc)
                          or 'watchdog exceeded' in str(exc) else 'SIMULATION_PREDICTION_CLOCK_INVALID')
                    failure=dict(code=code,reason=str(exc),phase=getattr(rollout,'phase','validation'))
            response=dict(kind=KIND,evaluation_scope=SCOPE,binding=self.binding,plan_id=payload.get('plan_id'),
                candidate_source=payload.get('candidate_source'),candidate_source_lineage=payload.get('candidate_source_lineage'),
                request_sha256=reference(output/'request.json')['sha256'],source_snapshot_stamp_sec=payload.get('snapshot_stamp_sec'),
                phase_ok=failure is None,failure_code='' if failure is None else failure['code'],
                failure_reason='' if failure is None else failure['reason'],physics=summary,
                ik_results=[dict(name=name,**row) for name,row in rows],close_evidence=close,
                wall_sec=wall,timeout_sec=timeout,lift_tested=False,lift_success=None,
                original_full_protocol_response=False,hardware_connected=False,full_task_success=None)
            if deadline_evidence is not None:
                response['application_deadline_evidence']=deadline_evidence
            validation=validate_phase_response(response,payload.get('plan_id'),binding=self.binding,
                candidate_source=payload.get('candidate_source'),candidate_source_lineage=payload.get('candidate_source_lineage'))
            if response['phase_ok'] and not validation.ok:
                response.update(phase_ok=False,failure_code=validation.code,failure_reason=validation.reason)
                failure=dict(code=validation.code,reason=validation.reason,phase='phase_evidence')
            report=dict(schema=1,kind=KIND,binding=self.binding,request=reference(output/'request.json'),
                scene_manifest=self.manifest_ref,parameter_record=self.parameter_ref,now_sec=now_sec,timeout_sec=timeout,
                response=response,phase_validation=plain(validation),first_failure=failure,wall_sec=wall,
                measured_timings=timers.report(self.np),hardware_connected=False,full_task_success=None,**summary)
            report['process_cpu_sec']=time.process_time()-started_cpu
            report_ref=write_new(output/'result.json',plain(report))
            response['report']=report_ref
            return response
    return SimulationClosureEvaluator


def main():
    import argparse
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('operation',choices=('diagnostic','qualify','seal'))
    for n in ('scene-manifest','parameter-record','request','collision-request','contact-request','run-directory'):
        p.add_argument('--'+n,type=Path)
    p.add_argument('--now-sec',type=float);p.add_argument('--timeout-sec',type=float,default=40.)
    from .closure_contact_reference import POLICY as CONTACT_POLICY, LEGACY
    p.add_argument('--contact-reference-policy',choices=(LEGACY,CONTACT_POLICY),default=LEGACY)
    p.add_argument('--stationary-sampler-clock-policy',choices=('host_monotonic',DETACHED_SAMPLER_CLOCK),
        default='host_monotonic')
    a=p.parse_args()
    if a.stationary_sampler_clock_policy==DETACHED_SAMPLER_CLOCK and a.operation!='qualify':
        p.error('unbound detached stationary clock is limited to standalone qualification')
    if a.operation=='seal':
        root=a.run_directory
        envelope=dict(kind='simulation_closure_phase_acceptance',qualification=reference(root/'qualification.json'),
            isolation_result=reference(root/'isolation_result.json'),command=reference(root/'command.json'))
        proof=acceptance_envelope(envelope)
        if proof.get('qualified') is not True:raise ValueError('phase qualification did not pass')
        print(json.dumps(write_new(root/'accepted_phase_qualification.json',envelope)));return
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    root=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    owner=evaluator_class()(scene_manifest=reference(a.scene_manifest),parameter_record=reference(a.parameter_record),
        contact_reference_policy=a.contact_reference_policy,
        stationary_sampler_clock_policy=a.stationary_sampler_clock_policy)
    cases=[('positive',a.request)]
    if a.operation=='qualify':
        if a.collision_request is None or a.contact_request is None:raise ValueError('two frozen negative requests required')
        cases += [('repeat',a.request),('collision_negative',a.collision_request),('contact_negative',a.contact_request)]
    reports=[];entries=[];probes=[]
    for role,path in cases:
        started=time.monotonic();response=owner.evaluate(json.loads(path.read_bytes()),now_sec=a.now_sec,
            timeout_sec=a.timeout_sec,output=root/role)
        returned=time.monotonic()-started;r=json.loads(checked_path(response['report']).read_bytes());r['return_wall_sec']=returned
        r['physical_trace_sha256']=trace_identity(r)
        reports.append(r);entries.append(dict(role=role,result=response['report'],return_wall_sec=returned,
            physical_trace_sha256=r['physical_trace_sha256']))
    if a.operation=='qualify':
        for role in ('stale','future','source_invalid'):
            payload=json.loads(a.request.read_bytes())
            if role=='stale':payload['snapshot_stamp_sec']=a.now_sec-owner.backend.max_snapshot_age_sec-1.
            elif role=='future':payload['snapshot_stamp_sec']=a.now_sec+1.
            else:payload['candidate_source']='unsupported_simulation_source'
            response=owner.evaluate(payload,now_sec=a.now_sec,timeout_sec=a.timeout_sec,output=root/role)
            r=json.loads(checked_path(response['report']).read_bytes())
            if response['phase_ok'] or r['prediction_mj_step_calls']!=0:raise ValueError('invalid protocol input reached physics')
            probes.append(dict(role=role,result=response['report']))
    checks=qualification_checks(reports) if a.operation=='qualify' else dict(qualified=False,diagnostic_only=True)
    write_new(root/'qualification.json',dict(kind='simulation_closure_phase_qualification',binding=owner.binding,
        cases=entries,protocol_negatives=probes,hardware_qualified=False,full_task_success=None,**checks))
    print(json.dumps(dict(cases=len(cases),**checks)))


if __name__=='__main__':main()
