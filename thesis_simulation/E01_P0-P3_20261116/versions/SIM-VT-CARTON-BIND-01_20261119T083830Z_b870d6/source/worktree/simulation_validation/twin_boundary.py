"""Preserve the mandatory twin gate at an explicit, qualified local boundary.

Default construction remains unavailable. A separately qualified A evaluator
may replace transport, while the original production response validator and
policy remain unchanged. Never use the qpos-prescribing legacy backend.
"""
import json
import math
from pathlib import Path
import threading
import time

from .evidence import checked_path, reference, write_new
from .isolation import WORKSPACE


class IsolatedTwinBoundary:
    def __init__(self, output, bus, rejections, *, evaluator=None, process_isolation=False,
                 closure_phase=False):
        from alicia_flexible_grasp.vision.mujoco_digital_twin_client import MujocoDigitalTwinClient
        self.output = Path(output)
        self.output.mkdir()
        self.lock = threading.Lock()
        self.count = 0
        self.owner = MujocoDigitalTwinClient
        self.original = self.owner._request_json
        self.bus = bus
        self.rejections = rejections
        self.evaluator = evaluator
        self.available = False
        self.worker = None
        self.closure_phase=closure_phase
        self.phase_responses={}
        if type(closure_phase) is not bool:raise TypeError('explicit phase selection required')
        if evaluator is not None:
            from .a_twin_evaluator import ADynamicTwinEvaluator
            if not isinstance(evaluator, ADynamicTwinEvaluator):
                raise TypeError('only the isolated A dynamic evaluator is supported')
            self.available = bool(evaluator.qualified_for_gate and evaluator.qualification_ref)
            if closure_phase:
                from .closure_phase import evaluator_class
                if not isinstance(evaluator,evaluator_class()):
                    raise TypeError('explicit simulation closure evaluator required')
                self.available=bool(evaluator.phase_qualified and evaluator.phase_qualification_ref)
        if closure_phase and not self.available:
            raise ValueError('separate closure phase requires completed physical qualification')
        if process_isolation and self.available:
            from .prediction_process import PredictionProcess
            self.worker=PredictionProcess(evaluator,self.output/'worker')
        task_clock=getattr(bus,'task_clock',None) if closure_phase else None
        if task_clock is not None and self.worker is None:
            raise ValueError('physical application deadline requires the isolated prediction process')
        write_new(self.output/'configuration.json', dict(schema=1,
            client_source=reference(WORKSPACE/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/mujoco_digital_twin_client.py'),
            legacy_backend_source=reference(WORKSPACE/'tools/mujoco_digital_twin_server.py'),
            hardware_connected=False, network_connections=0,
            legacy_backend_executed=False, fabricated_response=False,
            blocker=None if self.available else 'A_DYNAMIC_TWIN_GATE_UNIMPLEMENTED',
            reasons=['Legacy closure/lift backend prescribes qpos during stepping.',
                     'Legacy gap mapping differs from confirmed A direct finger displacement.',
                     'Only a separate hash-bound real-prediction qualification can enable this boundary.'],
            evaluator=evaluator.configuration() if evaluator is not None else None,
            qualified_local_evaluator_available=self.available,
            separate_closure_phase=closure_phase,
            original_full_protocol_qualification=bool(self.available and not closure_phase),
            dedicated_prediction_process=self.worker is not None,
            application_deadline_clock='actual_parent_physics' if task_clock else 'host_monotonic',
            independent_resource_watchdog_sec=120. if task_clock else None,
            gate_disabled=False))
        boundary = self
        def local_request(client, path, payload):
            began=time.monotonic()
            source_began=task_clock.now_ns() if task_clock else None
            # JSON boundary preserves the actual payload and timestamps, just
            # as the HTTP client would serialize them, without opening sockets.
            raw = json.dumps(payload, allow_nan=False).encode('utf-8')
            with boundary.lock:
                boundary.count += 1
                index = boundary.count
                file = boundary.output/('request_%03d.json' % index)
                with file.open('xb') as stream:
                    stream.write(raw)
                record = dict(schema=1, boundary=('A_DYNAMIC_TWIN_EVALUATION' if boundary.available else
                              'A_DYNAMIC_TWIN_GATE_UNIMPLEMENTED'),
                    path=path, payload=reference(file), source_stamp_ns=bus.now_ns,
                    requested_timeout_sec=float(client.timeout_sec),
                    application_deadline_clock='actual_parent_physics' if task_clock else 'host_monotonic',
                    original_server_url=client.server_url, network_attempted=False,
                    physical_simulation_performed=False, success=None)
            if not boundary.available:
                write_new(boundary.output/('receipt_%03d.json' % index), record)
                rejections.append(record)
                raise RuntimeError('ISOLATED_A_DYNAMIC_TWIN_GATE_UNIMPLEMENTED: '
                    'mandatory gate preserved; no qualified A dynamics evaluator')
            try:
                if path != '/simulate_grasp':
                    raise RuntimeError('ISOLATED_A_DYNAMIC_TWIN_UNSUPPORTED_PATH: '+str(path))
                budget=float(client.timeout_sec)
                if not math.isfinite(budget) or not 0.<budget<=120.:
                    raise ValueError('finite bounded client timeout required')
                # Re-read acceptance before every request. A changed proof or
                # source binding must not inherit prior gate availability.
                qualification=(evaluator.phase_qualification_ref if closure_phase else evaluator.qualification_ref)
                validate=(evaluator.validate_phase_qualification if closure_phase else evaluator._validate_qualification)
                proof=json.loads(checked_path(qualification).read_bytes())
                if not validate(proof):
                    raise RuntimeError('ISOLATED_A_DYNAMIC_TWIN_QUALIFICATION_CHANGED')
                elapsed=time.monotonic()-began
                elapsed_budget=(task_clock.now_ns()-source_began)/1e9 if task_clock else elapsed
                remaining=budget-elapsed_budget
                record.update(qualification_validation_wall_sec=elapsed,remaining_evaluation_budget_sec=remaining)
                record['qualification_validation_budget_sec']=elapsed_budget
                if closure_phase:
                    # Reserve transport/report time inside the same deadline.
                    # A late reply is still rejected by the unchanged final check.
                    record['reply_reserve_sec']=.5
                    remaining-=record['reply_reserve_sec']
                    record['physical_evaluation_budget_sec']=remaining
                if remaining<=0.:
                    raise TimeoutError('A prediction qualification exhausted the original client timeout')
                prediction_owner=boundary.worker or evaluator
                deadline_args={}
                if task_clock:
                    from .prediction_clock import RESOURCE_LIMIT_SEC
                    record.update(independent_resource_watchdog_sec=RESOURCE_LIMIT_SEC,
                                  application_source_start_ns=source_began)
                    deadline_args=dict(task_clock=task_clock,
                        resource_deadline_ns=round((began+RESOURCE_LIMIT_SEC-.5)*1e9),
                        source_deadline_ns=source_began+round((budget-.5)*1e9))
                response=prediction_owner.evaluate(json.loads(raw),now_sec=record['source_stamp_ns']/1e9,
                    timeout_sec=remaining,output=boundary.output/('prediction_%03d'%index),
                    cancel_requested=lambda:bool(getattr(bus,'stop_requested',False)),**deadline_args)
                # Strict JSON round trip is the same serialization trust
                # boundary as HTTP, without opening a socket.
                response=json.loads(json.dumps(response,allow_nan=False))
                result_file=boundary.output/('response_%03d.json'%index)
                write_new(result_file,response)
                prediction=response.get('physics' if closure_phase else 'a_prediction',{})
                record.update(response=reference(result_file),
                    prediction_mj_step_calls=prediction.get('prediction_mj_step_calls',0),
                    physical_simulation_performed=prediction.get('prediction_mj_step_calls',0)>0,
                    prediction_simulation_ok=response.get('simulation_ok'),
                    full_task_success=None,original_production_gate_validation_required=not closure_phase,
                    separate_simulation_phase_validation_required=closure_phase)
                if task_clock:
                    from .prediction_clock import validate_receipt
                    elapsed_budget=(task_clock.now_ns()-source_began)/1e9
                    record.update(application_elapsed_source_sec=elapsed_budget,
                        application_source_end_ns=task_clock.now_ns(),
                        response_within_client_deadline=elapsed_budget<budget,
                        response_within_resource_watchdog=time.monotonic()-began<RESOURCE_LIMIT_SEC)
                    if response.get('phase_ok'):
                        validate_receipt(response['application_deadline_evidence'],
                            plan_id=response.get('plan_id'),timeout_sec=response['timeout_sec'],wall_sec=response['wall_sec'])
                    if not record['response_within_resource_watchdog']:
                        raise TimeoutError('A prediction response exceeded the independent real resource watchdog')
                else:
                    record['response_within_client_deadline']=time.monotonic()-began<=budget
                if not record['response_within_client_deadline']:
                    raise TimeoutError('A prediction response exceeded the original client timeout')
                if closure_phase:
                    self.phase_responses[response.get('plan_id')]=json.dumps(response,sort_keys=True,allow_nan=False)
                return response
            except Exception as exc:
                record.update(error=dict(type=type(exc).__name__,message=str(exc)))
                rejections.append(record)
                raise
            finally:
                record['total_boundary_wall_sec']=time.monotonic()-began
                write_new(boundary.output/('receipt_%03d.json'%index),record)
        self.owner._request_json = local_request

    def close(self, *, restore=True):
        if self.worker:self.worker.close()
        if restore:
            self.owner._request_json = self.original
