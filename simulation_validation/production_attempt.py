"""Run the unchanged production attempt entry on the isolated transport.

The source runner owns preview validation, the one promotion request, current
plan verification and task submission. This adapter only supplies process-local
node initialization and observes byte-serialized service calls and responses.
"""
import hashlib
import io
import json
from pathlib import Path
import time
import traceback

from .evidence import reference, write_new
from .replay import original_module


SOURCE = Path('src/alicia_grasp_modes/scripts/mode_aware_grasp_runner.py')
OWNER = '/mode_aware_grasp_runner'


def observed_preview_wait(original, runner, bus, observe):
    """Record why the unchanged wait returned; never renew its deadline."""
    def wait(timeout_sec):
        began = time.monotonic_ns()
        source_before = bus.now_ns
        response = None
        raised = None
        try:
            response = original(timeout_sec)
            return response
        except BaseException as exc:
            raised = type(exc).__name__
            raise
        finally:
            elapsed_ns = time.monotonic_ns() - began
            terminal = getattr(runner, 'terminal_reason', '')
            changed = bool(getattr(runner, 'selection_changed', False))
            if raised:
                outcome = 'original_wait_raised'
            elif response is not None:
                outcome = 'preview_received'
            elif bus.stop_requested:
                outcome = 'experiment_stopped'
            elif changed:
                outcome = 'selection_changed'
            elif terminal:
                outcome = 'original_terminal'
            elif elapsed_ns / 1e9 >= timeout_sec:
                outcome = 'preview_wait_timeout'
            else:
                outcome = 'unclassified_early_return'
            observe(dict(kind='preview_wait_returned', outcome=outcome,
                requested_timeout_sec=timeout_sec, elapsed_wall_sec=elapsed_ns / 1e9,
                source_before_ns=source_before, source_after_ns=bus.now_ns,
                terminal_reason=terminal, selection_changed=changed,
                original_exception_type=raised, original_wait_called_once=True,
                deadline_or_inputs_modified=False))
    return wait


def wire_reference(message):
    stream = io.BytesIO()
    message.serialize(stream)
    raw = stream.getvalue()
    return dict(type=message._type, md5sum=message._md5sum,
                sha256=hashlib.sha256(raw).hexdigest(), bytes_hex=raw.hex())


class RunnerRosTransport:
    def __init__(self, bus, observe):
        self.bus, self.observe = bus, observe

    def __getattr__(self, name):
        return getattr(self.bus.rospy, name)

    def init_node(self, name, anonymous=False, **kwargs):
        if (name != 'mode_aware_grasp_runner' or anonymous is not True or kwargs
                or self.bus.rospy.get_name() != OWNER):
            raise ValueError('unexpected isolated runner initialization')
        self.observe(dict(kind='node_initialization', name=name, anonymous=anonymous,
                          process_local=True, network_connected=False))

    def ServiceProxy(self, name, service_type, *args, **kwargs):
        proxy = self.bus.service_proxy(name, service_type, *args, **kwargs)

        def call(*values, **fields):
            request_type = service_type._request_class
            request = (values[0] if len(values) == 1 and isinstance(values[0], request_type)
                       else request_type(*values, **fields))
            row = dict(kind='service_call', service=name, request=wire_reference(request),
                       source_stamp_ns=self.bus.now_ns, started_monotonic_ns=time.monotonic_ns())
            if name == '/grasp/start':
                row.update(plan_id=request.plan_id, execute=request.execute)
            self.observe(row)
            try:
                # The real registered callback and all of its original gates run.
                response = proxy(request)
                result = dict(kind='service_response', service=name,
                              response=wire_reference(response),
                              source_stamp_ns=self.bus.now_ns,
                              wall_sec=(time.monotonic_ns()-row['started_monotonic_ns'])/1e9)
                if name == '/grasp/start':
                    result.update(plan_id=request.plan_id, success=response.success,
                                  message=response.message)
                self.observe(result)
                return response
            except BaseException as exc:
                self.observe(dict(kind='service_exception', service=name,
                                  error=repr(exc), source_stamp_ns=self.bus.now_ns))
                raise

        call.wait_for_service = proxy.wait_for_service
        call.close = proxy.close
        return call

    def Subscriber(self, name, message_type, callback, *args, **kwargs):
        if name != '/grasp_6d/preview_plan_enriched':
            return self.bus.rospy.Subscriber(name, message_type, callback, *args, **kwargs)

        def receive(message):
            runner = getattr(callback, '__self__', None)
            row = dict(kind='preview_received', topic=name, message=wire_reference(message),
                source_stamp_ns=self.bus.now_ns, header_stamp_ns=message.header.stamp.to_nsec(),
                minimum_stamp_ns=getattr(runner, 'minimum_stamp_ns', None),
                plan_validity_sec=getattr(runner, 'plan_validity_sec', None),
                terminal_before=getattr(runner, 'terminal_reason', None))
            try:
                return callback(message)
            finally:
                row.update(source_after_callback_ns=self.bus.now_ns,
                    terminal_after=getattr(runner, 'terminal_reason', None),
                    callback_inputs_modified=False)
                self.observe(row)

        return self.bus.rospy.Subscriber(name, message_type, receive, *args, **kwargs)


class ProductionAttempt:
    def __init__(self, bus, output, on_start, on_response):
        self.bus, self.output = bus, Path(output)
        self.output.mkdir()
        self.on_start, self.on_response = on_start, on_response
        self.events = (self.output/'events.jsonl').open('x', buffering=1)
        self.thread = None
        self.finished = False
        self.returncode = None
        self.error = None
        self.runner = None
        self.preview_wait = None
        self.terminal_reason = ''
        self.module = original_module('_simulation_original_attempt_runner', SOURCE)
        self.original_rospy = self.module.rospy
        self.module.rospy = RunnerRosTransport(bus, self.observe)
        bus.bind_module_clocks()
        write_new(self.output/'configuration.json', dict(schema=1, source=reference(SOURCE),
            base_source=reference(Path(self.module.original.__file__)),
            entry='ModeAwareGraspRunner.run', implementation_replaced=False,
            transport_changes=['process-local init_node', 'service request/response observation'],
            diagnostic_observation='original preview wait timing and return fields only; no deadline change',
            preview_promoted_by_adapter=False, safety_gate_overrides={}, hardware_connected=False))

    def observe(self, row):
        self.events.write(json.dumps(row, ensure_ascii=False, allow_nan=False)+'\n')
        if row.get('service') == '/grasp/start':
            if row['kind'] == 'service_call':
                self.on_start(row['plan_id'])
            elif row['kind'] == 'service_response':
                self.on_response({k: row[k] for k in ('plan_id', 'success', 'message')})

    def observe_wait(self, row):
        self.preview_wait = dict(row)
        self.observe(row)

    def stop_reason(self):
        """Separate evidenced source refusals/timeouts from unknown exits."""
        if not self.error and self.returncode == 3:
            if (self.preview_wait or {}).get('outcome') == 'preview_wait_timeout':
                return 'ORIGINAL_PREVIEW_WAIT_TIMEOUT'
            if self.terminal_reason:
                return 'ORIGINAL_PLANNING_RETURNED_WITHOUT_EXECUTABLE_PLAN:' + self.terminal_reason
        reason = (self.error or {}).get('message') or str(self.returncode)
        return 'ORIGINAL_ATTEMPT_RETURNED:' + reason

    def start(self):
        if self.thread is not None:
            raise RuntimeError('original attempt is single use')

        def run():
            began = time.monotonic()
            try:
                with self.bus.node(OWNER):
                    selection = self.bus.rospy.get_param('/grasp_mode/selection')
                    self.runner = self.module.ModeAwareGraspRunner(
                        expected_mode='unknown', expected_strategy='observe_return',
                        expected_selection=selection)
                    self.runner.wait_for_preview = observed_preview_wait(
                        self.runner.wait_for_preview, self.runner, self.bus, self.observe_wait)
                    self.returncode = self.runner.run()
            except BaseException as exc:
                self.error = dict(type=type(exc).__name__, message=str(exc), traceback=traceback.format_exc())
            finally:
                self.terminal_reason = getattr(self.runner, 'terminal_reason', '')
                write_new(self.output/'results.json', dict(schema=1, returncode=self.returncode,
                    error=self.error, wall_sec=time.monotonic()-began,
                    experiment_stopped=self.bus.stop_requested,
                    execution_inflight=bool(self.runner and self.runner.execution_inflight),
                    terminal_reason=self.terminal_reason, preview_wait=self.preview_wait,
                    stop_reason=self.stop_reason(),
                    source=reference(SOURCE), hardware_connected=False,
                    success=None, full_task_acceptance_inferred=False))
                self.finished = True

        self.thread = self.bus.launch('original-attempt-runner', run)

    def close(self):
        if self.thread is not None and self.thread.is_alive():
            if self.runner is not None:
                with self.runner.condition:
                    self.runner.condition.notify_all()
            self.thread.join(2.)
        # A remaining source worker must keep the isolated boundary until exit.
        if self.thread is None or not self.thread.is_alive():
            self.module.rospy = self.original_rospy
            self.events.close()
