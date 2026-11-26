"""Post-failure evidence for the exact owned graph child; no motion recovery."""
import faulthandler
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from .evidence import reference, write_new


def install_stack_capture(output):
    output = Path(output)
    path = output/'timeout_threads.txt'
    stream = path.open('xb', buffering=0)
    current_path = output/'timeout_signal_thread.txt'
    current = current_path.open('xb', buffering=0)
    faulthandler.register(signal.SIGUSR1, file=current, all_threads=False, chain=False)
    faulthandler.register(signal.SIGUSR2, file=stream, all_threads=True, chain=False)
    write_new(output/'stack_capture_ready.json', dict(pid=os.getpid(), signal=int(signal.SIGUSR2),
        current_signal=int(signal.SIGUSR1), current_stack_path=str(current_path),
        stack_path=str(path), capture_only=True, hardware_connected=False))
    return stream, current


def close_stack_capture(streams):
    faulthandler.unregister(signal.SIGUSR1)
    faulthandler.unregister(signal.SIGUSR2)
    for stream in streams:stream.close()


def capture_timeout(output, process, *, operation, index, fields, raw, timeout_sec):
    """Called only after the original watchdog expires. Never throws recovery.

    No additional pipe request is sent, and the caller remains failed. At most
    250 ms is allowed to capture diagnostic bytes before normal owned teardown.
    """
    result = dict(operation=operation, index=index, original_timeout_sec=timeout_sec,
        failure='TASK_GRAPH_PIPE_TIMEOUT: '+operation, signal_sent=False,
        stack_captured=False, extra_command_sent=False, physics_advanced=False,
        all_thread_coverage_complete_claimed=False, stack_stable_before_teardown=False,
        diagnostic_errors=[])
    began = time.perf_counter_ns()
    try:
        output = Path(output)
        if type(process) is not subprocess.Popen:
            raise ValueError('stack signal requires exact owned Popen child')
        prefix = 'timeout_%06d' % index
        raw_record = None
        if raw:
            raw_path = output/(prefix+'.payload.bin')
            with raw_path.open('xb') as stream:
                stream.write(raw)
            raw_record = reference(raw_path)
        write_new(output/(prefix+'.request.json'), dict(operation=operation, index=index,
            fields=fields, payload_bytes=len(raw), payload_sha256=hashlib.sha256(raw).hexdigest(),
            raw_payload=raw_record, source_header_or_input_edited=False,
            original_timeout_sec=timeout_sec))
        ready = output/'stack_capture_ready.json'
        if ready.is_file() and process.poll() is None:
            bound = json.loads(ready.read_bytes())
            stack = output/'timeout_threads.txt'
            current = output/'timeout_signal_thread.txt'
            if (bound['pid'] != process.pid or bound['signal'] != int(signal.SIGUSR2)
                    or bound['stack_path'] != str(stack)
                    or bound['current_signal'] != int(signal.SIGUSR1)
                    or bound['current_stack_path'] != str(current)):
                raise ValueError('owned graph stack signal binding changed')
            deadline = time.perf_counter_ns()+250_000_000
            process.send_signal(signal.SIGUSR1); result['signal_sent'] = True
            # Avoid nesting two faulthandler callbacks. The small current-
            # thread file must settle before requesting the bulk dump.
            prior_size = -1; current_changed = time.perf_counter_ns()
            while time.perf_counter_ns() < deadline:
                size = current.stat().st_size if current.is_file() else 0
                now = time.perf_counter_ns()
                if size != prior_size:
                    prior_size = size; current_changed = now
                if size and now-current_changed >= 20_000_000:
                    break
                if process.poll() is not None:
                    break
                time.sleep(.005)
            if process.poll() is None and time.perf_counter_ns() < deadline:
                process.send_signal(signal.SIGUSR2); result['bulk_signal_sent'] = True
            previous = None; changed_at = time.perf_counter_ns()
            while time.perf_counter_ns() < deadline:
                sizes = tuple(p.stat().st_size if p.is_file() else 0 for p in (current,stack))
                now = time.perf_counter_ns()
                if sizes != previous:
                    changed_at = now; previous = sizes
                if all(sizes) and now-changed_at >= 20_000_000:
                    result['stack_stable_before_teardown'] = True
                    break
                if process.poll() is not None:
                    break
                time.sleep(.005)
            result['stack_captured'] = stack.is_file() and stack.stat().st_size > 0
            result['signal_thread_captured'] = current.is_file() and current.stat().st_size > 0
            # Runtime stack limits can truncate all_threads output. Keep the
            # signal-receiving thread separately and make no coverage claim.
            result['stack_path'] = str(stack)
            result['signal_thread_path'] = str(current)
        else:
            result['signal_skipped'] = 'registered owned live child unavailable'
    except Exception as exc:
        result['diagnostic_errors'].append(dict(type=type(exc).__name__, message=str(exc)))
    result['diagnostic_wall_sec'] = (time.perf_counter_ns()-began)/1e9
    try:
        write_new(Path(output)/('timeout_%06d.capture.json' % index), result)
    except Exception as exc:
        result['diagnostic_errors'].append(dict(type=type(exc).__name__, message=str(exc)))
    return result


def sealed_graph_result(graph, output):
    """Keep an incomplete child explicit while allowing world results to save."""
    output = Path(output)
    child = output/'production_graph/results.json'
    parent = output/'production_graph_process/parent_results.json'
    failure = getattr(graph, 'failure', None)
    fields = dict(production_graph=reference(child) if child.is_file() else None,
                  original_task_result=graph.start_response)
    if failure or not child.is_file():
        fields['production_graph_failure'] = dict(
            first_failure=failure, child_summary_missing=not child.is_file(),
            parent_result=reference(parent) if parent.is_file() else None,
            original_task_success_claimed=False, world_summary_is_partial=True)
        return fields, 2
    return fields, 0
