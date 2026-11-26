"""Seal the R1025 startup interruption, preserving missing original results.

Run only after the exact task unit has stopped. This reviewer never resumes
physics or supplies a missing worker/graph summary. Its only service mutation
is closing the exact owned R1023/R1024 data activation in finally.
"""
import datetime
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, write_new
from simulation_validation.gpu_session_service import BROKER, DISPATCH, unit_info
from simulation_validation.isolation import _storage

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
TASK_UNIT = 'simulation-gpu-render-task-r1025.service'
RENDER_UNIT = 'simulation-render-data-r1024.service'
DISPLAY_UNIT = 'simulation-resident-display-r1017.service'
P = C/'link_r1023/experiments/gpu_render_task_r1025/physics'
OUT = C/'startup_interruption_review_r1025'


def inactive(info):
    return info.get('ActiveState') in ('inactive', 'failed') and info.get('MainPID') == '0'


def process_identity(pid):
    proc = Path('/proc')/str(pid)
    raw = (proc/'cmdline').read_bytes()
    argv = raw.decode().rstrip('\0').split('\0')
    started = int((proc/'stat').read_text().rsplit(')', 1)[1].split()[19])
    return argv, started, hashlib.sha256(raw).hexdigest()


def close_exact(unit, module, session):
    """Reject foreign/replaced instances even when a unit name is reused."""
    row = dict(unit=unit, before=unit_info(unit), attempted=False)
    try:
        before = row['before']
        if before.get('ActiveState') not in ('active', 'activating', 'deactivating'):
            row['after'] = unit_info(unit)
            return row
        command = before.get('ExecStart', '')
        if module not in command or str(session) not in command:
            raise ValueError('unit ExecStart does not identify this exact activation')
        pid = int(before.get('MainPID', '0'))
        if pid <= 0:
            raise ValueError('active owned unit has no verifiable PID')
        argv, started, digest = process_identity(pid)
        index = argv.index('-m')
        if (argv[index+1:index+3] != [module, 'run']
                or argv[argv.index('--session')+1] != str(session)):
            raise ValueError('live argv differs from the expected module/session')
        again = unit_info(unit)
        if again.get('MainPID') != str(pid) or process_identity(pid) != (argv, started, digest):
            raise ValueError('owned process identity changed before stop')
        row.update(attempted=True, owner=dict(pid=pid, start_ticks=started, argv_sha256=digest))
        stopped = subprocess.run(['systemctl', '--user', 'stop', unit],
            capture_output=True, text=True, timeout=20)
        row.update(returncode=stopped.returncode, stdout=stopped.stdout, stderr=stopped.stderr)
        if stopped.returncode:
            row['error'] = 'owned service stop returned nonzero'
    except (OSError, ValueError, IndexError, subprocess.SubprocessError) as exc:
        row['error'] = type(exc).__name__+': '+str(exc)
    row['after'] = unit_info(unit)
    return row


def main():
    task = unit_info(TASK_UNIT)
    if not inactive(task):
        raise RuntimeError('review requires R1025 task inactive with MainPID=0; no service stopped')
    storage, binding = _storage(OUT, 'ssd')
    OUT.mkdir()
    (OUT/'snapshots').mkdir()
    result = dict(schema=1, at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        classification='startup_interrupted_incomplete_original_results',
        review_scope='R1025 initial RGB-D capture only; no full-chain acceptance attempted',
        task_unit=task, task_output=str(P), missing=[], parse_errors=[], snapshots={},
        simulation_phase_success=False, full_task_passed=False,
        full_autonomous_grasp_success=None, original_production_success_claimed=False,
        hardware_acceptance=False, real_time_performance_accepted=False,
        root_cause_confirmed=False, original_algorithm_grasp_failure_claimed=False,
        physical_steps=None, physical_steps_basis='not yet established from records',
        lift_tested=False, lift_success=None, storage_binding=binding)
    parsed = {}

    def capture(relative, *, parse=False):
        source = P/relative
        if not source.is_file():
            result['missing'].append(relative)
            return None
        raw = source.read_bytes()
        target = OUT/'snapshots'/relative.replace('/', '__')
        with target.open('xb') as stream:
            stream.write(raw)
        assert target.read_bytes() == raw
        result['snapshots'][relative] = dict(original_path=str(source),
            captured_bytes=len(raw), captured_sha256=hashlib.sha256(raw).hexdigest(),
            snapshot=reference(target), original_modified=False)
        if parse:
            try:
                value = json.loads(raw)
                parsed[relative] = value
                return value
            except (ValueError, UnicodeDecodeError) as exc:
                result['parse_errors'].append(dict(path=relative, error=repr(exc)))
                return None
        return raw

    display_before = unit_info(DISPLAY_UNIT)
    try:
        for relative in ('worker_results.json', 'isolation_result.json', 'command.json',
                'configuration_criteria.json', 'latest.json', 'progress.json',
                'stepping_finished.json', 'round_00/results.json',
                'round_00/closure_measurement.json',
                'production_graph/results.json', 'production_graph_process/parent_results.json',
                'sensor_process/parent_results.json', 'sensor_process/child_results.json',
                'sensor_process/configuration.json', 'render_channel/results.json'):
            capture(relative, parse=True)
        stdout = capture('stdout.log') or b''
        capture('sensor_process/stderr.log')
        for relative in ('render_channel/000000/request.json',
                'render_channel/000000/cancelled.json', 'render_channel/000000/failure.json',
                'render_channel/000001/request.json', 'render_channel/000001/cancelled.json',
                'render_channel/000001/failure.json'):
            capture(relative, parse=True)
        for relative in ('round_00/trajectory.jsonl', 'production_graph/virtual_execution/events.jsonl'):
            file = P/relative
            result.setdefault('stage_artifacts', {})[relative] = dict(
                exists=file.is_file(), bytes=file.stat().st_size if file.is_file() else None)

        iso = parsed.get('isolation_result.json')
        result['isolation_passed'] = bool(isinstance(iso, dict) and iso.get('passed') is True
            and iso.get('returncode') == 0 and not iso.get('source_changed')
            and not iso.get('import_violations') and not iso.get('boundary_attempts')
            and iso.get('sandbox') and iso.get('seccomp')
            and isinstance(iso.get('imported_source_audits'), int)
            and iso['imported_source_audits'] > 0)
        result['isolation_report'] = iso
        result['worker_summary_missing'] = 'worker_results.json' not in parsed
        result['graph_summary_missing'] = 'production_graph/results.json' not in parsed
        result['graph_created'] = (P/'production_graph').exists() or (P/'production_graph_process').exists()
        text = stdout.decode(errors='replace')
        result['parent_observed_exceptions'] = re.findall(
            r'^([A-Za-z_][A-Za-z0-9_.]*(?:Error|Exception)):\s*(.*)$', text, re.MULTILINE)
        child = parsed.get('sensor_process/child_results.json')
        child_failure = child.get('failure') if isinstance(child, dict) else None
        result['sensor_child_failure'] = child_failure
        result['failure_boundary_chain'] = dict(
            child_capture_failure=child_failure,
            parent_update_failure=(result['parent_observed_exceptions'][-1]
                if result['parent_observed_exceptions'] else None),
            interpretation='preserve both boundaries; timeout causality/order requires timestamps and broker evidence')
        if (isinstance(child_failure, dict)
                and child_failure.get('message') == 'Windows RGB-D original request deadline elapsed'):
            result['classification'] = 'startup_interrupted_remote_rgbd_capture_deadline_with_parent_pipe_timeout'

        counters = []
        for name, key in (('latest.json', 'real_mj_step_calls'), ('progress.json', 'real_steps'),
                          ('stepping_finished.json', 'real_steps'), ('worker_results.json', 'total_physical_steps')):
            record = parsed.get(name)
            if isinstance(record, dict) and type(record.get(key)) is int:
                counters.append(dict(path=name, key=key, value=record[key]))
        result['physical_step_counters'] = counters
        if counters:
            result['physical_steps'] = max(r['value'] for r in counters)
            result['physical_steps_basis'] = 'maximum explicit physical-owner counter in captured original records'
        elif ("initial=telemetry(capture(0,0,'initialized','between_live_cycles',0))" in text
                and not result['graph_created']
                and not any(r['exists'] for r in result['stage_artifacts'].values())):
            result['physical_steps'] = 0
            result['physical_steps_basis'] = ('original traceback is in initial capture before graph/step loop; '
                'no graph or trajectory/action artifact exists; no missing summary is fabricated')
        command = parsed.get('command.json')
        manifest = Path(command['manifest']) if isinstance(command, dict) and isinstance(command.get('manifest'), str) else None
        result['source_manifest'] = reference(manifest) if manifest and manifest.is_file() else None
        result['accepted_runtime_phases'] = []
        result['actual_task_motion_started'] = False if result['physical_steps'] == 0 else None
        result['supplemental_motion_started'] = False if result['physical_steps'] == 0 else None
        result['closure_completed'] = False
        result['incomplete_stage'] = 'initial sensor capture; complete-chain stages unexecuted'
        # This specialized startup reviewer is fail-closed, even if a future
        # unexpected positive artifact appears. A full-chain reviewer must
        # independently check actual motion, same-plan fresh views and closure.
        result['simulation_phase_success'] = False
        result['full_task_passed'] = False
    except Exception as exc:
        result['review_error'] = dict(type=type(exc).__name__, message=str(exc))
        result['classification'] = 'startup_interruption_review_incomplete'
    finally:
        actions = [close_exact(RENDER_UNIT, 'simulation_validation.render_broker', C/'render_task_r1024/session.json')]
        for unit, module in ((DISPATCH, 'simulation_validation.gpu_registration_dispatch'),
                             (BROKER, 'simulation_validation.gpu_broker')):
            actions.append(close_exact(unit, module, C/'link_r1023/session.json'))
        result['cleanup'] = actions
        result['cleanup_complete'] = all(not r.get('error') and inactive(r['after']) for r in actions)
        result['display_before'] = display_before
        result['display_after'] = unit_info(DISPLAY_UNIT)
        result['resident_display_untouched'] = True
        result['load_unit_observation_only'] = unit_info('simulation-load-r1026.service')
        result['missing_original_results_fabricated'] = False
        write_new(OUT/'results.json', result)
        (OUT/'reviewer.py').write_bytes(Path(__file__).read_bytes())
        storage.validate(OUT, expected=binding)
    print(json.dumps(dict(output=str(OUT), classification=result['classification'],
        physical_steps=result['physical_steps'], isolation_passed=result.get('isolation_passed', False),
        simulation_phase_success=False, cleanup_complete=result['cleanup_complete']), ensure_ascii=False))
    return 0 if result['cleanup_complete'] and not result.get('review_error') else 2


if __name__ == '__main__':
    raise SystemExit(main())
