"""Verify completed child evidence for R1640, without executing the replay.

This verifier is read-only, writes its result to stdout, and makes no claim
about the interrupted launcher's status. Redirect only to a fresh output.
"""
from datetime import datetime, timezone
from hashlib import sha256
import json
from pathlib import Path
import shlex
import sys

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
O = C / 'prediction_sampler_clock_r1640'
R = O / 'run'
W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
D = W / '.runtime/simulation_resume_r1017/staging_resume_r1618/prediction_sampler_clock'
PINS = {
    'resources.txt': '0fd49f5c5928bddd102b5ff5f22617db64ed69cfc8b255bd9ffb0b079f713487',
    'command.json': '8f9416779e48817a7db88b9ceb9745ffc3ef2e3c252d0ef30179767e6b3e4a50',
    'imports.3.json': '0b519acf7ea1a295ab085697b0804191dec18b7cbb26509e6c2434465f309085',
    'seccomp.json': '030cb4b85f79882b08bc337ef9f9d2cdf2fc5920c4d5b3c74bd583743a079a3d',
    'sandbox.jsonl': '2ad1ce34c774c7fb070ddfff0398b0d51842f6a46161b62e6c2fc694ec397783',
    'input_events.3.jsonl': '23299ebb4a305ff137935a060715ebf28546d9918428035190647bc6e1137895',
    'source_events.3.jsonl': 'b75ad96581173622aae39ab21b8114a60c9b8f10e838547940afbaea273bfd30',
    'bootstrap_manifest.json': '93f1f326835e2088b44c789dcd87c2ddb4b85892ae767151022c54cd6de84b91',
    'storage_alias.json': '9e1301560c9627d568c1f650eab8d133078687d9817b0e41ccb308b657478b6f',
}
PAUSE_SHA = 'e24d6ad948dff59f597bd7b2a5a30b9ac0a429dadab91f8338870697d759c979'
CASE_IDS = ['wall_fast', 'prediction_fast', 'wall_slow', 'prediction_slow',
            'moving_negative', 'outer_watchdog_negative']


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def digest(path):
    h = sha256()
    with path.open('rb') as stream:
        while True:
            block = stream.read(1024**2)
            if not block:
                return h.hexdigest()
            h.update(block)


def check_ref(ref):
    path = Path(ref['path'])
    require(path.is_absolute() and path.resolve(strict=True) == path, f'noncanonical path {path}')
    require(digest(path) == ref['sha256'], f'frozen digest mismatch {path}')
    return path


def data(ref):
    return json.loads(check_ref(ref).read_bytes())


def ref(path, sha):
    return dict(path=str(path), sha256=sha)


def run():
    pause_ref = ref(C / 'pause_r1641/LATEST_DIAGNOSTICS.json', PAUSE_SHA)
    pause = data(pause_ref)
    require(pause['sampler_outer_audit_interrupted'] and not pause['sampler_sealed_pass'],
            'unexpected original pause status')
    for field, expected_path in (('sampler_outer_record', O / 'results.json'),
                                 ('sampler_child_result', R / 'comparison.json')):
        require(pause[field]['path'] == str(expected_path), f'{field} belongs to another job')
    result, comparison = (data(pause[field]) for field in ('sampler_outer_record', 'sampler_child_result'))
    require(result['passed'] is False and not (R / 'isolation_result.json').exists(),
            'original outer audit changed')
    artifacts = {name: ref(R / name, sha) for name, sha in PINS.items()}
    for entry in artifacts.values():
        check_ref(entry)
    cmd = data(artifacts['command.json'])
    cfg_ref = result['criteria']
    cfg = data(cfg_ref)
    argv = cmd['command']
    target = [str(D / 'replay_sampler_clock.py'), str(O / 'criteria.json'), cfg_ref['sha256']]
    bootstrap = str(W / 'simulation_validation/child_bootstrap.py')
    require(cmd['output'] == str(R) and cmd['manifest'] == str(O / 'test_source_manifest.json')
            and argv[-7:] == ['/usr/bin/python3', '-B', '-s', bootstrap] + target
            and argv[:9] == ['/usr/bin/bwrap', '--die-with-parent', '--new-session', '--unshare-all',
                             '--cap-drop', 'ALL', '--ro-bind', '/', '/']
            and [argv[idx + 1:idx + 3] for idx, part in enumerate(argv) if part == '--bind']
                == [[str(R), str(R)], [str(R), '/tmp/simulation_output']]
            and all(cmd[key] is False for key in ('hardware_access', 'production_writable', 'network_permitted'))
            and cmd['timeout_sec'] == cfg['timeout_sec'] == 90, 'historical invocation disagrees')
    timing = (R / 'resources.txt').read_text().splitlines()
    require(shlex.split(timing[0].strip().split(': ', 1)[1])[0].split() == argv[-7:]
            and timing[-1].strip() == 'Exit status: 0'
            and all(f'{label}: 0' in [line.strip() for line in timing]
                    for label in ('Signals delivered', 'Socket messages sent', 'Socket messages received')),
            'timed child lacks clean exit evidence')
    space = data(artifacts['storage_alias.json'])
    require(space['physical_storage_binding'] == cmd['storage_binding'] == cfg['storage_binding']
            and space['host_path'] == str(R) and space['same_physical_output'] is True
            and space['copy_or_fallback'] is False, 'historical storage binding disagrees')
    ns = data(artifacts['sandbox.jsonl'])
    seccomp = data(artifacts['seccomp.json'])
    require(ns['private_namespace_verified'] is True and ns['allow_own_loopback'] is False
            and ns['host_net_namespace'] == cmd['host_net_namespace']
            and all(ns[f'{kind}_namespace'] != cmd[f'host_{kind}_namespace'] for kind in ('net','mnt','pid')
                    if kind != 'mnt')
            and ns['mount_namespace'] != cmd['host_mount_namespace']
            and seccomp['installed'] is True and seccomp['no_new_privs'] is True
            and seccomp['network_syscalls_permitted'] is False
            and {'socket','socketpair','connect','bind','listen','accept','sendto','sendmsg'} <= set(seccomp['denied'])
            and not any((R / name).exists() for name in ('boundary.jsonl', 'fixture_network.jsonl')),
            'private namespaces, syscall denylist or boundary audit disagree')
    manifests = [ref(O / 'test_source_manifest.json', cmd['manifest_sha256']), cfg['baseline']]
    frozen, base = [data(binding)['canonical_source_sha256'] for binding in manifests]
    require(str(D / 'prediction_feedback_candidate.py') == cfg['candidate']['path']
            and {key: frozen[key] for key in frozen.keys() - base.keys()} == {
                target[0]: 'cf3c475bc2313bcf4e3ff93745a243b1bcad8ea8cd877914f619ad892d6b1737',
                cfg['candidate']['path']: cfg['candidate']['sha256']}
            and all(frozen.get(key) == value for key, value in base.items()), 'frozen source delta disagrees')
    bootstrap_manifest = data(artifacts['bootstrap_manifest.json'])
    imported = data(artifacts['imports.3.json'])
    observed_rows = [json.loads(line) for line in (R / 'source_events.3.jsonl').read_text().splitlines()]
    observed = {row['path']: row['sha256'] for row in observed_rows}
    require(imported['pid'] == ns['pid'] == 3 and imported['complete'] is True
            and imported['violations'] == [] and observed_rows == imported['sources']
            and len(observed) == len(observed_rows) == 117, 'executed source audit incomplete')
    for row in observed_rows:
        path, sha = row['path'], row['sha256']
        category = row['category']
        require(row['pid'] == imported['pid'] and category in ('project', 'runner_bootstrap')
                and sha == row['expected_sha256']
                and (frozen if category == 'project' else bootstrap_manifest).get(path) == sha,
                f'unknown executed source {path}')
    for key, filename in [('sitecustomize.py', 'integrated_offline_guard.py'),
                          ('handoff_import_audit.py','integrated_import_audit.py')]:
        installed = str(R / 'bootstrap' / key)
        require(observed.get(installed) == frozen.get(str(W / '.runtime' / filename)) == bootstrap_manifest[installed],
                'bootstrap program differs from frozen source')
        check_ref(dict(path=installed, sha256=observed[installed]))
    gateway = str(W / 'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py')
    for path in (target[0], cfg['candidate']['path'], bootstrap, gateway,
                 str(W / 'simulation_validation/prediction_feedback.py'),
                 str(W / 'simulation_validation/a_twin_evaluator.py')):
        require(observed.get(path) == frozen.get(path) and path in observed, f'missing actual import {path}')
    inputs = [cfg_ref] + [cfg[key] for key in ('historical_accept', 'historical_expired', 'historical_sample',
                                               'parameter_record', 'saved_prediction_trace')]
    events = [json.loads(line) for line in (R / 'input_events.3.jsonl').read_text().splitlines()]
    require([event['path'] for event in events] == [entry['path'] for entry in inputs],
            'historical execution input list disagrees')
    for entry, event in zip(inputs, events):
        path = check_ref(entry)
        stat = path.stat()
        require((stat.st_size, stat.st_mtime_ns, stat.st_dev, stat.st_ino)
                == (event['size'], event['mtime_ns'], event['device'], event['inode']),
                f'input file identity differs for {path}')
    cases = comparison['cases']
    require(comparison['criteria'] == cfg_ref
            and comparison['passed'] is True and comparison['exact_original_stationary_sample_preserved'] is True
            and comparison['recorded_input_replay'] is True and comparison['synthetic_wall_context_delay'] is True
            and comparison['real_wall_injection'] is False and comparison['live_acceptance'] is False
            and comparison['physical_steps'] == comparison['commands_submitted'] == 0
            and [case['case'] for case in cases] == cfg['cases']
            and [case['case']['case'] for case in cases] == CASE_IDS, 'comparison scope disagrees')
    for row in cases:
        case, entry = row['case'], row['audit']
        model_clock = case['clock'] == 'prediction'
        require(row['passed'] is True and all(v is True for v in row['checks'].values())
                and entry['path'] == str(R / case['case'] / 'approach_stationary_sampling.json'), 'case audit disagrees')
        audit = data(entry)
        require(audit['source'] == dict(path=gateway, sha256=observed[gateway])
                and audit['original_function_code_reused'] is True
                and audit['original_stationary_guard_unchanged'] is True
                and audit['simulation_horizon_sec'] == 2.
                and audit['start_step'] == case['first_step']
                and audit['end_step'] == row['source_terminal_step'] == case['expected_terminal_step']
                and audit['passed'] is case['expected_accepted']
                and (audit['original_sampling_budget_sec'] == 2.
                     and audit['sampling_deadline_clock'] == 'actual_detached_prediction_steps'
                     and audit['independent_rollout_wall_and_cancel_checks_retained'] is True
                     if model_clock else audit['wall_budget_sec'] == 2.), 'case detailed verdict disagrees')
        if not audit['passed']:
            require(audit['error']['message'] == row['error']['cause']
                    and case['expected_error'] in row['error']['cause'], 'case failure differs')
    # Post-pause current readback, logically separate from the interrupted
    # invocation's unrecorded end-time manifest review.
    for path, sha in frozen.items():
        check_ref(dict(path=path, sha256=sha))
    for entry in [*manifests, pause_ref, pause['sampler_outer_record'],
                  pause['sampler_child_result'], *artifacts.values()]:
        check_ref(entry)
    return dict(schema=1, kind='derived_read_only_r1640_sampler_child_attestation',
                attested_utc=datetime.now(timezone.utc).isoformat(),
                verifier=ref(Path(__file__).resolve(), digest(Path(__file__))),
                at_execution=dict(timed_isolated_child_exit_status=0, child_elapsed_wall_sec=8.11,
                                  source_imports_verified=len(observed), case_count=len(cases),
                                  six_recorded_input_cases_passed=True),
                historical_pause=pause_ref, historical_outer_result=pause['sampler_outer_record'],
                historical_child_comparison=pause['sampler_child_result'],
                supplemental_launch_artifacts=artifacts, current_manifest=manifests[0],
                current_manifest_sha256_matches=len(frozen), current_frozen_input_refs=inputs,
                reconstructed_outer_exit_code=None, reconstructed_outer_elapsed_sec=None,
                interrupted_original_isolation_result_preserved=True,
                original_whole_run_sealed_pass=False, canonical_candidate_applied=False,
                live_task_pass=False, physics_steps=0, hardware_connected=False,
                historical_outputs_changed=False, reexecution_performed=False)


if __name__ == '__main__':
    try:
        print(json.dumps(run(), indent=2, ensure_ascii=False))
    except (OSError, ValueError, KeyError, IndexError) as error:
        print(str(error), file=sys.stderr)
        raise SystemExit(1)
