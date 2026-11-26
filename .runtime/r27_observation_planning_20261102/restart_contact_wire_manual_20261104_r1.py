"""Perform the authorized manual restart after exact offline evidence is ready.

Reuse the installed entry and its live acceptance. The only pre-stop device
observation is the existing idle/manual feedback monitor; no cold scan, motion,
temperature query or joint-disable command is issued by this operator.
"""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import types

W = Path(__file__).resolve().parents[2]
B = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
M = B / 'maintenance/r27_observation_planning_20261102'
R = M / 'contact_evidence_wire_manual_restart_20261104_r1'
S = B / 'ros_log/full_latest_r29_contact_wire_manual_20261104_r1'
OLD = B / 'ros_log/full_latest_r28_static_contract_manual_20261104_r1'
sys.path.insert(0, str(W / 'tools'))
from experiment_storage import select


def ref(path):
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def read(reference):
    path = Path(reference['path'])
    assert ref(path) == reference
    return json.loads(path.read_bytes())


def main():
    assert __debug__ and sys.flags.no_user_site
    storage = select('ssd')
    prepared = read(ref(R / 'offline_preparation_result.json'))
    assert prepared['passed'] and prepared['nodes_started'] is False
    release = read(prepared['release'])
    binding = storage.validate(R, expected=release['storage_binding'])
    instruction_ref = ref(R / 'user_restart_instruction.json')
    instruction = read(instruction_ref)
    assert instruction['full_restart_authorized'] is True
    assert instruction['user_alignment_ready'] is False
    assert instruction['automatic_grasp_authorized_now'] is False
    os.environ.update(storage.environment(R / 'operator_ros', session=R))

    def save(path, value):
        storage.validate(path, expected=binding)
        raw = (json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n').encode()
        with path.open('xb') as stream:
            stream.write(raw)
            stream.flush()
            os.fsync(stream.fileno())
        assert path.read_bytes() == raw
        return ref(path)

    entry = W / 'tools/full_stack_start.py'
    assert ref(entry)['sha256'] == release['source_sha256']['tools/full_stack_start.py']
    native = types.ModuleType('_r29_manual_start_operator')
    native.__file__ = str(entry)
    exec(compile(entry.read_bytes(), str(entry), 'exec'), native.__dict__)
    native.source_check(release['source_sha256'])
    old_accept_ref = dict(path=str(OLD / 'acceptance/result.json'),
        sha256='be5727276472b69871761a5ff0b5f8fddcd8716ed7a9a360569d6f1dea0fc5eb')
    old_accept = read(old_accept_ref)
    old_contract = read(old_accept['contract'])
    assert old_contract['storage'] == binding
    assert old_contract['boot_id'] == Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    old_startup_ref = ref(OLD / 'startup.json')
    old_startup = read(old_startup_ref)
    assert old_startup['contract'] == old_accept['contract'] and old_startup['dispatched'] is True
    config = read(old_contract['configuration'])
    old_core = old_startup['components']['core']['unit']
    old_sim = old_startup['components']['simulation']['unit']
    assert old_core == old_accept['core_unit']

    def invoke(stage, argv):
        with (R / ('native_' + stage + '.log')).open('x') as log:
            result = subprocess.run(argv, cwd=W, stdout=log, stderr=subprocess.STDOUT)
        receipt = save(R / ('native_' + stage + '_exit.json'),
            dict(returncode=result.returncode, recorded_ns=time.time_ns(), argv=argv,
                 log=ref(R / ('native_' + stage + '.log')), operator=ref(Path(__file__))))
        print(json.dumps(dict(stage=stage, receipt=receipt, returncode=result.returncode), ensure_ascii=False), flush=True)
        assert result.returncode == 0, 'native ' + stage + ' failed; inspect exact saved log'

    # Freeze the new launch directly; this native plan operation has no cold scan.
    backend_ref = old_accept['remote_startup_binding']
    read(backend_ref)
    invoke('plan', [sys.executable, '-B', str(entry), 'plan', '--storage-backend', 'ssd',
        '--session', str(S), '--release', prepared['release']['path'],
        '--release-sha256', prepared['release']['sha256'],
        '--request', instruction_ref['path'], '--request-sha256', instruction_ref['sha256'],
        '--control', str(R / 'startup_control.json'), '--backend-binding', backend_ref['path']])
    contract_ref = ref(S / 'contract.json')
    new_contract = read(contract_ref)
    assert new_contract['cold_check_executed'] is False and new_contract['manual_only'] is True

    import rosgraph
    import rospy
    rospy.init_node('contact_wire_manual_restart_boundary', anonymous=True, disable_rosout=True)
    master = rosgraph.Master(rospy.get_name())
    core = native.properties(old_core)
    simulation = native.properties(old_sim)
    assert core == old_accept['core_service']
    assert simulation['MainPID'] == str(old_accept['simulation']['pid'])
    assert simulation['InvocationID'] == old_accept['simulation']['invocation_id']
    assert simulation['ControlGroup'] == old_accept['simulation']['control_group']
    monitor = native.Monitor(config)
    try:
        deadline = time.monotonic() + 15.
        last = None
        while time.monotonic() < deadline:
            try:
                nodes, aliases = native.node_snapshot(master, core, config, rospy.get_name())
                assert nodes == old_accept['nodes'], 'old runtime instance changed'
                measured = monitor.sample(old_startup['started_ns'])
                break
            except Exception as exc:
                last = repr(exc)
                time.sleep(.1)
        else:
            raise RuntimeError('manual restart boundary is not ready: ' + str(last))
        assert native.node_snapshot(master, core, config, rospy.get_name())[0] == nodes
        assert native.properties(old_core) == core and native.properties(old_sim) == simulation
        measured = monitor.sample(old_startup['started_ns'])
        save(R / 'current_manual_restart_boundary.json', dict(recorded_ns=time.time_ns(),
            old_startup=old_startup_ref, old_acceptance=old_accept_ref, old_contract=old_accept['contract'],
            core_unit=old_core, simulation_unit=old_sim, core_service=core, simulation_service=simulation,
            nodes=nodes, auxiliary_nodes=aliases, manual_state=measured,
            scope='Current owner, manual idle and real feedback only; no cold scan or actuation command.',
            motion_commands_sent=False, temperature_queried=False, joint_disable_commands_sent=False))
    finally:
        monitor.close()
        rospy.signal_shutdown('manual restart boundary read complete')

    assert native.properties(old_core) == core and native.properties(old_sim) == simulation
    stop = subprocess.run(['systemctl', '--user', 'stop', old_core, old_sim], cwd=W,
        text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)

    def stopped_properties(unit):
        result = subprocess.run(['systemctl', '--user', 'show', unit,
            '--property=ActiveState,SubState,MainPID,InvocationID,ControlGroup,LoadState'],
            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=4.)
        values = dict(line.split('=', 1) for line in result.stdout.splitlines() if '=' in line)
        assert values.get('LoadState') == 'not-found' or values.get('ActiveState') in ('inactive', 'failed')
        assert values.get('MainPID', '0') == '0'
        return dict(properties=values, returncode=result.returncode, stderr=result.stderr)

    stopped = dict(recorded_ns=time.time_ns(), returncode=stop.returncode,
        output=stop.stdout, exact_owned_units=[old_core, old_sim],
        core=stopped_properties(old_core), simulation=stopped_properties(old_sim),
        motion_commands_sent=False, temperature_queried=False, joint_disable_commands_sent=False)
    save(R / 'stop_owned_units_r1.json', stopped)
    assert stop.returncode == 0
    assert not Path('/proc', core['MainPID']).exists()
    assert not Path('/proc', simulation['MainPID']).exists()
    invoke('start', [sys.executable, '-B', str(entry), 'start', '--contract',
        contract_ref['path'], '--sha256', contract_ref['sha256']])
    invoke('accept', [sys.executable, '-B', str(entry), 'accept', '--contract',
        contract_ref['path'], '--sha256', contract_ref['sha256']])
    accepted_ref = ref(S / 'acceptance/result.json')
    accepted = read(accepted_ref)
    assert accepted['passed'] and accepted['all_configured_nodes_started']
    assert accepted['automatic_grasp_started'] is False
    output = save(R / 'restart_complete_r1.json', dict(passed=True, recorded_ns=time.time_ns(),
        acceptance=accepted_ref, contract=contract_ref, operator=ref(Path(__file__)),
        post_restart_alignment_required=True, automatic_grasp_started=False,
        physical_grasp_verified=False, github_written=False, storage_binding=binding))
    print(json.dumps(dict(restart_complete=output, alignment_required=True), ensure_ascii=False))


if __name__ == '__main__':
    main()
