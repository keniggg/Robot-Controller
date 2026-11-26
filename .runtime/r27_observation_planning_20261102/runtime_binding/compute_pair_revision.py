#!/usr/bin/python3
"""ABANDONED PREPARATION: incomplete, never tested or deployed.

Explicit R27 remote/task source/runtime revision. Import/prepare are offline.

The original full-stack contract and acceptance are never altered. This entry
adds a separate, finite source delta and two independent compute services. It
reuses the original telemetry, typed QUERY, health and recorded-attempt code;
it does not replace any function inside those modules. Root owns live use.
"""
import argparse
import ast
from copy import deepcopy
import hashlib
import importlib
import json
import math
import os
from pathlib import Path
import re
import runpy
import subprocess
import sys
import time
import types
import xmlrpc.client

W = Path(__file__).resolve().parents[3]
REMOTE = '/remote_grasp6d_node'
TASK = '/grasp_task_node'
TARGETS = (REMOTE, TASK)
STOP_ORDER = (TASK, REMOTE)
PRODUCTION = 'src/alicia_grasp_modes/src/alicia_grasp_modes/silhouette_observation_planning.py'
NEW_TEST = 'src/alicia_grasp_modes/tests/test_r27_observation_hint_preparation.py'
PACKAGE = 'src/alicia_grasp_modes/src/alicia_grasp_modes/'
PRODUCTION_BEFORE = {
    PRODUCTION: '22d7b723de763c13a722f7ba8747b4daeb9930bfc07732e8fb0cd5a2bc55e750',
    PACKAGE+'observe_return_remote.py': 'fd1b5e13ac2bc2b02e56e0b7446afde8e8efc614a6bde39b2ac46c60c0a6d25f',
    PACKAGE+'runner_contract.py': 'ec187e2c39691d43c32e8250e755cf80ee5eafb2965122ce2d953c3d2ac09439',
    PACKAGE+'observation_source_refresh.py': None,
}
BUSINESS_TESTS = (NEW_TEST, 'src/alicia_grasp_modes/tests/test_r27_observation_source_refresh.py',
                  'src/alicia_grasp_modes/tests/test_r27_observation_refresh_contract.py')
NODE_MODULES = {
    REMOTE: ('observation_source_refresh', 'runner_contract', 'observe_return_remote',
             'silhouette_observation_planning'),
    TASK: ('observation_source_refresh', 'runner_contract'),
}
SELF = '.runtime/r27_observation_planning_20261102/runtime_binding/compute_pair_revision.py'
TEST = '.runtime/r27_observation_planning_20261102/runtime_binding/tests/test_compute_pair_revision.py'
RUNTIME_PREFIX = '.runtime/r27_observation_planning_20261102/'
BASELINE_RELEASE_SHA = '9e483c892acfa1b9361a74873e90c972e7be0bfdb634f105b2b25fffaa92449a'
STACK = 'tools/full_stack_start.py'
ENTRY = 'tools/run_recorded_manual_grasp.py'
TYPED = 'tools/diagnostics/verify_physical_reference_startup.py'
RELAY = 'devel/lib/alicia_grasp_modes/mode_aware_remote_grasp6d.py'
MODE_ENTRY = 'src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py'
RELAYS = {REMOTE: RELAY, TASK: 'devel/lib/alicia_grasp_modes/mode_aware_grasp_task.py'}
MODE_ENTRIES = {REMOTE: MODE_ENTRY, TASK: 'src/alicia_grasp_modes/scripts/mode_aware_grasp_task.py'}
SELECTION = 'src/alicia_grasp_modes/src/alicia_grasp_modes/selection.py'
NO_ACTION = dict(cold_check_executed=False, temperature_queried=False,
                 torque_disable_commands_sent=False, motion_commands_sent=False,
                 mode_commands_sent=False, physical_grasp_verified=False)


def require(ok, why):
    if not ok:
        raise RuntimeError(why)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def ref(path):
    path = Path(path).resolve(strict=True)
    return dict(path=str(path), sha256=sha(path))


def read_ref(reference):
    require(type(reference) is dict and set(reference) == {'path', 'sha256'}, 'exact file reference required')
    path = Path(reference['path'])
    require(path.is_absolute(), 'absolute evidence path required')
    raw = path.read_bytes()
    require(hashlib.sha256(raw).hexdigest() == reference['sha256'], 'bound evidence changed: '+str(path))
    return json.loads(raw)


def load_source(relative, sources):
    path = W/relative
    require(relative in sources and sha(path) == sources[relative], 'helper source differs: '+relative)
    sys.path.insert(0, str(W/'tools'))
    module = types.ModuleType('_r27_'+path.stem)
    module.__file__ = str(path)
    sys.modules[module.__name__] = module
    exec(compile(path.read_bytes(), str(path), 'exec'), module.__dict__)
    return module


def source_delta(before, after):
    return {p: dict(before_sha256=before.get(p), after_sha256=after.get(p))
            for p in sorted(set(before) | set(after)) if before.get(p) != after.get(p)}


def validate_source_delta(before, after, review):
    require(review.get('kind') == 'r27_offline_source_review' and review.get('reviewed') is True,
            'reviewed finite R27 source inventory required')
    require(review['baseline_release']['sha256'] == BASELINE_RELEASE_SHA, 'wrong R26 release baseline')
    changed = source_delta(before, after)
    require(changed == review['changed_sources'] and after == review['source_sha256'], 'review/source delta differs')
    require(set(PRODUCTION_BEFORE) | set(BUSINESS_TESTS) <= set(changed),
            'four reviewed production files and all three business regressions must change together')
    extras = review.get('additional_source_files', [])
    require(type(extras) is list and len(extras) == len(set(extras)), 'finite unique deployment source list required')
    require(all(type(p) is str and p.startswith(RUNTIME_PREFIX) and '..' not in Path(p).parts
                and not Path(p).is_absolute() for p in extras), 'deployment source escapes R27 preparation directory')
    require({SELF, TEST} <= set(extras), 'adapter and its tests must be frozen')
    require(set(changed) <= set(PRODUCTION_BEFORE) | set(BUSINESS_TESTS) | set(extras),
            'source delta exceeds finite compute-pair revision')
    require(all(row['after_sha256'] is not None for row in changed.values()), 'source removal forbidden')
    require(all(before.get(p) == h for p,h in PRODUCTION_BEFORE.items()),
            'unexpected original compute-pair sources')
    require(all(p not in before for p in BUSINESS_TESTS), 'business regression must be a new file')
    return changed


def validate_replacement(old, new, service, membership):
    require(new['pid'] != old['pid'] and new['start_ticks'] != old['start_ticks'], 'compute process was not replaced')
    require(service['ActiveState'] == 'active' and service['SubState'] == 'running'
            and int(service['MainPID']) == new['pid'] and membership is True,
            'new compute must be the independent unit MainPID in its exact cgroup')
    require(type(new['parent_pid']) is int and new['parent_pid'] > 1
            and new['parent_pid'] != old['parent_pid'], 'new compute parent must be separately recorded')


def validate_transition(before, after, services, memberships):
    """Exactly remote and task acquire independent processes; 15 identities remain."""
    require(set(before) == set(after) and len(before) == 17 and set(TARGETS) <= set(before),
            'exact 17-node graph required')
    require(set(services) == set(memberships) == set(TARGETS), 'exact two-node unit evidence required')
    require(all(after[n] == before[n] for n in before if n not in TARGETS), 'preserved node identity changed')
    for name in TARGETS:
        validate_replacement(before[name], after[name], services[name], memberships[name])
    require(len({after[n]['pid'] for n in TARGETS}) == 2
            and len({services[n]['ControlGroup'] for n in TARGETS}) == 2
            and len({services[n]['InvocationID'] for n in TARGETS}) == 2,
            'compute processes must own distinct independent units')


def validate_reset_response(response, frozen_selection, parse_selection):
    require(response.success is True, 'new compute selection reset failed')
    acknowledged=json.loads(response.message)
    require(type(acknowledged) is dict and acknowledged.get('ready') is True
            and parse_selection(acknowledged)==parse_selection(frozen_selection),
            'new compute selection reset identity differs')
    return acknowledged


def validate_acceptance_chain(acceptance_ref, accepted, revision_ref, output, release_ref,
                              contract_ref, execution_review_ref, reload_ref, deployed):
    require(acceptance_ref['path']==str(Path(output)/'acceptance/result.json')
            and reload_ref['path']==str(Path(output)/'reload_result.json'),
            'acceptance/reload must be the exact current revision outputs')
    require(accepted.get('kind')=='r27_compute_pair_acceptance' and accepted.get('passed') is True
            and accepted.get('typed_initial_contract_ready') is True and accepted['revision']==revision_ref
            and accepted['source_manifest']==release_ref and accepted['contract']==contract_ref,
            'typed acceptance source/contract/revision chain differs')
    require(deployed.get('kind')=='r27_compute_pair_reload' and deployed.get('passed') is True
            and deployed['revision']==revision_ref and accepted['reload']==reload_ref,
            'typed acceptance is not bound to the actual completed reload')
    require(accepted['execution_review']==deployed['execution_review']==execution_review_ref,
            'reload/acceptance execution review differs')
    require(all(accepted[k]==deployed[k] for k in ('nodes','auxiliary_nodes','compute_services',
            'source_start_receipts','remote_startup_binding','node_graphs'))
            and accepted['state']['epoch_ns']==deployed['state']['epoch_ns'],
            'typed acceptance does not retain the reload instances/epoch')


def node_output(output, name):
    require(name in TARGETS, 'node outside compute-pair scope')
    return Path(output)/name.lstrip('/')


def expected_module_sources(name, sources):
    require(name in TARGETS, 'node outside compute-pair source scope')
    return {'alicia_grasp_modes.'+module: dict(path=str(W/PACKAGE/(module+'.py')),
            sha256=sources[PACKAGE+module+'.py']) for module in NODE_MODULES[name]}


def validate_source_receipt(receipt, revision_ref, name, identity, sources):
    require(receipt['revision'] == revision_ref and receipt['node'] == name
            and receipt['pid'] == identity['pid']
            and all(receipt['process'][k] == identity[k] for k in ('pid','parent_pid','start_ticks')),
            'compute source preload/instance receipt differs')
    require(receipt['modules'] == expected_module_sources(name, sources)
            and receipt['source_checked_before_original_main'] is True
            and receipt['memory_attestation'] is False,
            'compute receipt omits or changes an imported source')
    require(receipt['relay'] == dict(path=str(W/RELAYS[name]),sha256=sources[RELAYS[name]])
            and receipt['original_entry'] == dict(path=str(W/MODE_ENTRIES[name]),sha256=sources[MODE_ENTRIES[name]]),
            'compute original relay/entry receipt differs')


def target_processes(name):
    """Detect an original relay or a staged child with this exact ROS node name."""
    require(name in TARGETS, 'process inventory outside compute-pair scope')
    tokens = {str(W/RELAYS[name]), str(W/MODE_ENTRIES[name]),
              '__name:='+name, '__name:='+name.lstrip('/')}
    found = []
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():
            continue
        try:
            argv = {v.decode() for v in (proc/'cmdline').read_bytes().split(b'\0') if v}
        except (FileNotFoundError, ProcessLookupError):
            continue
        if tokens & argv:
            found.append(int(proc.name))
    return sorted(found)


def validate_absence(name, system, processes):
    require(name in TARGETS and not processes
            and not any(name in owners for group in system for _,owners in group),
            'compute process/graph absence not proven: '+str(name))


class Revision:
    def __init__(self, reference):
        self.reference, self.data = reference, read_ref(reference)
        d = self.data
        require(d.get('schema') == 1 and d.get('kind') == 'r27_compute_pair_revision', 'wrong revision kind')
        require(d.get('changed_nodes') == list(TARGETS) and d.get('retained_node_count') == 15,
                'revision must name exactly the two compute nodes and 15 retained nodes')
        require(d['workspace'] == str(W) and d['entry']['path'] == str(W/SELF)
                and d['entry']['sha256'] == sha(__file__), 'revision entry/workspace differs')
        self.baseline = read_ref(d['baseline_acceptance'])
        self.old_release = read_ref(d['baseline_release'])
        require(d['baseline_release']['sha256'] == BASELINE_RELEASE_SHA
                and self.baseline['source_manifest'] == d['baseline_release'], 'baseline release differs')
        self.contract = read_ref(self.baseline['contract'])
        self.config = read_ref(self.contract['configuration'])
        self.startup = read_ref(d['baseline_startup'])
        self.prior_typed = read_ref(d['baseline_typed'])
        self.assets = read_ref(d['typed_assets'])
        self.release = read_ref(d['release'])
        self.review = read_ref(d['source_review'])
        self.instruction = read_ref(d['instruction'])
        self.sources = self.release['source_sha256']
        self.stack = load_source(STACK, self.sources)
        self.entry = load_source(ENTRY, self.sources)
        self.typed = load_source(TYPED, self.sources)
        self.storage = load_source('tools/experiment_storage.py', self.sources).select('ssd')
        self.output = Path(d['runtime_output'])
        self.session = Path(self.contract['output_root'])
        self.binding = self.contract['storage']
        self.entry.validate_acceptance(self.baseline)
        require(self.baseline['verification'] == self.contract['verification']
                and self.contract['release'] == d['baseline_release'], 'original verification/release binding differs')
        require(self.prior_typed['passed'] is True and self.prior_typed['typed_initial_contract_ready'] is True
                and self.prior_typed['native_acceptance'] == d['baseline_acceptance'], 'paired typed/native baseline required')
        require(self.prior_typed['assets'] == d['typed_assets'], 'typed asset reference differs')
        require(self.baseline['contract'] == self.startup['contract']
                and self.startup.get('dispatched') is True, 'actual startup contract differs')
        require(self.output.parent == self.session and self.output != self.session, 'new child of original session required')
        require(self.binding['backend'] == 'ssd', 'this revision preserves the selected SSD backend')
        require(self.instruction.get('source') == 'actual_user_message' and bool(self.instruction.get('text'))
                and self.instruction.get('repair_and_continue_authorized') is True,
                'actual repair/continue instruction required')
        validate_source_delta(self.old_release['source_sha256'], self.sources, self.review)
        require(self.release.get('supersedes') == d['baseline_release']
                and self.release.get('change_review') == d['source_review'], 'new release derivation differs')
        require(self.release['driver_build'] == self.old_release['driver_build']
                and self.release['typed_assets'] == d['typed_assets'], 'driver or typed build changed')
        baseline_run=read_ref(self.old_release['actual_regression'])
        require(baseline_run['source_sha256']==self.old_release['source_sha256'], 'baseline regression source differs')
        self.entry.recorded_case_summary(baseline_run, allow_skips=True)
        self.stack.current_release_evidence(self.release)
        self.stack.driver_build_evidence(self.release)
        self.typed.verify_assets(self.assets)
        require(all(self.sources.get(p) == h for p,h in self.assets['source_sha256'].items()),
                'typed sources do not match the new tested release')
        require(all(not self.config['nodes'][n]['respawn'] and not self.config['nodes'][n]['required'] for n in TARGETS),
                'compute nodes must be independently replaceable without roslaunch respawn')
        self.health = load_source('.runtime/verify_active_remote_readiness_20261020.py', self.sources)
        self.selection = load_source(SELECTION, self.sources)
        self.verify_files()

    def verify_files(self, manual_return=False):
        require(read_ref(self.reference) == self.data, 'revision bytes changed')
        for key in ('baseline_acceptance','baseline_release','baseline_startup','baseline_typed','typed_assets',
                    'release','source_review','instruction'):
            read_ref(self.data[key])
        self.storage.validate(self.output, subtree=self.storage.ros_log_root, expected=self.binding)
        self.stack.storage(self.output, manual_return=manual_return, backend='ssd', expected=self.binding)
        require(read_ref(self.baseline['contract']) == self.contract, 'original contract changed')
        require(Path('/proc/sys/kernel/random/boot_id').read_text().strip() == self.contract['cold_boot_id'],
                'host boot differs from retained runtime')
        for path, digest in self.contract['current_sha256'].items():
            require(sha(path) == digest, 'original startup input changed: '+path)
        control = read_ref(self.contract['control'])
        require(control == self.contract['control_snapshot'] and control.get('state') == 'active', 'control snapshot changed/inactive')
        self.stack.source_check(self.sources)
        require(not Path(self.contract['pycache_prefix']).exists(), 'original unused Python cache was populated')
        for name in TARGETS:
            require(not (node_output(self.output,name)/'unused_python_cache').exists(),
                    'new unused Python cache was populated')
            require(sha(W/RELAYS[name]) == self.contract['current_sha256'][str(W/RELAYS[name])], 'compute relay changed')
            require(self.sources[RELAYS[name]] == self.old_release['source_sha256'][RELAYS[name]]
                    and self.sources[MODE_ENTRIES[name]] == self.old_release['source_sha256'][MODE_ENTRIES[name]],
                    'original compute relay/entry cannot change in this revision')

    def save(self, path, value):
        path = Path(path)
        self.storage.validate(path, subtree=self.storage.ros_log_root, expected=self.binding)
        raw = (json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+'\n').encode()
        with path.open('xb') as stream:
            stream.write(raw); stream.flush(); os.fsync(stream.fileno())
        require(path.read_bytes() == raw, 'new evidence readback differs')
        return ref(path)

    def live_policy(self, master):
        import yaml
        require(self.stack.configuration(session=self.session) == self.config, 'expanded original configuration changed')
        values = self.entry.read_bound_parameters(self.config['parameters'], master.getParam,
            ('/gui/joint_direct_mode','/alicia_d_driver_node/software_temperature_monitoring_enabled',
             '/alicia_d_driver_node/temperature_poll_rate_hz','/alicia_d_driver_node/self_check_poll_rate_hz',
             '/camera/simulate','/camera/fallback_to_simulation','/camera/mode_depth_preset',
             '/grasp/unknown_lift_after_close_enabled','/grasp/unknown_observe_return_max_observations'))
        require(values['/gui/joint_direct_mode'] is True, 'manual mode required')
        require(self.entry.parameter_values_equal(master.getParam('/grasp'),
                self.entry.bound_parameter_tree(self.config['parameters'])['grasp']),
                'authoritative grasp configuration changed')
        require(master.getParam('/handeye') == yaml.safe_load(self.stack.HAND_EYE.read_text())['handeye'],
                'paired hand-eye changed')
        simulation=self.stack.load(self.stack.SIM)
        require(hashlib.sha256(master.getParam('/robot_description').encode()).hexdigest()
                == simulation.IDENTITY['candidate_model_sha256'], 'paired URDF changed')
        return values

    def node(self, master, name, caller):
        uri = master.lookupNode(name)
        reply = xmlrpc.client.ServerProxy(uri, transport=self.health.RpcTransport()).getPid(caller)
        require(reply[0] == 1, 'node PID unavailable: '+name)
        row = self.stack.process(reply[2])
        return dict(row, cmdline_sha256=sha(Path('/proc')/str(row['pid'])/'cmdline'), uri=uri)

    def graph(self, master, caller, replacements=None, services=None, absent=()):
        replacements, services, absent = dict(replacements or {}), dict(services or {}), set(absent)
        require(set(replacements) == set(services) and set(replacements) | absent <= set(TARGETS)
                and not set(replacements) & absent, 'invalid partial compute transition')
        core = self.stack.properties(self.baseline['core_unit'])
        require(core == self.baseline['core_service'] and self.stack.process(master.getPid()) == self.baseline['master_identity'],
                'retained core/master changed')
        sim = self.stack.properties(self.startup['components']['simulation']['unit'])
        expected_sim = self.baseline['simulation']
        require(sim['MainPID'] == str(expected_sim['pid']) and sim['InvocationID'] == expected_sim['invocation_id']
                and sim['ControlGroup'] == expected_sim['control_group'], 'retained simulation changed')
        system = master.getSystemState(); observed = {n for group in system for _, owners in group for n in owners}
        observed.discard(caller)
        expected = set(self.baseline['nodes']) - absent
        extras = observed-expected
        require(expected <= observed and len(extras) <= 1 and all(re.fullmatch('/move_group_commander_wrappers_[0-9]+', n)
                for n in extras), 'runtime graph has missing or extra owners')
        nodes = {name:self.node(master,name,caller) for name in sorted(expected)}
        for name in expected-set(TARGETS):
            require(nodes[name] == self.baseline['nodes'][name], 'retained node changed: '+name)
            require(self.stack.in_group(nodes[name]['pid'], core['ControlGroup']), 'retained node left original cgroup')
            environment=dict(x.decode().split('=',1) for x in
                (Path('/proc')/str(nodes[name]['pid'])/'environ').read_bytes().split(b'\0') if b'=' in x)
            require(environment.get('PYTHONPYCACHEPREFIX')==self.contract['pycache_prefix']
                    and environment.get('PYTHONDONTWRITEBYTECODE')=='1' and environment.get('PYTHONNOUSERSITE')=='1'
                    and environment.get('ROS_LOG_DIR')==str(self.session/'core_ros'),
                    'retained source/cache/log environment changed: '+name)
        for name in absent:
            validate_absence(name, system, target_processes(name))
        actual_services, memberships = {}, {}
        for name in set(TARGETS)-absent:
            if name not in replacements:
                require(nodes[name] == self.baseline['nodes'][name], 'original compute identity changed: '+name)
                require(self.stack.in_group(nodes[name]['pid'], core['ControlGroup']), 'old compute left original cgroup')
                continue
            identity, service = replacements[name], services[name]
            require(nodes[name] == identity, 'new compute identity changed: '+name)
            actual_service = self.stack.properties(service['unit'])
            require(actual_service == service['properties'], 'new compute service changed: '+name)
            membership = self.stack.in_group(identity['pid'], actual_service['ControlGroup'])
            validate_replacement(self.baseline['nodes'][name], identity, actual_service, membership)
            actual_services[name], memberships[name] = actual_service, membership
            out = node_output(self.output,name)
            source_start=read_ref(ref(out/'source_start.json'))
            validate_source_receipt(source_start,self.reference,name,identity,self.sources)
            require(target_processes(name)==[identity['pid']], 'duplicate compute process: '+name)
            environment=dict(x.decode().split('=',1) for x in
                (Path('/proc')/str(identity['pid'])/'environ').read_bytes().split(b'\0') if b'=' in x)
            require(environment.get('PYTHONPYCACHEPREFIX')==str(out/'unused_python_cache')
                    and environment.get('PYTHONDONTWRITEBYTECODE')=='1' and environment.get('PYTHONNOUSERSITE')=='1'
                    and environment.get('ROS_LOG_DIR')==str(out/'ros')
                    and environment.get('R27_COMPUTE_REVISION_SHA256')==self.reference['sha256']
                    and environment.get('R27_COMPUTE_NODE')==name,
                    'new compute source/cache/log environment differs: '+name)
        if set(replacements)==set(TARGETS):
            validate_transition(self.baseline['nodes'],nodes,actual_services,memberships)
            require(len({services[n]['unit'] for n in TARGETS})==2, 'compute unit names must be distinct')
        aliases = {n:self.node(master,n,caller) for n in extras}
        for row in aliases.values():
            gateway = nodes['/motion_gateway']
            require(all(row[k] == gateway[k] for k in ('pid','parent_pid','start_ticks')), 'foreign gateway alias')
        require(aliases == self.baseline['auxiliary_nodes'], 'retained gateway aliases changed')
        publishers = dict(system[0])
        owners = {'/alicia_d/accepted_joint_states':'/alicia_d_driver_node',
            '/grasp/state':'/grasp_task_node','/alicia_d/control_reference_epoch':'/alicia_d_driver_node',
            '/alicia_d/motion_enabled':'/alicia_d_driver_node','/alicia_d/actuation_status':'/alicia_d_driver_node',
            self.config['parameters']['/camera/color_topic']:'/supervisor_camera',
            self.config['parameters']['/camera/depth_topic']:'/supervisor_camera'}
        require(all(publishers.get(p) == [n] for p,n in owners.items() if n not in absent),
                'retained feedback/camera ownership differs')
        require(dict(system[2]).get('/controller_manager/list_controllers')==['/bessica_d_hw_interface']
                and all(publishers.get(p)==['/bessica_d_hw_interface'] for p in (
                    '/alicia_controller/follow_joint_trajectory/status',
                    '/hand_controller/follow_joint_trajectory/status')),
                'controller/action status ownership differs')
        return nodes, aliases


def wait_manual(revision, monitor, rospy, epoch=None, positions=None, timeout=8.):
    deadline, error = time.monotonic()+timeout, None
    while time.monotonic() < deadline:
        try:
            value = monitor.sample(revision.startup['started_ns'])
            require(epoch is None or value['epoch_ns'] == epoch, 'driver epoch changed during remote-only transition')
            if positions is not None:
                require(value['names'] == positions['names'] and max(abs(a-b) for a,b in
                    zip(value['positions'],positions['positions'])) <= .004, 'robot moved during remote-only transition')
            with monitor.lock:
                state = monitor.values['task'][1]
            require(str(state.state) == 'IDLE', 'reload requires exact IDLE task state')
            return value
        except RuntimeError as exc:
            error = str(exc); time.sleep(.025)
    raise RuntimeError('manual stationary snapshot unavailable: '+str(error))


def remote_graph(master):
    return [sorted(topic for topic,owners in group if REMOTE in owners) for group in master.getSystemState()]


def prepare(args):
    baseline_ref, typed_ref, regression_ref, review_ref, instruction_ref = (
        dict(path=str(getattr(args,k).resolve()),sha256=getattr(args,k+'_sha256'))
        for k in ('baseline','typed','regression','source_review','instruction'))
    baseline, prior_typed, run, review = (read_ref(r) for r in (baseline_ref,typed_ref,regression_ref,review_ref))
    release_ref = baseline['source_manifest']; previous = read_ref(release_ref)
    require(release_ref['sha256'] == BASELINE_RELEASE_SHA, 'wrong baseline release')
    validate_source_delta(previous['source_sha256'],run['source_sha256'],review)
    require(review['baseline_release'] == release_ref, 'review uses another baseline')
    require(run.get('offline_scope_complete') is True and run.get('complete_scope_requested') is True,
            'completed new full offline scope required')
    require({NEW_TEST, TEST} <= set(run['test_files']), 'both new contract/business tests must be executed')
    sources = run['source_sha256']; stack = load_source(STACK,sources)
    storage = load_source('tools/experiment_storage.py',sources).select('ssd')
    contract = read_ref(baseline['contract']); binding = contract['storage']
    out = args.output.resolve()
    storage.validate(out, subtree=storage.maintenance_root, expected=binding)
    require(not out.exists(), 'preparation output already exists')
    require(Path(args.runtime_child).name == args.runtime_child and args.runtime_child not in ('.','..'),
            'one new runtime child name required')
    instruction = read_ref(instruction_ref)
    require(instruction.get('source') == 'actual_user_message' and instruction.get('repair_and_continue_authorized') is True,
            'actual repair/continue instruction required')
    release = dict(schema=1,kind='current_offline_release',generation='R27_COMPUTE_PAIR_PLANNING_REVISION',
        created_ns=time.time_ns(),passed=True,reviewed=True,installed=True,
        installed_meaning='frozen source bytes on disk only; no runtime or physical result',
        actual_regression=regression_ref,source_sha256=sources,source_count=len(sources),
        full_regression_passed=run['full_regression_passed'],offline_scope_complete=True,
        driver_build=previous['driver_build'],typed_assets=previous['typed_assets'],supersedes=release_ref,
        change_review=review_ref,physical_grasp_verified=False,runtime_loaded=False,storage_binding=binding)
    stack.current_release_evidence(release); stack.driver_build_evidence(release)
    out.mkdir()
    def save(name,value):
        storage.validate(out/name, expected=binding)
        raw=(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n').encode()
        with (out/name).open('xb') as f: f.write(raw); f.flush(); os.fsync(f.fileno())
        require((out/name).read_bytes()==raw,'preparation readback differs')
        return ref(out/name)
    new_release_ref=save('release.json',release)
    data=dict(schema=1,kind='r27_compute_pair_revision',workspace=str(W),entry=ref(__file__),
        baseline_acceptance=baseline_ref,baseline_release=release_ref,baseline_typed=typed_ref,
        baseline_startup=ref(Path(contract['output_root'])/'startup.json'),typed_assets=prior_typed['assets'],
        release=new_release_ref,source_review=review_ref,instruction=instruction_ref,
        runtime_output=str(Path(contract['output_root'])/args.runtime_child),
        changed_node=REMOTE,retained_node_count=16,storage=binding,**NO_ACTION)
    plan_ref=save('revision.json',data)
    Revision(plan_ref)
    print(json.dumps(dict(prepared=True,revision=plan_ref,starts_services=False),ensure_ascii=False))


def load_live(args):
    require(not sys.flags.optimize and sys.flags.no_user_site, 'unoptimized Python with PYTHONNOUSERSITE=1 required')
    revision=Revision(dict(path=str(args.revision.resolve()),sha256=args.revision_sha256))
    review_ref=dict(path=str(args.execution_review.resolve()),sha256=args.execution_review_sha256)
    review=read_ref(review_ref)
    require(review.get('reviewed') is True and review.get('kind') == 'r27_compute_pair_execution_review'
            and review.get('revision') == revision.reference and review.get('entry') == ref(__file__),
            'independent exact revision execution review required')
    require(review.get('allowed_node_changes') == [REMOTE] and review.get('cold_check_authorized') is False,
            'execution scope differs')
    return revision,review_ref


def child(args):
    """Same process preload receipt, followed by the original remote relay."""
    private=Path(args.private); data=read_ref(dict(path=str(private),sha256=args.private_sha256))
    require(data['entry'] == ref(__file__), 'child helper changed')
    marker=data['revision']['sha256']
    if os.environ.get('R27_REMOTE_REVISION_SHA256') != marker:
        environment=dict(data['environment'], R27_REMOTE_REVISION_SHA256=marker)
        for key in ('INVOCATION_ID','JOURNAL_STREAM','SYSTEMD_EXEC_PID'):
            if key in os.environ:environment[key]=os.environ[key]
        os.execve('/usr/bin/python3',['/usr/bin/python3','-B',str(W/SELF),*sys.argv[1:]],environment)
    revision=Revision(data['revision']); revision.verify_files()
    require(data['cwd'] == str(W) and data['argv'][0] == '/usr/bin/python3'
            and data['argv'][1] == str(W/RELAY), 'original remote argv/cwd differs')
    require(data['environment']['PYTHONDONTWRITEBYTECODE']=='1' and data['environment']['PYTHONNOUSERSITE']=='1'
            and data['environment']['PYTHONPYCACHEPREFIX']==str(revision.output/'unused_python_cache'),
            'new bytecode isolation differs')
    # The full original environment is private and is never copied into a public receipt.
    private.unlink()
    os.chdir(data['cwd'])
    sys.dont_write_bytecode=True;sys.pycache_prefix=data['environment']['PYTHONPYCACHEPREFIX']
    module=importlib.import_module('alicia_grasp_modes.silhouette_observation_planning')
    require(Path(module.__file__).resolve()==W/PRODUCTION and sha(module.__file__)==revision.sources[PRODUCTION],
            'same-process planner import resolved elsewhere')
    revision.save(revision.output/'source_start.json',dict(revision=revision.reference,pid=os.getpid(),
        process=revision.stack.process(os.getpid()),entry=ref(__file__),relay=ref(W/RELAY),
        planner=ref(module.__file__),source_checked_before_original_main=True,memory_attestation=False,
        runtime_pycache_prefix=sys.pycache_prefix,recorded_ns=time.time_ns()))
    sys.argv=data['argv'][1:]
    runpy.run_path(str(W/RELAY),run_name='__main__')


def reload_remote(args):
    revision,review_ref=load_live(args)
    require(not revision.output.exists(),'single-use remote revision output required')
    revision.output.mkdir()
    os.environ.update(revision.storage.environment(revision.output/'observer_ros',session=revision.session))
    import rospy
    import rosgraph
    from std_srvs.srv import Trigger
    rospy.init_node('r27_compute_pair_reload',anonymous=True,disable_rosout=True)
    master=rosgraph.Master(rospy.get_name());monitor=revision.stack.Monitor(revision.config)
    report=dict(schema=1,kind='r27_compute_pair_reload',passed=False,revision=revision.reference,
        execution_review=review_ref,started_ns=time.time_ns(),**NO_ACTION)
    private=None
    try:
        revision.verify_files();revision.live_policy(master)
        before_nodes,_=revision.graph(master,rospy.get_name())
        before_remote_graph=remote_graph(master)
        before=wait_manual(revision,monitor,rospy)
        selection=master.getParam('/grasp_mode/selection');grasp=master.getParam('/grasp')
        old=before_nodes[REMOTE];proc=Path('/proc')/str(old['pid'])
        original_environment=dict(x.decode().split('=',1) for x in (proc/'environ').read_bytes().split(b'\0') if b'=' in x)
        original_argv=[x.decode() for x in (proc/'cmdline').read_bytes().split(b'\0') if x]
        require(original_argv[:2]==['/usr/bin/python3',str(W/RELAY)] and (proc/'cwd').resolve()==W,
                'accepted remote entry/cwd differs')
        environment=dict(original_environment)
        environment.update(revision.storage.environment(revision.output/'remote_ros',session=revision.session))
        environment.update(PYTHONDONTWRITEBYTECODE='1',PYTHONNOUSERSITE='1',
            PYTHONPYCACHEPREFIX=str(revision.output/'unused_python_cache'),PYTHONUNBUFFERED='1')
        environment.pop('PYTHONOPTIMIZE',None);environment.pop('PYTHONHOME',None)
        for key in ('INVOCATION_ID','JOURNAL_STREAM','SYSTEMD_EXEC_PID','NOTIFY_SOCKET','WATCHDOG_PID','WATCHDOG_USEC'):
            environment.pop(key,None)
        argv=[x if not x.startswith('__log:=') else '__log:='+str(revision.output/'remote_node.log') for x in original_argv]
        construction=dict(revision=revision.reference,original_remote=old,original_argv=original_argv,new_argv=argv,
            original_environment_sha256=hashlib.sha256((proc/'environ').read_bytes()).hexdigest(),
            changed_environment_keys=sorted(k for k in set(environment)|set(original_environment)
                if environment.get(k)!=original_environment.get(k)),
            parameters=revision.config['remote_parameters'],grasp=grasp,selection=selection,epoch_ns=before['epoch_ns'],
            original_configuration=revision.contract['configuration'],source_sha256=revision.sources,
            before=before,recorded_ns=time.time_ns(),**NO_ACTION)
        construction_ref=revision.save(revision.output/'construction.json',construction)
        revision.verify_files();revision.live_policy(master);revision.graph(master,rospy.get_name())
        wait_manual(revision,monitor,rospy,before['epoch_ns'],before)
        code,_,_=xmlrpc.client.ServerProxy(old['uri'],transport=revision.health.RpcTransport()).shutdown(
            rospy.get_name(),'reviewed R27 remote-only source revision')
        require(code==1,'old remote shutdown rejected')
        deadline=time.monotonic()+20
        while proc.exists() and time.monotonic()<deadline: time.sleep(.05)
        require(not proc.exists(),'old remote did not exit; no force kill or duplicate launch')
        revision.graph(master,rospy.get_name(),remote_absent=True)
        wait_manual(revision,monitor,rospy,before['epoch_ns'],before)
        private=revision.output/'private_start.json'
        payload=dict(entry=ref(__file__),revision=revision.reference,argv=argv,environment=environment,cwd=str(W))
        fd=os.open(private,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
        with os.fdopen(fd,'w') as f:json.dump(payload,f);f.flush();os.fsync(f.fileno())
        unit='alicia-r27-remote-'+str(time.time_ns())+'.service'
        command=['systemd-run','--user','--collect','--unit='+unit,'--property=Type=exec','--property=Restart=no',
            '--property=WorkingDirectory='+str(W),'--property=StandardOutput=append:'+str(revision.output/'remote.log'),
            '--property=StandardError=append:'+str(revision.output/'remote.log'),
            '--setenv=PYTHONNOUSERSITE=1','--setenv=PYTHONDONTWRITEBYTECODE=1',
            '/usr/bin/python3','-B',str(W/SELF),'child','--private',str(private),'--private-sha256',sha(private),
            *[x for x in argv[2:] if x.startswith('__name:=')]]
        revision.save(revision.output/'launch_intent.json',dict(unit=unit,command=command,construction=construction_ref))
        subprocess.run(command,check=True,capture_output=True,timeout=15)
        deadline=time.monotonic()+40;last=None
        while time.monotonic()<deadline:
            try:
                remote=revision.node(master,REMOTE,rospy.get_name())
                service=dict(unit=unit,properties=revision.stack.properties(unit))
                nodes,aliases=revision.graph(master,rospy.get_name(),remote,service)
                source_start=read_ref(ref(revision.output/'source_start.json'))
                require(source_start['pid']==remote['pid'],'source preload PID differs')
                require(remote_graph(master)==before_remote_graph,'new remote graph is still initializing/differs')
                break
            except (OSError,RuntimeError,rosgraph.MasterError) as exc:last=repr(exc);time.sleep(.1)
        else:raise RuntimeError('new remote did not become ready: '+str(last))
        require(dict(master.getSystemState()[2]).get('/grasp_mode/reset_remote')==[REMOTE], 'reset owner differs')
        wait_manual(revision,monitor,rospy,before['epoch_ns'],before)
        answer=rospy.ServiceProxy('/grasp_mode/reset_remote',Trigger)()
        acknowledgement=validate_reset_response(answer,selection,revision.selection.parse_selection)
        revision.live_policy(master)
        require(master.getParam('/grasp_mode/selection')==selection and master.getParam('/grasp')==grasp,
                'selection/configuration changed during reload')
        prefix=(revision.output/'remote.log').read_bytes()
        markers=[s for s in prefix.decode(errors='replace').splitlines() if '[RemoteGrasp6D] authoritative /grasp loaded ' in s]
        require(len(markers)==1,'new remote authoritative startup marker missing/repeated')
        marker=re.search(r'key_count=(\d+) contact_height_registration_margin_enabled=(\S+) handeye_translation_max_error_m=(\S+)',markers[0])
        require(marker and int(marker.group(1))==len(grasp)
                and ast.literal_eval(marker.group(2))==grasp.get('contact_height_registration_margin_enabled')
                and ast.literal_eval(marker.group(3))==grasp.get('handeye_translation_max_error_m'),
                'new remote authoritative startup parameters differ')
        prefix_path=revision.output/'remote_startup_prefix.log'
        with prefix_path.open('xb') as f:f.write(prefix);f.flush();os.fsync(f.fileno())
        old_binding=read_ref(revision.baseline['remote_startup_binding'])
        binding=dict(schema=1,node_name=REMOTE,master_uri=old_binding['master_uri'],
            parameters=revision.config['remote_parameters'],allowed_backends=old_binding['allowed_backends'],
            client_contract_source=old_binding['client_contract_source'],node_identity={k:v for k,v in remote.items() if k!='uri'},
            evidence=[revision.reference,construction_ref,ref(revision.output/'source_start.json'),ref(prefix_path)],
            construction_evidence_review_required=True,ready_health_not_implied_by_startup_binding=True,
            construction_provenance='R27 single remote unit; exact original entry/parameters, tested source preload')
        binding_ref=revision.save(revision.output/'remote_startup_binding.json',binding)
        ready=revision.health.evaluate(revision.health.load_binding(Path(binding_ref['path']),binding_ref['sha256']),revision.output)
        require(ready['passed'] is True,'REMOTE_DEPENDENCY_NOT_READY')
        health_ref=revision.save(revision.output/'remote_readiness.json',ready)
        revision.verify_files();revision.graph(master,rospy.get_name(),remote,service)
        after=wait_manual(revision,monitor,rospy,before['epoch_ns'],before)
        report.update(passed=True,nodes=nodes,auxiliary_nodes=aliases,remote_service=service,before=before,state=after,
            selection=selection,construction=construction_ref,remote_startup_binding=binding_ref,
            remote_dependency=health_ref,retained_node_count=16,full_restart=False,
            remote_graph=before_remote_graph,reset_ack=acknowledgement)
    except BaseException as exc:report['error']=repr(exc);raise
    finally:
        if private is not None and private.exists():private.unlink()
        monitor.close();report['finished_ns']=time.time_ns();revision.save(revision.output/'reload_result.json',report)
    print(json.dumps(dict(passed=True,result=ref(revision.output/'reload_result.json')),ensure_ascii=False))


def accept(args):
    revision,review_ref=load_live(args)
    reload_ref=dict(path=str(args.reload.resolve()),sha256=args.reload_sha256);deployed=read_ref(reload_ref)
    require(deployed.get('passed') is True and deployed['revision']==revision.reference,'successful exact reload required')
    out=revision.output/'acceptance';require(not out.exists(),'new acceptance output required');out.mkdir()
    os.environ.update(revision.storage.environment(out/'observer_ros',session=revision.session))
    import rospy
    import rosgraph
    from controller_manager_msgs.srv import ListControllers
    from alicia_d_driver.msg import PhysicalReferenceState, PhysicalReferenceCommand
    from alicia_d_driver.srv import SetPhysicalReference, SetPhysicalReferenceRequest
    rospy.init_node('r27_compute_pair_acceptance',anonymous=True,disable_rosout=True)
    master=rosgraph.Master(rospy.get_name());monitor=revision.stack.Monitor(revision.config)
    observer=revision.typed.Observer(rospy)
    report=dict(schema=1,kind='r27_compute_pair_acceptance',passed=False,revision=revision.reference,reload=reload_ref,
        execution_review=review_ref,started_ns=time.time_ns(),manual_only=True,automatic_grasp_started=False,
        full_restart=False,source_manifest=revision.data['release'],contract=revision.baseline['contract'],**NO_ACTION)
    try:
        revision.verify_files();revision.live_policy(master)
        remote=deployed['nodes'][REMOTE];service=deployed['remote_service']
        nodes,aliases=revision.graph(master,rospy.get_name(),remote,service)
        require(nodes==deployed['nodes'] and aliases==deployed['auxiliary_nodes'],'reload instance changed')
        require(remote_graph(master)==deployed['remote_graph'],'accepted remote topic/service graph changed')
        for kind in (PhysicalReferenceState,PhysicalReferenceCommand,SetPhysicalReference):
            require(kind._md5sum==revision.assets['type_md5'][kind._type],'generated type MD5 differs')
            module_path=Path(sys.modules[kind.__module__].__file__).resolve()
            require(sha(module_path)==revision.assets['current_sha256'].get(str(module_path)),'generated binding path differs')
        for key,value in revision.assets['required_parameters'].items():
            require(rospy.get_param(key) is value and revision.config['parameters'].get(key) is value,'typed policy changed')
        binary_before=revision.typed.runtime_binaries(dict(nodes=nodes),revision.assets)
        graph_before=revision.typed.graph_bindings(master,revision.assets,probe=True)
        deadline=time.monotonic()+12;error=None
        while time.monotonic()<deadline:
            try:
                manual=wait_manual(revision,monitor,rospy,deployed['state']['epoch_ns'],deployed['state'])
                ready=revision.typed.observed_ready(observer,manual['epoch_ns'],rospy,revision.assets);break
            except RuntimeError as exc:error=str(exc);time.sleep(.02)
        else:raise RuntimeError('typed_not_ready without corrective action: '+str(error))
        query_states={}
        for (name,_owner),key in zip(revision.typed.SERVICES.items(),('driver','hardware')):
            request=SetPhysicalReferenceRequest();request.operation=request.QUERY
            response=revision.typed.bounded_query(rospy.ServiceProxy(name,SetPhysicalReference),request)
            require(response.success is True and response.code=='LEGACY','typed QUERY is not initial LEGACY')
            query_states[key]=response.state
        query_wait={}
        queried=revision.typed.wait_for_fixed_query_sources(observer,manual['epoch_ns'],rospy,revision.assets,query_states,query_wait)
        controllers=rospy.ServiceProxy('/controller_manager/list_controllers',ListControllers)().controller
        states={c.name:c.state for c in controllers}
        require(all(states.get(n)=='running' for n in ('alicia_controller','hand_controller')),'controller not running')
        gui=revision.stack.gui_windows(nodes['/alicia_supervisor_gui']['pid'])
        simulation=revision.stack.load(revision.stack.SIM)
        simulation.UNIT=revision.startup['components']['simulation']['unit']
        simulation.wait_ready(timeout=40.)
        require(simulation.service_snapshot()==revision.baseline['simulation'],'paired simulation readiness/instance differs')
        binding=revision.health.load_binding(Path(deployed['remote_startup_binding']['path']),deployed['remote_startup_binding']['sha256'])
        health=revision.health.evaluate(binding,out);require(health['passed'] is True,'REMOTE_DEPENDENCY_NOT_READY')
        health_ref=revision.save(out/'remote_readiness.json',health)
        revision.verify_files();revision.live_policy(master)
        require(revision.graph(master,rospy.get_name(),remote,service)==(nodes,aliases),'runtime changed during acceptance')
        final=wait_manual(revision,monitor,rospy,manual['epoch_ns'],manual)
        final_typed=revision.typed.observed_ready(observer,final['epoch_ns'],rospy,revision.assets)
        graph_after=revision.typed.graph_bindings(master,revision.assets)
        require(graph_after['topics']==graph_before['topics'] and all(graph_after['services'][n]['uri']==r['uri']
                for n,r in graph_before['services'].items()),'typed service/topic ownership changed')
        require(revision.typed.runtime_binaries(dict(nodes=nodes),revision.assets)==binary_before,'runtime binary mapping changed')
        require(0<=time.time_ns()-health['finished_ns']<30_000_000_000,'remote health expired during typed acceptance')
        report.update(passed=True,nodes=nodes,auxiliary_nodes=aliases,remote_service=service,state=final,
            core_unit=revision.baseline['core_unit'],core_service=revision.baseline['core_service'],
            master_identity=revision.baseline['master_identity'],simulation=revision.baseline['simulation'],
            remote_startup_binding=deployed['remote_startup_binding'],remote_dependency=health_ref,
            all_configured_nodes_started=True,source_cache_process_binding=True,memory_attestation=False,
            typed_initial_contract_ready=True,physical_or_geometric_execution_ready=False,
            observed_initial_contract=ready,post_query_initial_contract=queried,query_receipt_source_wait=query_wait,
            final_typed_initial_contract=final_typed,typed_graph_before=graph_before,typed_graph_after=graph_after,
            binaries=binary_before,controllers=states,gui_windows=gui,retained_node_count=16,
            verification=revision.stack.current_release_evidence(revision.release))
    except BaseException as exc:report['error']=repr(exc);raise
    finally:
        observer.close();monitor.close();report['finished_ns']=time.time_ns();revision.save(out/'result.json',report)
    print(json.dumps(dict(passed=True,result=ref(out/'result.json')),ensure_ascii=False))


class AttemptContext:
    """Original Session interface with an explicitly checked remote-only contract."""
    def __init__(self,revision,acceptance_ref,instruction_ref,execution_review_ref):
        self.rev=revision;self.acceptance_ref=acceptance_ref;self.instruction_ref=instruction_ref
        self.acceptance=read_ref(acceptance_ref);self.instruction=read_ref(instruction_ref)
        revision.entry.validate_instruction(self.instruction);revision.entry.validate_acceptance(self.acceptance)
        reload_ref=ref(revision.output/'reload_result.json')
        validate_acceptance_chain(acceptance_ref,self.acceptance,revision.reference,revision.output,
            revision.data['release'],revision.baseline['contract'],execution_review_ref,reload_ref,read_ref(reload_ref))
        require(self.instruction.get('maximum_attempts')==1 and self.instruction.get('automatic_retry') is False,
                'one separately recorded attempt instruction required')
        self.contract=revision.contract;self.config=revision.config;self.stack=revision.stack
        self.release_ref=revision.data['release'];self.release=revision.release;self.revision_ref=None
        for attribute,path in (('boundary','tools/grasp_attempt_boundary.py'),('finish','tools/finish_returned_grasp.py'),
            ('idle','.runtime/restore_gen62_after_handoff_20261022.py'),('health','.runtime/verify_active_remote_readiness_20261020.py'),
            ('warm','.runtime/prewarm_mode_grasp_runner_20261012.py')):
            setattr(self,attribute,load_source(path,revision.sources))
        self.remote_ref=self.acceptance['remote_startup_binding']
        self.remote=self.health.load_binding(Path(self.remote_ref['path']),self.remote_ref['sha256'])
        require(self.remote['node_identity']=={k:v for k,v in self.acceptance['nodes'][REMOTE].items() if k!='uri'}
                and self.remote['parameters']==self.config['remote_parameters'],'accepted remote binding differs')

    def validate_contract(self,manual_return=False):
        self.rev.verify_files(manual_return=manual_return)
        require(read_ref(self.acceptance_ref)==self.acceptance and read_ref(self.instruction_ref)==self.instruction,
                'attempt inputs changed')
        return self.rev.session,self.config,self.release

    def recheck(self,master,caller,manual_return=False):
        self.validate_contract(manual_return=manual_return)
        if manual_return:
            # Preserve the original Session cleanup domain: an unavailable
            # compute node cannot by itself prevent a safe manual return.
            require(self.stack.properties(self.acceptance['core_unit']) == self.acceptance['core_service']
                    and self.stack.process(master.getPid()) == self.acceptance['master_identity'],
                    'accepted core/master changed during manual return')
            for name in sorted(set(self.idle.OWNERS.values()) | {'/motion_gateway'}):
                require(self.rev.node(master,name,caller) == self.acceptance['nodes'][name],
                        'manual-return owner changed: '+name)
            return
        nodes,aliases=self.rev.graph(master,caller,self.acceptance['nodes'][REMOTE],self.acceptance['remote_service'])
        require(nodes==self.acceptance['nodes'] and aliases==self.acceptance['auxiliary_nodes'],'accepted runtime changed')
        if not manual_return:self.health.check_binding(self.remote,self.health.observe(self.remote))


def attempt(args):
    revision,_review=load_live(args)
    record=Path(os.environ['GRASP_RECORD_DIR']).absolute()
    revision.storage.validate(record,subtree=revision.storage.archive_root,expected=revision.binding)
    require(record.is_dir() and record.parent==revision.storage.archive_root,'current recorder directory required')
    ready=json.loads((record/'recorder_ready.json').read_bytes())
    require(ready['record_dir']==str(record) and type(ready['pid']) is int
            and (Path('/proc')/str(ready['pid'])).is_dir(),'current recorder not ready')
    require(not (record/'authorization.json').exists(),'record already has an attempt authorization')
    manifest=json.loads((record/'manifest.json').read_bytes());metadata=manifest['metadata']
    require(metadata['launcher']=='run_recorded_grasp.py' and metadata['recording_duration_seconds']==600.
            and metadata['owner_pid']==os.getppid() and metadata['storage']==revision.binding,
            'original 600-second SSD recorder parent required')
    revision.entry.configure_attempt_environment(record)
    context=AttemptContext(revision,dict(path=str(args.acceptance.resolve()),sha256=args.acceptance_sha256),
        dict(path=str(args.instruction.resolve()),sha256=args.instruction_sha256),_review)
    revision.save(revision.output/('attempt_claim_'+args.instruction_sha256+'.json'),
        dict(instruction=context.instruction_ref,acceptance=context.acceptance_ref,record=str(record),
             pid=os.getpid(),claimed_ns=time.time_ns(),automatic_retry=False))
    session=revision.entry.Session(context,record)
    session.report.update(runtime_revision=revision.reference,runtime_nodes_changed=True,changed_nodes=[REMOTE],
        full_restart=False,current_full_regression_passed=revision.release['full_regression_passed'])
    try:code=revision.entry.attempt_lifecycle(session)
    finally:closed=session.close()
    return code if closed else (code or 1)


def parser():
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='action',required=True)
    prep=sub.add_parser('prepare')
    for key in ('baseline','typed','regression','source-review','instruction'):
        prep.add_argument('--'+key,type=Path,required=True);prep.add_argument('--'+key+'-sha256',required=True)
    prep.add_argument('--output',type=Path,required=True);prep.add_argument('--runtime-child',required=True)
    for action in ('reload','accept','attempt'):
        q=sub.add_parser(action)
        for key in ('revision','execution-review'):
            q.add_argument('--'+key,type=Path,required=True);q.add_argument('--'+key+'-sha256',required=True)
        keys=('reload',) if action=='accept' else (('acceptance','instruction') if action=='attempt' else ())
        for key in keys:q.add_argument('--'+key,type=Path,required=True);q.add_argument('--'+key+'-sha256',required=True)
    q=sub.add_parser('child');q.add_argument('--private',type=Path,required=True);q.add_argument('--private-sha256',required=True)
    return p


def main(argv=None):
    raise RuntimeError('Abandoned incomplete pair preparation; task restart is outside the final R27 repair scope')
    args,unknown=parser().parse_known_args(argv)
    require(not unknown or (args.action=='child' and all(x.startswith('__name:=') for x in unknown)), 'unexpected CLI arguments')
    return {'prepare':prepare,'reload':reload_remote,'accept':accept,'attempt':attempt,'child':child}[args.action](args)


if __name__=='__main__':
    sys.exit(main())
