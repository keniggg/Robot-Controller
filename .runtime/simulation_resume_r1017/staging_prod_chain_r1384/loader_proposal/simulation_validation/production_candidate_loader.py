"""Hash-bound ordinary production-module candidates in isolated simulations.

No candidate is selected by default. Selection is data in the frozen isolated
source manifest, not a command or deployment channel. The only supported
candidate replaces the two reviewed mapped-contact robot modules. Its helper
is observed transparently: actual arguments, return objects and exceptions
are never replaced, and an audit failure never changes a helper's outcome.
"""
import functools
from copy import deepcopy
import hashlib
import importlib
import inspect
import json
import os
from pathlib import Path
import re
import sys
import threading

from .evidence import checked_path, digest, plain, reference, write_new
from .isolation import WORKSPACE


MANIFEST_KEY = 'production_candidate_record'
KIND = 'isolated_production_module_candidate'
POLICY = 'mapped_contact_geometry_baseline_v1'
PACKAGE = 'alicia_flexible_grasp.robot'
NAMES = ('contact_geometry_baseline', 'contact_linear_compensation')
MAX_CALL_RECORDS = 128
_ACTIVE = None
_SELECTION_CACHE = None
_SELECTION_LOCK = threading.RLock()
_INSTALL_LOCK = threading.RLock()


def _require(ok, message):
    if not ok:
        raise ValueError(message)


def _kernel():
    _require(os.environ.get('INTEGRATED_SANDBOX') == '1',
             'production candidate requires kernel isolation')
    host = os.environ.get('INTEGRATED_HOST_NET_NS')
    current = os.readlink('/proc/self/ns/net')
    _require(host and current and current != host,
             'production candidate requires a private network namespace')


def _ref(value, manifest=None):
    _require(isinstance(value, dict) and set(value) == {'path', 'sha256'},
             'production candidate requires exact path/SHA references')
    _require(isinstance(value['path'], str) and isinstance(value['sha256'], str)
             and re.fullmatch('[0-9a-f]{64}', value['sha256']) is not None,
             'canonical path and SHA256 strings required')
    preliminary = Path(value['path'])
    _require(preliminary.is_absolute() and preliminary.resolve(strict=True) == preliminary
             and preliminary.is_file(), 'canonical regular-file reference required')
    path = checked_path(value)
    _require(path.is_file(), 'production candidate reference is not a regular file')
    if manifest is not None:
        _require(manifest.get('canonical_source_sha256', {}).get(str(path)) == value['sha256'],
                 'production candidate file is not bound by this source manifest')
    return path


def _selection():
    # Selection is process-local and normally read only at construction/source
    # assertions, never at every graph update. Keep parsed immutable evidence,
    # but verify bytes again: inode/mtime alone is not source authority.
    with _SELECTION_LOCK:
        return _selection_locked()


def _selection_locked():
    global _SELECTION_CACHE
    path = os.environ.get('INTEGRATED_SOURCE_MANIFEST')
    if path is None:
        _require(_ACTIVE is None, 'active candidate source manifest disappeared')
        return None
    manifest_path = Path(path)
    _require(manifest_path.is_absolute() and manifest_path.resolve(strict=True) == manifest_path,
             'canonical isolated source manifest required')
    _require(manifest_path.stat().st_size <= 16*1024*1024,
             'bounded isolated source manifest required')
    raw = manifest_path.read_bytes()
    manifest_sha = hashlib.sha256(raw).hexdigest()
    cached = _SELECTION_CACHE
    if (cached is not None and cached['path'] == str(manifest_path)
            and cached['sha256'] == manifest_sha):
        selection = cached['selection']
        if selection is None:
            _require(_ACTIVE is None, 'active candidate selection disappeared')
            return None
        _kernel()
        for ref, bound in cached['refs']:
            _ref(ref, cached['manifest'] if bound else None)
        return selection
    manifest = json.loads(raw)
    _require(isinstance(manifest, dict)
             and isinstance(manifest.get('canonical_source_sha256', {}), dict),
             'source manifest must contain a canonical source map')
    ref = manifest.get(MANIFEST_KEY)
    if ref is None:
        _require(_ACTIVE is None, 'active candidate selection disappeared')
        _SELECTION_CACHE = dict(path=str(manifest_path), sha256=manifest_sha,
                                manifest=manifest, selection=None, refs=[])
        return None
    _kernel()
    record_path = _ref(ref, manifest)
    _require(record_path.stat().st_size <= 65536, 'bounded production candidate record required')
    record = json.loads(record_path.read_bytes())
    expected = {'schema', 'kind', 'policy', 'candidate_root', 'modules',
                'original_sources', 'patch', 'targeted_checks',
                'hardware_connected', 'production_applied'}
    _require(isinstance(record, dict) and set(record) == expected
             and type(record['schema']) is int and record['schema'] == 1
             and record['kind'] == KIND and record['policy'] == POLICY
             and record['hardware_connected'] is False and record['production_applied'] is False,
             'unsupported or out-of-scope production candidate record')
    _require(isinstance(record['candidate_root'], str) and isinstance(record['modules'], dict),
             'candidate root and module map have invalid types')
    root = Path(record['candidate_root'])
    _require(root.is_absolute() and root.resolve(strict=True) == root
             and (WORKSPACE/'.runtime') in root.parents,
             'candidate root must be a canonical reviewed workspace runtime directory')
    robot = root/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot'
    _require(set(record['modules']) == {PACKAGE+'.'+n for n in NAMES},
             'only the two declared mapped-contact modules may be substituted')
    modules = {}
    for name in NAMES:
        full = PACKAGE+'.'+name
        path = _ref(record['modules'][full], manifest)
        _require(path == robot/(name+'.py'), 'candidate module path differs from its fixed role')
        modules[full] = dict(record['modules'][full])
    original = WORKSPACE/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/contact_linear_compensation.py'
    originals = record['original_sources']
    _require(isinstance(originals, dict) and set(originals) == {str(original)},
             'one retained original contact-linear source must be declared')
    _ref(dict(path=str(original), sha256=originals[str(original)]), manifest)
    _ref(record['patch'])
    checks_path = _ref(record['targeted_checks'])
    _require(checks_path.stat().st_size <= 8*1024*1024,
             'bounded candidate directed checks required')
    checks = json.loads(checks_path.read_bytes())
    _require(checks.get('all_passed') is True and checks.get('exact_collected_test_coverage') is True
             and type(checks.get('total_collected')) is int and checks['total_collected'] > 0
             and checks['total_collected'] == checks.get('total_executed')
             and all(checks.get(k) == 0 for k in ('total_failures', 'total_errors', 'total_skipped'))
             and checks.get('candidate_patch_applied') is False
             and checks.get('production_deployed') is False,
             'complete source-bound candidate directed checks required')
    criteria_path = _ref(checks['criteria'])
    _require(criteria_path.stat().st_size <= 8*1024*1024,
             'bounded candidate directed-check criteria required')
    criteria = json.loads(criteria_path.read_bytes())
    _require(criteria.get('candidate_patch') == record['patch'], 'checks bind another production patch')
    for bound in modules.values():
        _require(criteria.get('candidate_sources', {}).get(bound['path']) == bound['sha256'],
                 'candidate module bytes differ from the directed checks')
    executed = [r for r in checks.get('records', []) if r.get('stage') == 'run']
    _require(executed and all(r.get('complete') is True and r.get('isolation', {}).get('passed') is True
             and r.get('modules') == {n: modules[PACKAGE+'.'+n] for n in NAMES} for r in executed),
             'directed checks did not actually import both candidate modules')
    loader_ref = reference(__file__)
    _require(manifest.get('canonical_source_sha256', {}).get(loader_ref['path']) == loader_ref['sha256'],
             'candidate loader must bind this frozen source manifest')
    selection = dict(record_ref=dict(ref), record=record, modules=modules,
                original=dict(path=str(original), sha256=originals[str(original)]),
                loader_ref=loader_ref, robot=robot)
    refs = [(dict(ref), True), (selection['original'], True), (loader_ref, True)]
    refs += [(value, True) for value in modules.values()]
    refs += [(record['patch'], False), (record['targeted_checks'], False), (checks['criteria'], False)]
    _SELECTION_CACHE = dict(path=str(manifest_path), sha256=manifest_sha,
                            manifest=manifest, selection=selection, refs=refs)
    return selection


def selected():
    """Read-only preflight; does not import or replace a production module."""
    value = _selection()
    return value is not None


def _snapshot(arguments):
    context = arguments['context']
    trajectory = arguments['trajectory']
    sample = arguments['sample']
    domain = arguments['reference_domain']
    node = arguments['node']
    model = getattr(context.get('physical_reference_episode'), 'model', None)
    joint = trajectory.joint_trajectory
    from alicia_flexible_grasp.robot.observation_path_guard import wire_digest
    key = 'accepted_positions_rad' if domain == 'physical' else 'sdk_positions_rad'
    return dict(reference_domain=domain, trajectory_sha256=wire_digest(trajectory),
        sample_sha256=digest(sample), source_bias_sha256=getattr(model, 'digest', None),
        binding_id=getattr(model, 'binding_id', None), epoch_ns=getattr(model, 'epoch_ns', None),
        context_epoch_ns=context.get('epoch'), live_control_epoch_ns=getattr(node, '_control_reference_epoch_ns', None),
        joint_names=list(joint.joint_names), first_waypoint_positions=plain(joint.points[0].positions),
        first_waypoint_velocities=plain(joint.points[0].velocities),
        first_waypoint_accelerations=plain(joint.points[0].accelerations),
        frozen_source_start=plain(sample[key]), original_start_tolerance_rad=1e-9,
        source_stamps={k: plain(v) for k, v in sample.items()
                       if 'stamp' in k or k.endswith('_ns') or k.endswith('_sec')},
        provider='_observation_reference_for_domain')


def _hold(value):
    return dict(hold={k: plain(getattr(value, k)) for k in ('positions', 'velocities', 'accelerations')},
        provider_metadata={k: plain(getattr(value, k)) for k in (
            'controller_stamp_sec', 'sdk_stamp_sec', 'reference_domain', 'physical_positions',
            'physical_binding_id', 'source_bias_sha256') if hasattr(value, k)})


def _atomic(path, value):
    data = (json.dumps(plain(value), sort_keys=True, indent=2, allow_nan=False)+'\n').encode()
    temporary = path.with_name('.'+path.name+'.tmp')
    with temporary.open('wb') as stream:
        stream.write(data)
    os.replace(temporary, path)
    _require(path.read_bytes() == data, 'candidate audit readback differs')


class _Audit:
    def __init__(self, binding, original):
        root = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
        _require(root.is_absolute() and root.resolve(strict=True) == root,
                 'candidate audit requires the actual isolated output root')
        self.root = root/'production_candidate_calls'/str(os.getpid())
        self.root.mkdir(parents=True)
        self.binding = binding
        self.original = original
        self.signature = inspect.signature(original)
        self.lock = threading.RLock()
        self.calls = self.recorded = self.successful = self.rejected = 0
        self.completed = 0
        self.errors = []
        self.import_ref = None

    def seal_import(self):
        original = self.original
        binding = self.binding
        self.import_ref = write_new(self.root/'import.json', dict(schema=1,
            kind='actual_production_candidate_import', pid=os.getpid(), **binding,
            original_function_code_filename=original.__code__.co_filename,
            original_function_source_sha256=hashlib.sha256(inspect.getsource(original).encode()).hexdigest(),
            actual_helper_module=original.__module__, maximum_call_records=MAX_CALL_RECORDS,
            import_is_not_execution_proof=True, observer_modifies_arguments=False))
        self._summary()

    def status(self):
        with self.lock:
            return dict(schema=1, kind='transparent_production_candidate_call_summary',
                pid=os.getpid(), record=self.binding['record'], import_receipt=self.import_ref,
                calls_seen=self.calls, recorded_calls=self.recorded,
                completed_calls=self.completed, inflight_calls=self.calls-self.completed,
                successful_calls=self.successful, rejected_calls=self.rejected,
                maximum_call_records=MAX_CALL_RECORDS, overflow=self.calls > MAX_CALL_RECORDS,
                audit_errors=list(self.errors), audit_error=bool(self.errors),
                complete=(self.calls <= MAX_CALL_RECORDS and not self.errors
                    and self.calls == self.completed == self.recorded
                    and self.successful+self.rejected == self.completed))

    def _summary(self):
        _atomic(self.root/'summary.json', self.status())

    def _error(self, exc):
        with self.lock:
            if len(self.errors) < 16:
                self.errors.append(dict(type=type(exc).__name__, message=str(exc)[:1000]))

    def _diagnostic(self, row, name, exc):
        row[name] = dict(type=type(exc).__name__, message=str(exc)[:1000])
        self._error(exc)

    def wrap(self):
        audit = self
        original = self.original

        @functools.wraps(original)
        def observed(*args, **kwargs):
            with audit.lock:
                audit.calls += 1
                sequence = audit.calls
                try:
                    audit._summary()
                except BaseException as diagnostic:
                    audit._error(diagnostic)
            row = dict(schema=1, kind='transparent_production_candidate_call',
                pid=os.getpid(), thread_id=threading.get_ident(), call_sequence=sequence,
                record=audit.binding['record'], observer_source=audit.binding['loader_source'],
                callee_source=audit.binding['actual_module_sources'][PACKAGE+'.contact_geometry_baseline'],
                original_function_code_filename=original.__code__.co_filename,
                original_invocations=0, accepted=False, observer_modified_arguments=False,
                returned_value_is_original_result=False, same_exception_rethrown=False,
                trajectory_modified=None, sample_modified=None, source_timestamps_changed=None)
            arguments = before = None
            try:
                arguments = audit.signature.bind(*args, **kwargs).arguments
                before = _snapshot(arguments)
                row.update(before)
            except BaseException as diagnostic:
                audit._diagnostic(row, 'before_snapshot_error', diagnostic)
            try:
                row['original_invocations'] = 1
                result = original(*args, **kwargs)
                row.update(accepted=True, returned_value_is_original_result=True)
                try:
                    row.update(_hold(result))
                except BaseException as diagnostic:
                    audit._diagnostic(row, 'hold_snapshot_error', diagnostic)
                return result
            except BaseException as exc:
                row.update(exception_type=type(exc).__name__, exception_module=type(exc).__module__,
                           reason=str(exc)[:2000], same_exception_rethrown=True)
                raise
            finally:
                try:
                    if arguments is not None:
                        try:
                            after = _snapshot(arguments)
                            row['after'] = after
                            if before is not None:
                                row.update(trajectory_modified=before['trajectory_sha256'] != after['trajectory_sha256'],
                                    sample_modified=before['sample_sha256'] != after['sample_sha256'],
                                    source_timestamps_changed=before['source_stamps'] != after['source_stamps'])
                        except BaseException as diagnostic:
                            audit._diagnostic(row, 'after_snapshot_error', diagnostic)
                    with audit.lock:
                        audit.completed += 1
                        audit.successful += int(row['accepted'])
                        audit.rejected += int(not row['accepted'])
                        if sequence <= MAX_CALL_RECORDS:
                            write_new(audit.root/('call_%06d.json'%sequence), row)
                            audit.recorded += 1
                        audit._summary()
                except BaseException as diagnostic:
                    with audit.lock:
                        audit._error(diagnostic)
                        try:
                            audit._summary()
                        except BaseException as summary_error:
                            audit._error(summary_error)
        return observed


def _verify_active(selection):
    _require(_ACTIVE is not None and selection['record_ref'] == _ACTIVE['binding']['record'],
             'candidate record changed within this process')
    _require(_ACTIVE['binding']['actual_module_sources'] == selection['modules']
             and _ACTIVE['binding']['loader_source'] == selection['loader_ref']
             and _ACTIVE['binding']['retained_original_mixin'] == selection['original'],
             'active candidate binding was changed')
    for name in NAMES:
        full = PACKAGE+'.'+name
        module = sys.modules.get(full)
        _require(module is not None and reference(module.__file__) == selection['modules'][full],
                 'candidate module identity changed: '+full)
    helper = sys.modules[PACKAGE+'.contact_geometry_baseline']
    mixin = sys.modules[PACKAGE+'.contact_linear_compensation']
    _require(helper.geometry_baseline is _ACTIVE['observed']
             and mixin.geometry_baseline is _ACTIVE['observed']
             and _ACTIVE['observed'].__wrapped__ is _ACTIVE['original']
             and _ACTIVE['original'].__code__ is _ACTIVE['original_code']
             and mixin.ContactLinearCompensationGateway._handle_contact_linear is _ACTIVE['handler']
             and _ACTIVE['handler'].__code__ is _ACTIVE['handler_code'],
             'candidate helper or observation wrapper was replaced')
    return deepcopy(_ACTIVE['binding'])


def install_from_manifest():
    """Default-off, once per isolated process; import only the two fixed roles."""
    with _INSTALL_LOCK:
        return _install_locked()


def _install_locked():
    global _ACTIVE
    selection = _selection()
    if selection is None:
        return None
    if _ACTIVE is not None:
        return _verify_active(selection)
    for name in NAMES:
        _require(PACKAGE+'.'+name not in sys.modules,
                 'production candidate must load before either original robot module')
    package = importlib.import_module(PACKAGE)
    package.__path__.insert(0, str(selection['robot']))
    helper = importlib.import_module(PACKAGE+'.contact_geometry_baseline')
    _require(reference(helper.__file__) == selection['modules'][PACKAGE+'.contact_geometry_baseline'],
             'helper import bypassed candidate source')
    original = helper.geometry_baseline
    _require(Path(original.__code__.co_filename).resolve(strict=True)
             == Path(selection['modules'][PACKAGE+'.contact_geometry_baseline']['path']),
             'candidate helper code filename differs')
    binding = dict(policy=POLICY, record=selection['record_ref'],
        actual_module_sources=selection['modules'], retained_original_mixin=selection['original'],
        loader_source=selection['loader_ref'])
    audit = _Audit(binding, original)
    observed = audit.wrap()
    helper.geometry_baseline = observed
    mixin = importlib.import_module(PACKAGE+'.contact_linear_compensation')
    _require(reference(mixin.__file__) == selection['modules'][PACKAGE+'.contact_linear_compensation'],
             'mixin import bypassed candidate source')
    handler = mixin.ContactLinearCompensationGateway._handle_contact_linear
    _require(Path(handler.__code__.co_filename).resolve(strict=True)
             == Path(selection['modules'][PACKAGE+'.contact_linear_compensation']['path']),
             'candidate handler code filename differs')
    audit.seal_import()
    _ACTIVE = dict(binding=binding, audit=audit, observed=observed, original=original,
                   original_code=original.__code__, handler=handler, handler_code=handler.__code__)
    return _verify_active(selection)


def source_bindings():
    selection = _selection()
    if selection is None:
        return {}
    binding = _verify_active(selection)
    refs = [binding['record'], binding['loader_source'], *binding['actual_module_sources'].values()]
    return {r['path']: r['sha256'] for r in refs}


def assert_current(expected):
    actual = install_from_manifest()
    _require(actual == expected, 'production candidate selection or active modules changed')


def audit_status():
    return _ACTIVE['audit'].status() if _ACTIVE is not None else None


def import_receipt():
    return dict(_ACTIVE['audit'].import_ref) if _ACTIVE is not None else None


def verify_gateway(node):
    if _ACTIVE is None:
        return None
    _verify_active(_selection())
    module = sys.modules[PACKAGE+'.contact_linear_compensation']
    actual = getattr(node._handle_contact_linear, '__func__', None)
    _require(actual is module.ContactLinearCompensationGateway._handle_contact_linear,
             'gateway did not inherit the actual candidate contact-linear handler')
    _require(actual.__globals__.get('geometry_baseline') is _ACTIVE['observed'],
             'gateway candidate handler captured another baseline helper')
    return dict(handler_module=actual.__module__, handler_code_filename=actual.__code__.co_filename,
                source=_ACTIVE['binding']['actual_module_sources'][PACKAGE+'.contact_linear_compensation'],
                helper_is_observed_production_function=actual.__globals__.get('geometry_baseline') is _ACTIVE['observed'])
