"""Import-only entry checks with frozen fake modules; no ROS or SDK access."""
import hashlib
import importlib.machinery
import importlib.util
import json
import os
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace

import pytest


ENTRY = Path(__file__).resolve().parents[2] / 'depth_stage_camera_entry_20261022.py'
spec = importlib.util.spec_from_file_location('_depth_stage_camera_entry_test', ENTRY)
entry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(entry)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def test_changed_plan_is_rejected_before_decoding_or_exec(tmp_path):
    path = tmp_path / 'plan.json'
    path.write_bytes(b'{}')
    with pytest.raises(RuntimeError, match='startup source changed'):
        entry.read_verified(path, digest(b'{"changed":true}'))


def test_platform_system_import_uses_kernel_fields_without_uname_subprocess(monkeypatch):
    import platform
    monkeypatch.setattr(platform, '_uname_cache', None)
    def forbidden(*args, **kwargs):
        raise AssertionError('platform import spawned uname')
    monkeypatch.setattr(platform, '_syscmd_uname', forbidden)
    result = entry._prime_preflight_platform()
    assert result == dict(source='os.uname', cache_primed=True, processor_queried=False)
    assert platform.system() == os.uname().sysname
    assert platform.uname()[:5] == tuple(os.uname())
    if 'processor' in platform.uname_result._fields:
        assert platform.uname().processor == ''


@pytest.mark.parametrize('production', [False, True])
def test_preflight_flag_survives_exact_original_environment_reexec(tmp_path, monkeypatch, production):
    plan = dict(environment={'CAMERA_ORIGINAL': 'value', 'PYTHONPATH': '/original/path'},
                cwd='/original/cwd', interpreter='/original/python3',
                output=str(tmp_path / 'session'), sources={})
    path = tmp_path / 'plan.json'
    path.write_text(json.dumps(plan))
    calls = []
    monkeypatch.setattr(entry.os, 'chdir', lambda cwd:calls.append(('cwd', cwd)))
    class ExecReached(Exception):
        pass
    def execve(executable, arguments, environment):
        calls.append(('exec', executable, arguments, environment))
        raise ExecReached()
    monkeypatch.setattr(entry.os, 'execve', execve)
    argv = [str(ENTRY), '--plan', str(path), '--sha256', digest(path.read_bytes()),
            '--preflight-only'] + (['--production'] if production else [])
    monkeypatch.setattr(sys, 'argv', argv)
    with pytest.raises(ExecReached):
        entry.main()
    assert calls[0] == ('cwd', '/original/cwd')
    _, executable, arguments, environment = calls[1]
    assert executable == '/original/python3'
    assert arguments[:3] == ['/original/python3', '-B', str(ENTRY)]
    assert arguments.count('--restored') == arguments.count('--preflight-only') == 1
    assert ('--production' in arguments) is production
    assert environment == dict(plan['environment'], PYTHONDONTWRITEBYTECODE='1',
        ROS_LOG_DIR=str(tmp_path / 'session' / ('restored' if production else 'probe') / 'ros'))
    assert not (tmp_path / 'session').exists()


def fake_imports(tmp_path, monkeypatch, *, relay=False):
    modules = {name:ModuleType(name) for name in
               ('rospy', 'cv_bridge', 'numpy', 'cv2', 'pyrealsense2',
                'alicia_flexible_grasp.vision.realsense_manager')}
    class NeverConstruct:
        def __init__(self, *args, **kwargs):
            raise AssertionError('preflight constructed an owner or SDK object')
    manager = modules['alicia_flexible_grasp.vision.realsense_manager']
    manager.RealSenseManager = type('RealSenseManager', (NeverConstruct,), {})
    modules['cv_bridge'].CvBridge = type('CvBridge', (NeverConstruct,), {})
    modules['rospy'].core = SimpleNamespace(is_initialized=lambda:False)
    sdk = modules['pyrealsense2']
    sdk.__file__ = '/fake_sdk/pyrealsense2' + importlib.machinery.EXTENSION_SUFFIXES[0]
    sdk.__spec__ = importlib.util.spec_from_loader('pyrealsense2',
        importlib.machinery.ExtensionFileLoader('pyrealsense2', sdk.__file__))
    for name in entry.SDK_BINDINGS:
        setattr(sdk, name, type(name, (NeverConstruct,), {'__module__': 'pyrealsense2'}))
    for name, module in modules.items():
        module.__version__ = 'fake-test-version'
        monkeypatch.setitem(sys.modules, name, module)
    real_import = entry.importlib.import_module
    monkeypatch.setattr(entry.importlib, 'import_module',
        lambda name:modules[name] if name in modules else real_import(name))
    source = ("if __name__ == '__main__':\n"
              "    raise AssertionError('camera main invoked')\n"
              "from alicia_flexible_grasp.vision.realsense_manager import RealSenseManager\n"
              "from cv_bridge import CvBridge\n")
    if relay:
        source = "context = {'__name__': __name__}\nexec("+repr(source)+", context)\n"
    path = tmp_path / 'camera_entry.py'
    path.write_text(source)
    return dict(entry=str(path)), SimpleNamespace(production=False, sha256='test-plan'), modules


@pytest.mark.parametrize('relay', [False, True])
def test_actual_entry_is_imported_with_non_main_name_without_constructing_any_owner(
        tmp_path, monkeypatch, relay):
    plan, args, modules = fake_imports(tmp_path, monkeypatch, relay=relay)
    report = entry._preflight_report(plan, args, [], [])
    assert report['ok'] and report['preflight_only']
    assert report['ROS_initialized'] is report['probe_created'] is False
    assert report['SDK_objects_replaced'] is False
    assert set(report['sdk_bindings']) == set(entry.SDK_BINDINGS)
    assert report['modules']['pyrealsense2']['file'] == modules['pyrealsense2'].__file__


@pytest.mark.parametrize('problem, message', [
    ('SDK_proxy', 'original native class'),
    ('ROS_initialized', 'initialized ROS or a probe'),
    ('bridge_missing', 'active CvBridge'),
    ('manager_mismatch', 'different manager class'),
    ('probe_created', 'initialized ROS or a probe'),
    ('blocked_io', 'blocked side effect'),
])
def test_preflight_rejects_import_mismatch_or_side_effects(tmp_path, monkeypatch, problem, message):
    plan, args, modules = fake_imports(tmp_path, monkeypatch)
    probes, denied = [], []
    if problem == 'SDK_proxy':
        modules['pyrealsense2'].pipeline = lambda:None
    elif problem == 'ROS_initialized':
        modules['rospy'].core.is_initialized = lambda:True
    elif problem == 'bridge_missing':
        path = Path(plan['entry'])
        path.write_text(path.read_text()+'\nCvBridge = None\n')
    elif problem == 'manager_mismatch':
        path = Path(plan['entry'])
        path.write_text(path.read_text()+'\nRealSenseManager = object\n')
    elif problem == 'probe_created':
        probes.append(object())
    else:
        denied.append(dict(event='socket.connect', reason='socket.connect'))
    with pytest.raises(RuntimeError, match=message):
        entry._preflight_report(plan, args, probes, denied)


@pytest.mark.parametrize('event, arguments', [
    ('socket.connect', (object(), ('localhost', 11311))),
    ('subprocess.Popen', ('must-not-run', [], None, None)),
    ('open', ('/dev/video0', 'r', os.O_RDONLY)),
    ('open', ('/tmp/must-not-write', 'w', os.O_WRONLY | os.O_CREAT)),
])
def test_preflight_guard_blocks_side_effects_without_replacing_sdk(monkeypatch, event, arguments):
    installed = []
    monkeypatch.setattr(sys, 'addaudithook', installed.append)
    denied = entry._install_preflight_guard()
    assert len(installed) == 1
    installed[0]('open', ('/fake_sdk/module.so', 'r', os.O_RDONLY))
    with pytest.raises(RuntimeError, match='preflight blocked'):
        installed[0](event, arguments)
    assert len(denied) == 1 and denied[0]['event'] == event
