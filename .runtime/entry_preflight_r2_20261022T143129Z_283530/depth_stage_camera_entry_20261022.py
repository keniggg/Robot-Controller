"""Verified diagnostic overlay for the existing camera entry; no SDK proxies."""
import argparse
import hashlib
import importlib
import importlib.machinery
import json
import os
from pathlib import Path
import runpy
import sys
import time
import types


SDK_BINDINGS = ('pipeline', 'context', 'config', 'align', 'spatial_filter',
                'temporal_filter', 'hole_filling_filter')


def read_verified(path, digest):
    data = Path(path).read_bytes()
    if hashlib.sha256(data).hexdigest() != digest:
        raise RuntimeError('startup source changed: ' + str(path))
    return data


def _module_record(module):
    return dict(file=getattr(module, '__file__', None),
                version=getattr(module, '__version__', None))


def _native_sdk_bindings(sdk):
    """Inspect the loaded extension classes without constructing SDK objects."""
    records = {}
    for name in SDK_BINDINGS:
        value = getattr(sdk, name)
        origin = sys.modules.get(getattr(value, '__module__', ''))
        spec = getattr(origin, '__spec__', None)
        filename = getattr(origin, '__file__', '') or ''
        if (not isinstance(value, type)
                or not isinstance(getattr(spec, 'loader', None),
                                  importlib.machinery.ExtensionFileLoader)
                or not any(filename.endswith(suffix)
                           for suffix in importlib.machinery.EXTENSION_SUFFIXES)
                or getattr(origin, name, None) is not value):
            raise RuntimeError('SDK binding is not an original native class: '+name)
        records[name] = dict(module=value.__module__, file=filename)
    return records


def _install_preflight_guard():
    """Reject Python-level I/O side effects; keep every SDK object unmodified."""
    denied = []
    def guard(event, args):
        reason = None
        if event.startswith(('socket.connect', 'socket.bind', 'subprocess.Popen',
                             'os.system', 'os.fork', 'os.exec')):
            reason = event
        if event == 'open':
            name, mode, flags = args
            if (isinstance(name, str) and name.startswith('/dev/')
                    and name not in ('/dev/null', '/dev/urandom', '/dev/random')):
                reason = 'device open'
            if ((flags or 0) & (os.O_WRONLY | os.O_RDWR | os.O_CREAT |
                               os.O_TRUNC | os.O_APPEND)) and name != '/dev/null':
                reason = 'file write'
        if reason is not None:
            denied.append(dict(event=event, reason=reason))
            raise RuntimeError('import-only preflight blocked '+reason)
    sys.addaudithook(guard)
    return denied


def _prime_preflight_platform():
    # Python 3.8 eagerly runs `uname -p` even for platform.system(), which
    # rosgraph calls during import. Supply the same kernel fields by syscall;
    # leave processor unknown instead of allowing any child process.
    import platform
    primed = getattr(platform, '_uname_cache', None) is None
    if primed:
        values = tuple(os.uname())
        if 'processor' in platform.uname_result._fields:
            values += ('',)
        platform._uname_cache = platform.uname_result(*values)
    return dict(source='os.uname' if primed else 'existing_platform_cache',
                cache_primed=primed, processor_queried=False)


def _preflight_report(plan, args, probe_instances, denied, platform_cache=None):
    # The generated catkin relay propagates this non-main name to the actual
    # source. It imports the same camera module without invoking main().
    namespace = runpy.run_path(plan['entry'], run_name='_depth_stage_import_preflight')
    camera = namespace.get('context', namespace)
    modules = {name: importlib.import_module(name) for name in
               ('rospy', 'cv_bridge', 'numpy', 'cv2', 'pyrealsense2',
                'alicia_flexible_grasp.vision.realsense_manager')}
    manager = modules['alicia_flexible_grasp.vision.realsense_manager']
    if camera.get('RealSenseManager') is not manager.RealSenseManager:
        raise RuntimeError('camera entry imported a different manager class')
    if camera.get('CvBridge') is not modules['cv_bridge'].CvBridge:
        raise RuntimeError('camera entry did not import the active CvBridge')
    if modules['rospy'].core.is_initialized() or probe_instances:
        raise RuntimeError('preflight unexpectedly initialized ROS or a probe')
    bindings = _native_sdk_bindings(modules['pyrealsense2'])
    if denied:
        raise RuntimeError('an import attempted a blocked side effect')
    return dict(schema=1, ok=True, preflight_only=True,
        recorded_ns=time.time_ns(), pid=os.getpid(),
        phase='restored' if args.production else 'probe',
        plan_sha256=args.sha256, interpreter=sys.executable,
        cwd=os.getcwd(), sys_path=list(sys.path),
        exact_environment_restored=True,
        modules={name:_module_record(module) for name,module in modules.items()},
        sdk_bindings=bindings, SDK_objects_replaced=False,
        platform_cache=platform_cache,
        ROS_initialized=False, probe_created=False, denied=denied,
        scope='Imports and native binding identity only; no SDK device/context/pipeline constructed')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--plan', required=True)
    parser.add_argument('--sha256', required=True)
    parser.add_argument('--restored', action='store_true')
    parser.add_argument('--production', action='store_true')
    parser.add_argument('--preflight-only', action='store_true')
    args = parser.parse_args()
    plan = json.loads(read_verified(args.plan, args.sha256))
    for path, digest in plan['sources'].items():
        read_verified(path, digest)
    phase = 'restored' if args.production else 'probe'
    env = dict(plan['environment'])
    out = Path(plan['output']) / phase
    env['ROS_LOG_DIR'] = str(out / 'ros')
    env['PYTHONDONTWRITEBYTECODE'] = '1'
    if not args.restored:
        os.chdir(plan['cwd'])
        os.execve(plan['interpreter'], [plan['interpreter'], '-B', __file__,
            '--plan', args.plan, '--sha256', args.sha256, '--restored',
            *(['--production'] if args.production else []),
            *(['--preflight-only'] if args.preflight_only else [])], env)
    if dict(os.environ) != env or os.getcwd() != plan['cwd']:
        raise RuntimeError('camera environment/cwd restoration differs')
    sys.path[0] = str(Path(plan['entry']).parent)
    platform_cache = _prime_preflight_platform() if args.preflight_only else None
    denied = _install_preflight_guard() if args.preflight_only else None
    probe_instances = []
    if not args.production:
        import alicia_flexible_grasp.vision
        def preload(name, path):
            source = read_verified(path, plan['sources'][path])
            module = types.ModuleType(name)
            module.__file__, module.__package__ = path, name.rpartition('.')[0]
            sys.modules[name] = module
            exec(compile(source, path, 'exec'), module.__dict__)
            return module
        manager = preload('alicia_flexible_grasp.vision.realsense_manager', plan['manager'])
        probe_module = preload('alicia_flexible_grasp.vision.depth_stage_probe', plan['probe_module'])
        original_read = manager.RealSenseManager.read
        def read_with_finite_probe(owner):
            # Start the warmup at the first actual read, after SDK startup and
            # preset selection. Only the first manager instance may capture.
            if not getattr(owner, '_finite_stage_probe_considered', False):
                owner._finite_stage_probe_considered = True
                if not probe_instances:
                    try:
                        preset_snapshot = {}
                        preset = getattr(owner, 'mode_depth_preset', None)
                        if preset is not None:
                            try:
                                preset_snapshot['advanced_settings'] = json.loads(preset.advanced.serialize_json())
                            except Exception as exc:
                                preset_snapshot['advanced_settings_unavailable'] = repr(exc)
                            preset_snapshot['sensor_options'] = {}
                            for key in ('visual_preset','enable_auto_exposure','exposure','gain','power_line_frequency'):
                                try:
                                    option = getattr(owner.rs.option, key)
                                    if preset.sensor.supports(option):
                                        preset_snapshot['sensor_options'][key] = preset.sensor.get_option(option)
                                except Exception as exc:
                                    preset_snapshot['sensor_options'][key] = dict(unavailable=repr(exc))
                        probe = probe_module.DepthStageProbe(out / 'capture',
                            frame_limit=10, seconds=30., warmup_sec=5.,
                            owner_metadata=dict(plan_sha256=args.sha256, pid=os.getpid(),
                                sources=plan['sources'], preset_snapshot=preset_snapshot))
                        probe_instances.append(probe)
                        owner.depth_stage_probe = probe
                    except Exception as exc:
                        # Diagnostic setup cannot become an acquisition error.
                        print('Finite depth diagnostic setup failed: '+repr(exc), file=sys.stderr, flush=True)
            return original_read(owner)
        manager.RealSenseManager.read = read_with_finite_probe
    if args.preflight_only:
        try:
            report = _preflight_report(plan, args, probe_instances, denied, platform_cache)
        except Exception as exc:
            report = dict(schema=1, ok=False, preflight_only=True,
                phase=phase, plan_sha256=args.sha256,
                error=type(exc).__name__+': '+str(exc), denied=denied)
        print(json.dumps(report, ensure_ascii=False, sort_keys=True), flush=True)
        return 0 if report['ok'] else 1
    receipt = dict(recorded_ns=time.time_ns(), pid=os.getpid(), phase=phase,
        plan_sha256=args.sha256, sources=plan['sources'], exact_environment_restored=True,
        SDK_objects_replaced=False, memory_attestation=False, preset_changed=False)
    (out / 'source_start.json').write_text(json.dumps(receipt, ensure_ascii=False, indent=2)+'\n')
    tail = [a for a in plan['ros_args'] if not a.startswith('__log:=')]
    tail.append('__log:='+str(out/'camera.ros.log'))
    sys.argv = [plan['entry'], *tail]
    try:
        runpy.run_path(plan['entry'], run_name='__main__')
    finally:
        for probe in probe_instances:
            probe.close(timeout=2.)


if __name__ == '__main__':
    sys.exit(main())
