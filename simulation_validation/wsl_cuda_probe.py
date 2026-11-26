"""One bounded, offline WSL CUDA qualification; never a robot/server launcher.

Run from the existing grasp6d118 environment. Default is a read-only plan.
The GPU path uses the original CUDA extension, network, weights and server
pre/postprocessing. There is no CPU fallback and no MuJoCo/ROS/device client.
"""
import argparse
import ctypes
import errno
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def digest(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda:stream.read(1024*1024),b''):h.update(block)
    return h.hexdigest()


def save(path,value):
    raw=(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n').encode()
    with Path(path).open('xb') as stream:stream.write(raw)
    if Path(path).read_bytes()!=raw:raise IOError('result readback differs')


def load_bundle(root):
    root=Path(root).resolve(strict=True)
    manifest=json.loads((root/'gpu_probe_manifest.json').read_bytes())
    if (manifest.get('schema')!=1 or manifest.get('kind')!='isolated_original_cuda_probe'
            or manifest.get('cpu_fallback') is not False
            or manifest.get('physical_simulation') is not False):
        raise ValueError('unexpected CUDA probe contract')
    required={'wsl_cuda_probe.py','original/graspnet_baseline_server.py','checkpoint-rs.tar',
        'input/request.json','input/source.json'}
    if not required<=set(manifest.get('files',{})):
        raise ValueError('required source/input file is not hash-bound')
    for name,sha in manifest['files'].items():
        entry=root/name;path=entry.resolve(strict=True)
        if Path(name).is_absolute() or root not in path.parents or entry.is_symlink():
            raise ValueError('bundle path escapes its root')
        if digest(path)!=sha:raise ValueError('bundle digest differs: '+name)
    payload=json.loads((root/'input/request.json').read_bytes())
    source=json.loads((root/'input/source.json').read_bytes())
    if (type(payload.get('request_id')) is not int or payload['request_id']<=0
            or payload.get('snapshot_stamp_sec')!=source['stamp_ns']/1e9
            or payload.get('stamp_sec')!=payload['snapshot_stamp_sec']
            or payload.get('max_gripper_width_m')!=.05
            or payload.get('candidate_width_tolerance_m')!=0.):
        raise ValueError('input correlation/timestamp/gripper contract differs')
    if (manifest['checkpoint_sha256']!=digest(root/'checkpoint-rs.tar')
            or manifest['num_points']!=12000 or manifest['sampling_seed']!=0):
        raise ValueError('unexpected frozen source configuration')
    return manifest,payload,source


def offline_guard():
    """Kernel network denial, retained for the inference process lifetime."""
    libc=ctypes.CDLL(None,use_errno=True)
    if libc.prctl(38,1,0,0,0)!=0:raise RuntimeError('no_new_privs unavailable')
    lib=ctypes.CDLL('libseccomp.so.2',use_errno=True)
    lib.seccomp_init.argtypes=[ctypes.c_uint32];lib.seccomp_init.restype=ctypes.c_void_p
    lib.seccomp_syscall_resolve_name.argtypes=[ctypes.c_char_p];lib.seccomp_syscall_resolve_name.restype=ctypes.c_int
    lib.seccomp_rule_add.argtypes=[ctypes.c_void_p,ctypes.c_uint32,ctypes.c_int,ctypes.c_uint]
    lib.seccomp_load.argtypes=[ctypes.c_void_p];lib.seccomp_release.argtypes=[ctypes.c_void_p]
    context=lib.seccomp_init(0x7fff0000)
    if not context:raise RuntimeError('seccomp init failed')
    denied=('socket','socketpair','connect','bind','listen','accept','accept4',
        'sendto','sendmsg','sendmmsg','setns','unshare','mount','umount2','ptrace',
        'process_vm_writev','bpf','io_uring_setup')
    try:
        for name in denied:
            number=lib.seccomp_syscall_resolve_name(name.encode())
            if number>=0 and lib.seccomp_rule_add(context,0x50000|errno.EPERM,number,0)!=0:
                raise RuntimeError('seccomp rule failed: '+name)
        if lib.seccomp_load(context)!=0:raise RuntimeError('seccomp load failed')
    finally:lib.seccomp_release(context)
    forbidden=('rospy','roslaunch','roslib','serial','pyrealsense2','mujoco','pybullet')
    def audit(event,args):
        if event=='import' and args and str(args[0]).split('.')[0] in forbidden:
            raise RuntimeError('hardware/physics module forbidden in CUDA predictor')
        if event=='open' and args and isinstance(args[0],(str,bytes)):
            name=os.fsdecode(args[0])
            if name.startswith(('/dev/tty','/dev/video','/dev/serial','/dev/alicia','/dev/hidraw')):
                raise RuntimeError('robot/camera device access forbidden')
    sys.addaudithook(audit)
    return dict(network_syscalls_denied=list(denied),robot_camera_physics_imports_forbidden=list(forbidden))


def command_report(argv):
    try:
        result=subprocess.run(argv,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
            timeout=5.,text=True,check=False)
        return dict(argv=argv,returncode=result.returncode,output=result.stdout[:12000])
    except (OSError,subprocess.TimeoutExpired) as exc:
        return dict(argv=argv,error=type(exc).__name__+': '+str(exc))


def child(root,out):
    started=time.monotonic();report=dict(schema=1,physical_simulation=False,
        real_mj_step_calls=0,complete_task_trials=0,full_task_success=None,
        hardware_connected=False,production_service_contacted=False,cpu_fallback=False)
    try:
        manifest,payload,source=load_bundle(root)
        release=Path('/proc/sys/kernel/osrelease').read_text().strip()
        if 'microsoft' not in release.lower():raise RuntimeError('WSL2 Linux runtime required; no CPU substitute')
        save(out/'host.json',dict(python=sys.version,executable=sys.executable,kernel=release,
            nvidia=command_report(['/usr/lib/wsl/lib/nvidia-smi',
                '--query-gpu=name,uuid,driver_version,memory.total,memory.free','--format=csv,noheader']),
            nvcc=command_report(['/usr/local/cuda-11.8/bin/nvcc','--version'])))
        save(out/'isolation.json',offline_guard())
        import numpy as np
        import torch
        if not torch.cuda.is_available() or torch.version.cuda is None:
            raise RuntimeError('CUDA unavailable; CPU fallback is forbidden')
        torch.set_num_threads(min(2,len(os.sched_getaffinity(0))))
        torch.set_num_interop_threads(1);torch.manual_seed(0);np.random.seed(0)
        torch.cuda.set_device(0)
        free,total=torch.cuda.mem_get_info()
        if free<2*1024**3:raise RuntimeError('less than 2 GiB GPU memory available; other GPU jobs retained')
        server_path=root/'original/graspnet_baseline_server.py'
        spec=importlib.util.spec_from_file_location('_simulation_original_graspnet',server_path)
        server=importlib.util.module_from_spec(spec);sys.modules[spec.name]=server
        spec.loader.exec_module(server)
        backend=server.GraspNetBaselineBackend(root/'graspnet-baseline',root/'checkpoint-rs.tar',
            device='cuda:0',num_points=manifest['num_points'],sampling_seed=manifest['sampling_seed'])
        backend._install_paths();server.install_torch_six_compat()
        import pointnet2._ext as ext
        extension=Path(ext.__file__).resolve(strict=True)
        if not extension.name.endswith('.so'):raise RuntimeError('original compiled CUDA extension required')
        import pointnet2_utils as ops
        # This is a small constructed operator test, not a physical experiment.
        with torch.inference_mode():
            xyz=torch.rand((1,96,3),device='cuda',dtype=torch.float32).contiguous()+.2
            centers=xyz[:,:8,:].contiguous()
            idx=ops.furthest_point_sample(xyz,8)
            if not idx.is_cuda:raise RuntimeError('PointNet sampler did not return a CUDA tensor')
            grouped=ops.QueryAndGroup(.2,16)(xyz,centers)
            rotations=torch.eye(3,device='cuda').reshape(1,1,3,3).repeat(1,8,1,1)
            cylinder=ops.CylinderQueryAndGroup(.2,-.2,.2,16)(xyz,centers,rotations)
            distance,nn=ops.three_nn(centers,xyz)
            features=torch.rand((1,2,96),device='cuda')
            gathered=ops.gather_operation(features,idx)
            interpolated=ops.three_interpolate(features,nn,torch.ones_like(distance)/3.)
            torch.cuda.synchronize()
            for tensor in (grouped,cylinder,distance,gathered,interpolated):
                if not tensor.is_cuda or not torch.isfinite(tensor).all():
                    raise RuntimeError('CUDA operator returned invalid output')
        save(out/'cuda_operator_probe.json',dict(status='REAL_CUDA_OPERATOR_EXECUTION_PASSED',
            input_kind='constructed tensor operator test, not MuJoCo',
            extension_path=str(extension),extension_sha256=digest(extension),
            wrapper_path=ops.__file__,wrapper_sha256=digest(ops.__file__),
            cuda_device=torch.cuda.get_device_name(0),capability=list(torch.cuda.get_device_capability(0)),
            torch_version=torch.__version__,torch_cuda_version=torch.version.cuda,
            gpu_free_before_bytes=free,gpu_total_bytes=total,complete_task_trials=0))
        began=time.monotonic();backend.load();load_sec=time.monotonic()-began
        if backend.device.type!='cuda' or any(p.device.type!='cuda' for p in backend.net.parameters()):
            raise RuntimeError('original network is not entirely on CUDA')
        batch=backend.predict_batch(payload)
        response=server._predict_success_response(batch,backend.name)
        if (response['request_id']!=payload['request_id'] or
                response['snapshot_stamp_sec']!=payload['snapshot_stamp_sec']):
            raise RuntimeError('prediction correlation changed')
        save(out/'response.json',response)
        report.update(status='REAL_CUDA_INFERENCE_COMPLETED',network_executed=True,
            backend='original_GraspNetBaselineBackend',num_points=backend.num_points,
            grasp_group_class=backend.GraspGroup.__module__+'.'+backend.GraspGroup.__name__,
            cuda_device=torch.cuda.get_device_name(0),torch_version=torch.__version__,
            torch_cuda_version=torch.version.cuda,load_sec=load_sec,
            source_stamp_ns=source['stamp_ns'],source_run_id=source['run_id'],
            timestamps_preserved=True,source_input_scope=source['scope'],
            source_manifest_sha256=digest(root/'gpu_probe_manifest.json'),
            original_server_sha256=digest(server_path),checkpoint_sha256=digest(root/'checkpoint-rs.tar'),
            extension_path=str(extension),extension_sha256=digest(extension),
            diagnostics=batch.diagnostics,performance=batch.performance,
            response_sha256=digest(out/'response.json'),network_live_integration_tested=False,
            task_authority=False,source_and_binary_build_provenance_requires_review=True)
        save(out/'results.json',dict(report,wall_sec=time.monotonic()-started))
        return 0
    except Exception as exc:
        report.update(status='BLOCKED_OR_FAILED',error_type=type(exc).__name__,error=str(exc),
            wall_sec=time.monotonic()-started)
        save(out/'results.json',report)
        import traceback
        traceback.print_exc()
        return 1


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--bundle',type=Path,default=Path(__file__).resolve().parent)
    p.add_argument('--output',type=Path)
    p.add_argument('--run',action='store_true')
    p.add_argument('--child',action='store_true',help=argparse.SUPPRESS)
    args=p.parse_args();root=args.bundle.resolve(strict=True)
    manifest,_,source=load_bundle(root)
    if args.child:
        if not args.run or args.output is None:raise ValueError('explicit child output required')
        return child(root,args.output)
    plan=dict(schema=1,operation='run' if args.run else 'plan',maximum_wall_sec=180,
        required_environment='existing WSL grasp6d118, original compiled CUDA PointNet2',
        device='cuda:0',cpu_fallback=False,source_input_scope=source['scope'],
        install_or_upgrade=False,ports_opened=[],external_connections=False,
        physical_simulation=False,production_service_reused=False,
        manifest_sha256=digest(root/'gpu_probe_manifest.json'))
    if not args.run:print(json.dumps(plan,ensure_ascii=False,indent=2));return 0
    if args.output is None:raise ValueError('--run requires a new --output directory')
    out=args.output.absolute()
    if out.exists() or out.resolve()!=out:raise ValueError('new canonical output directory required')
    out.mkdir(parents=False);save(out/'plan.json',plan)
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',PYTHONNOUSERSITE='1',PYTHONUNBUFFERED='1',
        OMP_NUM_THREADS='2',MKL_NUM_THREADS='2',OPENBLAS_NUM_THREADS='1')
    for key in list(env):
        if key.startswith('ROS_') or key in ('PYTHONPATH','PYTHONHOME'):env.pop(key,None)
    command=[sys.executable,'-B','-s',str(Path(__file__).resolve()),'--run','--child',
        '--bundle',str(root),'--output',str(out)]
    began=time.monotonic();timed_out=False
    with (out/'stdout.log').open('x') as log:
        process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,
            cwd=str(root),env=env,start_new_session=True)
        try:code=process.wait(timeout=180.)
        except subprocess.TimeoutExpired:
            timed_out=True;os.killpg(process.pid,signal.SIGKILL);process.wait();code=124
        except BaseException:
            if process.poll() is None:
                os.killpg(process.pid,signal.SIGTERM)
                try:process.wait(timeout=5.)
                except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
            raise
    save(out/'execution.json',dict(returncode=code,timed_out=timed_out,
        wall_sec=time.monotonic()-began,argv=command,complete_task_trials=0))
    print(json.dumps(dict(returncode=code,output=str(out),timed_out=timed_out)))
    return code


if __name__=='__main__':raise SystemExit(main())
