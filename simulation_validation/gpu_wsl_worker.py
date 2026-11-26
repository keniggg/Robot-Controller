"""Explicit offline persistent original CUDA worker; stdin/stdout prediction data only."""
import argparse
import base64
import contextlib
import importlib.util
import os
from pathlib import Path
import sys
import threading
import time

try:
    from .gpu_wire import MAX_BYTES, atom, dumps, identity, loads, sha, sha_file, validate_job
except ImportError:
    from gpu_wire import MAX_BYTES, atom, dumps, identity, loads, sha, sha_file, validate_job


def check_package(root):
    manifest = loads((root/'gpu_link_manifest.json').read_bytes())
    if manifest.get('kind') != 'simulation_cuda_link_adapters' or manifest.get('auto_execute') is not False:
        raise ValueError('reviewed adapter manifest required')
    for name, expected in manifest['files'].items():
        path=root/name
        if path.resolve(strict=True).parent != root or path.is_symlink() or sha_file(path) != expected:
            raise ValueError('adapter source differs: '+name)
    return manifest


def run(args):
    root=Path(__file__).resolve().parent
    package=check_package(root)
    bundle=args.base_kit.resolve(strict=True)
    session=loads(args.session.read_bytes())
    if session['session_id'] != package['session_id']:
        raise ValueError('worker package belongs to another session')
    if 'microsoft' not in Path('/proc/sys/kernel/osrelease').read_text().lower():
        raise RuntimeError('existing WSL2 runtime required')
    args.output.mkdir(parents=False,exist_ok=False)
    events=(args.output/'events.jsonl').open('x',buffering=1)
    wire=sys.stdout.buffer
    def send(value):
        raw=dumps(value)
        if len(raw)>MAX_BYTES:raise ValueError('wire size exceeded')
        wire.write(raw+b'\n');wire.flush()
    began=time.monotonic();deadline=[began+180.]
    def watchdog():
        while True:
            if time.monotonic()>=deadline[0]:
                events.write(dumps(dict(event='hard_watchdog',monotonic=time.monotonic())).decode()+'\n')
                events.flush();os._exit(124)
            time.sleep(.1)
    threading.Thread(target=watchdog,name='CUDA worker finite watchdog',daemon=True).start()
    # Source module chatter must never be interpreted as a prediction frame.
    with contextlib.redirect_stdout(sys.stderr):
        expected=session['expected_runtime']
        if sha_file(bundle/'gpu_probe_manifest.json')!=expected['probe_manifest_sha256']:
            raise ValueError('qualified base kit manifest changed')
        base_manifest=loads((bundle/'gpu_probe_manifest.json').read_bytes())
        for name,digest in base_manifest['files'].items():
            path=bundle/name
            if (path.is_symlink() or bundle not in path.resolve(strict=True).parents
                    or sha_file(path)!=digest):
                raise ValueError('qualified base source changed before import: '+name)
        spec=importlib.util.spec_from_file_location('_qualified_cuda_probe',bundle/'wsl_cuda_probe.py')
        probe=importlib.util.module_from_spec(spec);spec.loader.exec_module(probe)
        manifest,_,_=probe.load_bundle(bundle)
        isolation=probe.offline_guard()
        atom(args.output/'isolation.json',isolation)
        import numpy as np
        import torch
        if not torch.cuda.is_available():raise RuntimeError('CUDA required; no CPU fallback')
        torch.set_num_threads(2);torch.set_num_interop_threads(1);torch.cuda.set_device(0)
        torch.manual_seed(0);np.random.seed(0)
        free,total=torch.cuda.mem_get_info()
        if free<2*1024**3:raise RuntimeError('insufficient free GPU memory; other jobs retained')
        server_path=bundle/'original/graspnet_baseline_server.py'
        spec=importlib.util.spec_from_file_location('_original_cuda_server',server_path)
        server=importlib.util.module_from_spec(spec);sys.modules[spec.name]=server;spec.loader.exec_module(server)
        backend=server.GraspNetBaselineBackend(bundle/'graspnet-baseline',bundle/'checkpoint-rs.tar',
            device='cuda:0',num_points=manifest['num_points'],sampling_seed=manifest['sampling_seed'])
        backend._install_paths();server.install_torch_six_compat()
        import pointnet2._ext as extension
        runtime=dict(probe_manifest_sha256=sha_file(bundle/'gpu_probe_manifest.json'),
            original_server_sha256=sha_file(server_path),checkpoint_sha256=sha_file(bundle/'checkpoint-rs.tar'),
            extension_sha256=sha_file(extension.__file__),torch_version=str(torch.__version__),
            torch_cuda_version=str(torch.version.cuda),num_points=backend.num_points,sampling_seed=backend.sampling_seed)
        if runtime!=expected:raise RuntimeError('CUDA/runtime/source identity differs from accepted qualification')
        started=time.monotonic();backend.load();load_sec=time.monotonic()-started
        if backend.device.type!='cuda' or any(p.device.type!='cuda' for p in backend.net.parameters()):
            raise RuntimeError('original network did not load entirely on CUDA')
        report=dict(session_id=session['session_id'],runtime=runtime,network_all_cuda=True,cpu_fallback=False,
            health=backend.health(),network_syscalls_denied=isolation['network_syscalls_denied'],
            device=torch.cuda.get_device_name(0),free_memory_before_bytes=free,total_memory_bytes=total,
            load_sec=load_sec,process_pid=os.getpid(),kernel=Path('/proc/sys/kernel/osrelease').read_text().strip(),
            python=sys.version,physics_steps=0,complete_task_trials=0)
        atom(args.output/'startup.json',report);send(dict(kind='ready',report=report))
        lifetime_end=began+args.lifetime_sec;deadline[0]=lifetime_end
        count=0
        while count<session['max_predictions'] and time.monotonic()<lifetime_end:
            line=sys.stdin.buffer.readline(MAX_BYTES+1)
            if not line:break
            if len(line)>MAX_BYTES or not line.endswith(b'\n'):raise ValueError('invalid worker frame size')
            envelope=loads(line)
            if envelope=={'kind':'stop'}:break
            job=envelope['job'];ident,raw,payload=validate_job(job,session)
            remaining=float(envelope['remaining_sec'])
            if not 0<remaining<=120:raise ValueError('bounded remaining deadline required')
            count+=1;started=time.monotonic();deadline[0]=min(lifetime_end,started+remaining)
            record=args.output/('%03d_%s'%(count,ident['job_id']));record.mkdir()
            atom(record/'request.json',job)
            try:
                # Original model, PointNet2 CUDA, NMS/collision/width filtering, no substitutes.
                batch=backend.predict_batch(payload)
                torch.cuda.synchronize()
                response=server._predict_success_response(batch,backend.name)
                response_raw=dumps(response)
                reply=dict(ident,worker_id=job['worker_id'],response_b64=base64.b64encode(response_raw).decode(),
                    response_sha256=sha(response_raw),worker_elapsed_sec=time.monotonic()-started,
                    inference_ordinal=count,network_all_cuda=True,cpu_fallback=False)
                atom(record/'response.json',response)
            except Exception as exc:
                reply=dict(ident,worker_id=job['worker_id'],error=type(exc).__name__+': '+str(exc),
                    worker_elapsed_sec=time.monotonic()-started,inference_ordinal=count)
                atom(record/'failed.json',reply);send(dict(kind='result',reply=reply))
                raise  # One failure stops this worker. No implicit retry or environment repair.
            atom(record/'result.json',reply)
            events.write(dumps(dict(event='inference_completed',job_id=ident['job_id'],
                ordinal=count,elapsed_sec=reply['worker_elapsed_sec'])).decode()+'\n')
            deadline[0]=lifetime_end
            send(dict(kind='result',reply=reply))
        atom(args.output/'results.json',dict(inference_calls=count,load_sec=load_sec,
             wall_sec=time.monotonic()-began,physics_steps=0,complete_task_trials=0,cpu_fallback=False))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--base-kit',type=Path,required=True);p.add_argument('--session',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--run',action='store_true')
    p.add_argument('--lifetime-sec',type=float,default=1800.)
    args=p.parse_args()
    if not 0<args.lifetime_sec<=1800:raise ValueError('bounded lifetime required')
    if not args.run:
        print('PLAN ONLY: persistent original CUDA; no networking, robot, physics or package changes.');return 0
    run(args);return 0


if __name__=='__main__':raise SystemExit(main())
