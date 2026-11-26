"""Real pretrained GraspNet in a CPU-only, network-denied diagnostic process.

Original network, weights, preprocessing, decoding, NMS, width and collision
checks are reused. PointNet2 needs an explicit forward CPU port because its
official extension rejects CPU. This is NOT GPU-equivalence qualification or
task authority. No production service is contacted and no ROS node is started.
"""
import argparse
import base64
import ctypes
import hashlib
import importlib
import io
import json
import os
from pathlib import Path
import sys
import time
from types import ModuleType

from .evidence import reference, write_new, checked_path, plain

VENDOR=Path(__file__).resolve().parent/'_vendor/graspnet_inference_20261106'
CHECKPOINT_SHA='60680087c61cba2b6791614fef1519071e294f6dcaf99b3f581bb95f7c51a868'
USER_LIB=Path('/home/zhuyupei/.local/lib/python3.8/site-packages')


def setup_tensor_runtime(threads=2):
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('network/device-denied process required')
    if not 1<=threads<=min(8,len(os.sched_getaffinity(0))):
        raise ValueError('thread count exceeds isolated CPU allocation')
    # Existing CPU-only third-party installation is read-only. Do not install,
    # upgrade or alter this environment or expose it in the physics owner.
    sys.path.insert(0,str(USER_LIB))
    import torch
    import numpy as np
    if torch.__version__!='2.4.1+cpu' or torch.version.cuda is not None:
        raise ValueError('audited existing CPU-only torch 2.4.1 required')
    torch.set_num_threads(threads);torch.set_num_interop_threads(1)
    torch.manual_seed(0);np.random.seed(0)
    return torch,np


def setup_backend(output,threads=2):
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('kernel isolation required')
    from .cpu_pointnet_ops import install
    from .replay import original_module
    torch,np=setup_tensor_runtime(threads)
    checkpoint=VENDOR/'checkpoint-rs.tar'
    if reference(checkpoint)['sha256']!=CHECKPOINT_SHA:
        raise ValueError('pretrained checkpoint identity differs')
    upstream=VENDOR/'graspnet-baseline'
    source=json.loads((VENDOR/'SOURCE.json').read_bytes())
    for relative,digest in source['source_files'].items():
        checked_path(dict(path=str(upstream/relative),sha256=digest))
    sys.path.insert(0,str(VENDOR/'python_dependencies'))
    ops=install(VENDOR/'cpu_pointnet_ops.so')
    # Only training label generation uses KNN. The unchanged network is
    # is_training=False; accidental training is rejected, never simulated.
    training=ModuleType('knn_pytorch');training.knn_pytorch=training
    def unavailable_training_knn(*args,**kwargs):
        raise RuntimeError('training label KNN not enabled in inference-only diagnostic')
    training.knn=unavailable_training_knn
    if 'knn_pytorch' in sys.modules:raise RuntimeError('KNN module already installed')
    sys.modules['knn_pytorch']=training
    # Load official native CPU geometry without GUI/Jupyter/ML package init.
    # Geometry and voxel_down_sample themselves are the original native code.
    native=VENDOR/'open3d_runtime/open3d'
    metadata=json.loads((VENDOR/'OPEN3D_SOURCE.json').read_bytes())
    for relative,digest in metadata['files'].items():
        checked_path(dict(path=str(VENDOR/'open3d_runtime'/relative),sha256=digest))
    # The official package normally preloads these wheel-local dependencies.
    # Keep that loading process-local; never alter ldconfig or system packages.
    for name in ('libc++abi.so.1','libc++.so.1'):
        ctypes.CDLL(str(native/name),mode=ctypes.RTLD_LOCAL)
    package=ModuleType('open3d');package.__path__=[str(native)];package.__version__='0.18.0'
    cpu=ModuleType('open3d.cpu');cpu.__path__=[str(native/'cpu')]
    if 'open3d' in sys.modules:raise RuntimeError('Open3D module already installed')
    sys.modules['open3d']=package;sys.modules['open3d.cpu']=cpu
    binding=importlib.import_module('open3d.cpu.pybind')
    package.geometry=binding.geometry;package.utility=binding.utility
    server_path=Path(__file__).resolve().parents[1]/'tools/graspnet_baseline_server.py'
    server=original_module('_isolated_original_graspnet_server',server_path)
    backend=server.GraspNetBaselineBackend(upstream,checkpoint,device='cpu',sampling_seed=0)
    started=time.perf_counter();backend.load();load_sec=time.perf_counter()-started
    binding_info=dict(schema=1,backend='original_GraspNetBaselineBackend',server_source=reference(server_path),
        checkpoint=reference(checkpoint),upstream_source=reference(VENDOR/'SOURCE.json'),
        CPU_forward_adapter=reference(Path(__file__).with_name('cpu_pointnet_ops.py')),
        CPU_forward_library=reference(VENDOR/'cpu_pointnet_ops.so'),
        torch_version=torch.__version__,torch_library=reference(Path(torch._C.__file__)),
        numpy_version=np.__version__,torch_threads=torch.get_num_threads(),
        open3d_native_library=reference(Path(binding.__file__)),load_sec=load_sec,
        network_architecture_modified=False,weights_modified=False,source_prepostprocessing_modified=False,
        pointnet_forward_CPU_port=True,CPU_GPU_equivalence_qualified=False,
        production_task_authority=False,hardware_connected=False,external_prediction_connections=0)
    write_new(Path(output)/'backend_binding.json',binding_info)
    return server,backend,ops,binding_info


def sensor_request(directory,np):
    from .unknown_packet import load_packet
    meta,arrays=load_packet(directory)
    data=io.BytesIO()
    np.savez_compressed(data,color_bgr=arrays['color_bgr'],depth_raw=arrays['depth_raw'])
    stamp=meta['stamp_ns']/1e9
    return dict(encoding='npz_base64',data_npz_b64=base64.b64encode(data.getvalue()).decode('ascii'),
        request_id='isolated_sensor_%d'%meta['stamp_ns'],snapshot_stamp_sec=stamp,stamp_sec=stamp,
        intrinsics=meta['camera'],frame_id=meta['frame_id'],max_candidates=20,
        max_gripper_width_m=.05,candidate_width_tolerance_m=0.),meta


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sensor',type=Path,required=True)
    parser.add_argument('--threads',type=int,default=2)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']);started=time.monotonic()
    try:
        server,backend,ops,binding=setup_backend(out,args.threads)
        import numpy as np
        payload,meta=sensor_request(args.sensor,np)
        write_new(out/'request_metadata.json',{k:v for k,v in payload.items() if k!='data_npz_b64'})
        batch=backend.predict_batch(payload)
        response=server._predict_success_response(batch,backend.name)
        write_new(out/'response.json',plain(response))
        report=dict(schema=1,status='REAL_CPU_INFERENCE_COMPLETED',sensor=reference(args.sensor/'sensor.json'),
            source_stamp_ns=meta['stamp_ns'],source_timestamps_preserved=True,
            backend_binding=reference(out/'backend_binding.json'),pointnet_kernel_calls=ops.calls,
            response=reference(out/'response.json'),diagnostics=plain(batch.diagnostics),
            performance=plain(batch.performance),wall_sec=time.monotonic()-started,
            network_executed=True,CPU_GPU_equivalence_qualified=False,
            production_task_authority=False,real_mj_step_calls=0,complete_task_trials=0,
            hardware_connected=False,object_truth_supplied=False,original_remote_request_crop_used=False,
            input_scope='full recorded virtual RGB-D frame; original remote request crop tested separately')
        write_new(out/'results.json',report)
        print(json.dumps({k:report[k] for k in ('status','diagnostics','performance','wall_sec')}))
    except Exception as exc:
        write_new(out/'setup_or_inference_error.json',dict(type=type(exc).__name__,message=str(exc),
            wall_sec=time.monotonic()-started,complete_task_trials=0,hardware_connected=False))
        raise


if __name__=='__main__':main()
