"""Prepare a frozen CUDA-only WSL qualification kit from real virtual RGB-D."""
import argparse
import base64
import io
import json
from pathlib import Path
import shutil
import zipfile

from .evidence import reference,write_new
from .isolation import WORKSPACE,_storage
from .unknown_packet import load_packet
from .wsl_cuda_probe import load_bundle


def build(output,sensor):
    import numpy as np
    output=Path(output);storage,binding=_storage(output,'ssd')
    meta,arrays=load_packet(sensor)
    vendor=WORKSPACE/'simulation_validation/_vendor/graspnet_inference_20261106'
    sources=json.loads((vendor/'SOURCE.json').read_bytes())
    checkpoint=vendor/'checkpoint-rs.tar'
    expected='60680087c61cba2b6791614fef1519071e294f6dcaf99b3f581bb95f7c51a868'
    if reference(checkpoint)['sha256']!=expected:raise ValueError('original weights differ')
    output.mkdir();root=output/'kit';root.mkdir()
    for path in ('input','original','graspnet-baseline'):(root/path).mkdir()
    shutil.copyfile(WORKSPACE/'simulation_validation/wsl_cuda_probe.py',root/'wsl_cuda_probe.py')
    shutil.copyfile(WORKSPACE/'tools/graspnet_baseline_server.py',root/'original/graspnet_baseline_server.py')
    shutil.copyfile(checkpoint,root/'checkpoint-rs.tar')
    for name,sha in sources['source_files'].items():
        source=vendor/'graspnet-baseline'/name
        if reference(source)['sha256']!=sha:raise ValueError('original GraspNet source changed: '+name)
        target=root/'graspnet-baseline'/name;target.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(source,target)
    data=io.BytesIO()
    # Only measured pixels and calibration cross this boundary, no object truth.
    np.savez_compressed(data,color_bgr=arrays['color_bgr'],depth_raw=arrays['depth_raw'])
    stamp=meta['stamp_ns']/1e9
    payload=dict(encoding='npz_base64',data_npz_b64=base64.b64encode(data.getvalue()).decode('ascii'),
        request_id=1,snapshot_stamp_sec=stamp,stamp_sec=stamp,intrinsics=meta['camera'],
        frame_id=meta['frame_id'],max_candidates=12,max_gripper_width_m=.05,candidate_width_tolerance_m=0.)
    write_new(root/'input/request.json',payload)
    write_new(root/'input/source.json',dict(schema=1,run_id=meta['run_id'],stamp_ns=meta['stamp_ns'],
        simulation_time_sec=meta['simulation_time_sec'],sequence=meta['sequence'],
        sensor=reference(Path(sensor)/'sensor.json'),
        scope='historical real MuJoCo RGB-D full frame; runtime qualification, not a live original-crop task request',
        object_truth_supplied=False,original_remote_request_crop_used=False,
        timestamps_preserved=True,task_authority=False))
    (root/'README.txt').write_text(
        'This is an explicit WSL CUDA-only diagnostic, not the Windows viewer.\n'
        'Use the existing grasp6d118 Python environment. Do not run production stack scripts.\n'
        'Default: python -B wsl_cuda_probe.py (read-only plan).\n'
        'Execute once: python -B wsl_cuda_probe.py --run --output /new/absolute/results/path\n'
        'The parent directory must exist. No package installation is performed.\n'
        'Hard timeout: 180 seconds. Original CUDA extension is required; no CPU fallback.\n'
        'The input is one historical actual MuJoCo RGB-D frame, not a live frame or scene truth.\n'
        '0 MuJoCo steps and 0 complete-task trials are expected in this diagnostic.\n'
        'Keep all failed outputs. Never claim CUDA or a grasp success without actual evidence.\n'
        'The neural source and weights are frozen; an installed compiled extension must be\n'
        'audited for its build provenance before live integration.\n',encoding='utf-8')
    files={str(p.relative_to(root)):reference(p)['sha256'] for p in sorted(root.rglob('*')) if p.is_file()}
    manifest=dict(schema=1,kind='isolated_original_cuda_probe',files=files,
        checkpoint_sha256=expected,num_points=12000,sampling_seed=0,
        num_points_source=reference(WORKSPACE/'tools/start_graspnet_baseline_server_wsl.sh'),
        num_points_scope='original standalone launcher default, not a claim about a current WSL process',
        original_server=reference(WORKSPACE/'tools/graspnet_baseline_server.py'),
        baseline_source=reference(vendor/'SOURCE.json'),cpu_fallback=False,
        physical_simulation=False,production_service_contacted=False,hardware_connected=False,
        historical_input_only=True,complete_task_trials=0,task_authority=False,
        actual_WSL_CUDA_tested=False,auto_execute=False)
    write_new(root/'gpu_probe_manifest.json',manifest);load_bundle(root)
    archive=output/'gpu-check.zip'
    with zipfile.ZipFile(archive,'x',compression=zipfile.ZIP_DEFLATED) as z:
        for p in sorted(root.rglob('*')):
            if p.is_file():z.write(p,str(p.relative_to(root)))
    with zipfile.ZipFile(archive) as z:
        for name,sha in files.items():
            import hashlib
            if hashlib.sha256(z.read(name)).hexdigest()!=sha:raise ValueError('ZIP readback differs')
    descriptor=dict(schema=1,kind='explicit_WSL_CUDA_probe_delivery',release='wsl-original-cuda-probe-20261106-r1',
        bundle_name=archive.name,bundle_sha256=reference(archive)['sha256'],bundle_bytes=archive.stat().st_size,
        manifest_sha256=reference(root/'gpu_probe_manifest.json')['sha256'],files=files,
        auto_execute=False,CPU_fallback=False,actual_WSL_CUDA_tested=False,
        install_or_upgrade=False,production_service_contacted=False,physical_simulation=False,
        complete_task_trials=0,storage_binding=binding)
    write_new(output/'gpu-check.json',descriptor);storage.validate(output,expected=binding)
    return descriptor


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--sensor',type=Path,required=True)
    args=p.parse_args();result=build(args.output,args.sensor)
    print(json.dumps({k:result[k] for k in ('release','bundle_sha256','bundle_bytes','manifest_sha256')},ensure_ascii=False))


if __name__=='__main__':main()
