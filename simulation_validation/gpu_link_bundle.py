"""Build explicit reviewed Windows/WSL adapters; contains no weights or scene truth."""
import argparse
from pathlib import Path
import shutil
import zipfile

from .evidence import write_new
from .gpu_wire import loads, sha, sha_file
from .isolation import WORKSPACE, _storage


def build(session_dir, source_manifest, base_kit):
    session_dir=Path(session_dir).resolve(strict=True)
    storage,binding=_storage(session_dir/'bundle','ssd')
    scope=loads((session_dir/'scope.json').read_bytes())
    base_kit=Path(base_kit).resolve(strict=True)
    expected=dict(probe_manifest_sha256='16e91713a874d8d0c5d09a11b63b791dd4a72255472d08164d35b52b8eed8ad9',
        original_server_sha256='c5e440e623083604187b45918b4908e8c81b0238e6587fcb29a550a1b68a809e',
        checkpoint_sha256='60680087c61cba2b6791614fef1519071e294f6dcaf99b3f581bb95f7c51a868',
        extension_sha256='e0ee59c7a86f2be15c1174a47615c6828c50a056ef7637d6b3a9d4185eb680e5',
        torch_version='2.4.1+cu118',torch_cuda_version='11.8',num_points=12000,sampling_seed=0)
    if sha_file(base_kit/'gpu_probe_manifest.json')!=expected['probe_manifest_sha256']:
        raise ValueError('must use the successfully qualified immutable source kit')
    if sha_file(WORKSPACE/'tools/graspnet_baseline_server.py')!=expected['original_server_sha256']:
        raise ValueError('qualified server and current original production source differ')
    session=dict(schema=1,kind='isolated_simulation_cuda_channel',session_id=scope['session_id'],
        experiment_root=str(session_dir/'experiments'),expected_runtime=expected,max_predictions=32,
        cpu_fallback=False,hardware_connected=False,source_manifest=str(source_manifest),
        source_manifest_sha256=sha_file(source_manifest),storage_binding=binding,
        display_port=8766,prediction_data_port=8769,production_endpoints_used=False,
        timestamps_refreshed=False,success_criteria_changed=False)
    if scope.get('pause_request'):session['pause_request']=scope['pause_request']
    write_new(session_dir/'session.json',session)
    output=session_dir/'bundle';output.mkdir();root=output/'kit';root.mkdir()
    for name in ('gpu_wire.py','gpu_wsl_worker.py','gpu_windows_bridge.py','gpu_windows_watch.py'):
        shutil.copyfile(WORKSPACE/'simulation_validation'/name,root/name)
    public={key:session[key] for key in ('schema','kind','session_id','expected_runtime','max_predictions',
        'cpu_fallback','hardware_connected','source_manifest_sha256')}
    write_new(root/'session_public.json',public)
    (root/'README.txt').write_text(
        'Separate simulation GPU adapters. Review explicitly before running.\n'
        'Do not install into or modify AutoExperimentBridge, viewer, production source or grasp6d118.\n'
        'gpu_windows_bridge.py is Windows-only TLS data transport. Default is plan only.\n'
        'gpu_wsl_worker.py loads the accepted original kit once and uses CUDA only, with network denied.\n'
        'Both are bounded to <=1800 seconds and <=32 prediction requests. No inference retry.\n'
        'WSL consumes only typed RGB-D and calibration data, with original IDs and timestamps.\n'
        'Original width-prefilter sentinel 0 and up to 300 candidates are preserved byte-for-byte.\n'
        'Zero does not change the real 50 mm jaw limit: Ubuntu retains all original CAD/clearance gates.\n'
        'No mj_step, robot/device/ROS connection, training or environment changes.\n'
        'Ubuntu owns physics, original task gates, task success and interpretation.\n'
        'The initial end-to-end transport check uses one historical MuJoCo frame and is not a live grasp.\n'
        'The accepted base kit is not duplicated here; supply its verified existing WSL directory.\n',encoding='utf-8')
    files={p.name:sha_file(p) for p in sorted(root.iterdir())}
    manifest=dict(schema=1,kind='simulation_cuda_link_adapters',session_id=session['session_id'],
        auto_execute=False,files=files,source_manifest_sha256=session['source_manifest_sha256'])
    write_new(root/'gpu_link_manifest.json',manifest)
    archive=output/'gpu-link.zip'
    with zipfile.ZipFile(archive,'x',compression=zipfile.ZIP_DEFLATED) as bundle:
        for path in sorted(root.iterdir()):bundle.write(path,path.name)
    with zipfile.ZipFile(archive) as bundle:
        for name,digest in files.items():
            if sha(bundle.read(name))!=digest:raise ValueError('ZIP readback differs')
    descriptor=dict(schema=1,kind='simulation_cuda_link_adapters_delivery',
        release='wsl-cuda-link-20261108-r2',session_id=session['session_id'],
        bundle_sha256=sha_file(archive),bundle_bytes=archive.stat().st_size,
        manifest_sha256=sha_file(root/'gpu_link_manifest.json'),files=files,
        auto_execute=False,viewer_modified=False,weights_included=False,physical_steps=0)
    write_new(output/'gpu-link.json',descriptor);storage.validate(output,expected=binding)
    return descriptor


def main():
    import json
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--session-dir',type=Path,required=True);p.add_argument('--source-manifest',type=Path,required=True)
    p.add_argument('--base-kit',type=Path,required=True)
    args=p.parse_args();print(json.dumps(build(args.session_dir,args.source_manifest,args.base_kit),indent=2))


if __name__=='__main__':main()
