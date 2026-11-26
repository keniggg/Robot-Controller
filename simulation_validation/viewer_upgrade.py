"""Explicit local-viewer software upgrade, independent of frozen scene ZIPs."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import zipfile

from .evidence import write_new, reference
from .publication import confined

LEGACY_FILES = ('windows_viewer.py','viewer_panel.py','monitor_contract.py','local_rgbd.py')
FILES = LEGACY_FILES+('viewer_follow.py',)
RELEASE = 'windows-resident-display-20261109-r1'


def load_upgrade(descriptor, root):
    descriptor=Path(descriptor);confined(descriptor,Path(root))
    raw=descriptor.read_bytes();info=json.loads(raw)
    if (info.get('schema')!=1 or info.get('kind')!='explicit_local_viewer_upgrade'
            or info.get('auto_execute') is not False or set(info['files']) not in (set(FILES),set(LEGACY_FILES))
            or info.get('bundle_name')!='viewer-upgrade.zip'):
        raise ValueError('invalid explicit viewer upgrade manifest')
    path=descriptor.with_name(info['bundle_name']);confined(path,Path(root))
    if not 0<path.stat().st_size<=2*1024*1024:raise ValueError('oversized upgrade')
    bundle=path.read_bytes()
    if hashlib.sha256(bundle).hexdigest()!=info['bundle_sha256']:
        raise ValueError('viewer upgrade digest differs')
    with zipfile.ZipFile(io.BytesIO(bundle)) as archive:
        if sorted(archive.namelist())!=sorted(info['files']):raise ValueError('upgrade contains unexpected paths')
        for name in info['files']:
            if archive.getinfo(name).file_size>512*1024:raise ValueError('oversized upgrade source')
            if hashlib.sha256(archive.read(name)).hexdigest()!=info['files'][name]:
                raise ValueError('upgrade source digest differs: '+name)
    return raw,bundle,info


def main():
    from .isolation import _storage
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();storage,binding=_storage(args.output,'ssd');args.output.mkdir()
    source=Path(__file__).parent;path=args.output/'viewer-upgrade.zip'
    with zipfile.ZipFile(path,'x',compression=zipfile.ZIP_DEFLATED) as archive:
        for name in FILES:archive.write(source/name,name)
    info=dict(schema=1,kind='explicit_local_viewer_upgrade',release=RELEASE,
        bundle_name=path.name,bundle_sha256=reference(path)['sha256'],
        files={name:reference(source/name)['sha256'] for name in FILES},
        auto_execute=False,requires_explicit_windows_codex_review=True,
        role='read-only local fixed-camera rendering; no physics stepping or control',
        mujoco_version='3.2.3',default_rgbd_target_hz=20.,
        existing_dependencies=['numpy','glfw','PyOpenGL','Pillow'],new_dependencies=[],
        scene_zip_and_manifest_unchanged=True,windows_gpu_tested=False,
        resident_across_tasks=True,model_reload_api='pinned MuJoCo 3.2.3 passive viewer loader',
        requires_windows_local_model_switch_check=True)
    write_new(args.output/'viewer-upgrade.json',info)
    load_upgrade(args.output/'viewer-upgrade.json',storage.base)
    storage.validate(args.output,expected=binding);print(json.dumps(info,ensure_ascii=False))


if __name__=='__main__':main()
