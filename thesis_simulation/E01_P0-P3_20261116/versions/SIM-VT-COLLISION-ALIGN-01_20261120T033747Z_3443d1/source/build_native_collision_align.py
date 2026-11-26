"""Rebuild the static-only MoveIt checker with the frozen Ubuntu ABI recipe."""
import argparse
from pathlib import Path
import hashlib
import json
import shutil
import subprocess


def sha(path):
    with path.open('rb') as handle:
        h=hashlib.sha256()
        for block in iter(lambda:handle.read(1024*1024),b''):
            h.update(block)
        return h.hexdigest()


def describe(binary, source, recipe, returncode):
    native = []
    for line in subprocess.check_output(['ldd',str(binary)],text=True).splitlines():
        columns=line.strip().split()
        if len(columns) >= 3 and columns[1]=='=>':
            if columns[2]=='not':
                raise RuntimeError(f'unresolved dynamic dependency {columns[0]}')
            dependency=Path(columns[2]).resolve(strict=True)
            native.append(dict(soname=columns[0],path=str(dependency),sha256=sha(dependency)))
    crit=[x for x in native if x['soname'].startswith(('libfcl.so.','libmoveit_collision_detection_fcl.so.',
        'libmoveit_planning_scene.so.','libmoveit_robot_model.so.','libmoveit_robot_state.so.','libgeometric_shapes.so.'))]
    if len(crit)!=6 or len([x for x in crit if x['soname'].startswith('libfcl') and x['path'].endswith('libfcl.so.0.6.1')])!=1:
        raise RuntimeError('FCL binary dependency identity differs')
    packages=subprocess.check_output(['dpkg-query','-W','-f=${Package}|${Version}\n',
        'ros-noetic-moveit-core','ros-noetic-fcl','ros-noetic-geometric-shapes','libssl1.1'],
        text=True).splitlines()
    return dict(binary_sha256=sha(binary),cpp_sha256=sha(source),recipe_sha256=sha(recipe),
                compiler=subprocess.check_output(['g++','--version'],text=True).splitlines()[0],
                required_native_packages=packages,critical_dependencies=crit,linked_dependencies=native,
                returncode=returncode,scope='immutable original MoveIt libraries; independent read-only static bridge')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    mode=ap.add_mutually_exclusive_group(required=True)
    mode.add_argument('--output',type=Path,help='new temporary build directory')
    mode.add_argument('--describe',type=Path,help='existing ELF compiled from the staged recipe')
    args=ap.parse_args()
    src=Path(__file__).resolve().parent
    source=src/'native_collision_align.cpp'
    recipe=src/'native_collision_align_build_command.json'
    command=json.loads(recipe.read_bytes())
    if command[:3]!=['g++','-std=c++14','-O2'] or [x for x in command if x.endswith('.cpp')]!=[source.name]:
        raise ValueError('unexpected build command')
    if args.describe:
        print(json.dumps(describe(args.describe.resolve(strict=True),source,recipe,0),indent=2,ensure_ascii=False))
        return
    folder=args.output.resolve()
    folder.mkdir()
    shutil.copyfile(source,folder/source.name)
    with (folder/'build_stdout.log').open('xb') as f:
        status=subprocess.run(command,cwd=folder,stdout=f,stderr=subprocess.STDOUT,timeout=120).returncode
    if status==0:
        receipt=describe(folder/'native_collision_align',source,recipe,status)
        (folder/'build_receipt.json').write_text(json.dumps(receipt,indent=2)+'\n')
    raise SystemExit(status)


if __name__=='__main__':
    main()
