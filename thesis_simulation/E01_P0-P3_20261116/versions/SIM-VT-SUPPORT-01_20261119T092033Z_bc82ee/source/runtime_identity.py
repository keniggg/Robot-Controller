"""Record the actual ELF library resolution of the native FCL inputs."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def ref(path):
    return dict(path=str(path), resolved=str(Path(path).resolve(strict=True)), sha256=digest(path))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--release',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    d=args.release
    provenance=json.loads((d/'plans/original_native_replay/native/provenance.json').read_text())
    core=json.loads(Path(provenance['build']['path']).read_text())['binary']
    details=json.loads((d/'plans/contact_detail_replay/contact_coordinates_receipt.json').read_text())
    refs={'native_core':core,'original_pair_probe':details['original_binary'],
          'diagnostic_pair_probe':details['diagnostic_binary']}
    env=dict(os.environ,LD_LIBRARY_PATH='/opt/ros/noetic/lib:/opt/ros/noetic/lib/x86_64-linux-gnu')
    outputs={}
    for name, binary in refs.items():
        path=binary['path']
        if digest(path)!=binary['sha256']:
            raise ValueError('unexpected binary digest')
        raw=subprocess.check_output(['/usr/bin/ldd',path],env=env,text=True)
        libraries={}
        for line in raw.splitlines():
            if '=>' in line:
                library,mapped=line.strip().split('=>',1)
                target=mapped.strip().split(' (')[0]
                if library.startswith(('libfcl.so','libmoveit_collision_detection_fcl.so')):
                    libraries[library.strip()]=ref(target)
        if not any(key.startswith('libfcl.so.0.6') for key in libraries):
            raise ValueError('unexpected linked FCL resolution')
        outputs[name]=dict(binary=ref(path),libraries=libraries,ldd_output=raw)
    version=subprocess.check_output(['/usr/bin/dpkg-query','-W','-f=${Package} ${Version}\n',
                                      'ros-noetic-fcl','ros-noetic-moveit-core'],text=True)
    payload=dict(packages=version.splitlines(),links=outputs,
                 scope='verified runtime library resolution for the original isolation library search path')
    with args.output.open('x') as f:
        json.dump(payload,f,ensure_ascii=False,indent=2)
        f.write('\n')


if __name__=='__main__':
    main()
