"""Check unchanged copied source evidence and frozen vision identities."""
import argparse
from hashlib import sha256
import json
from pathlib import Path


def digest(p):
    h=sha256()
    with p.open('rb') as stream:
        for chunk in iter(lambda:stream.read(1024*1024),b''):
            h.update(chunk)
    return h.hexdigest()


def audit(root):
    trace=json.loads((root/'audit/locked_inputs.json').read_bytes())
    for loc,ref in trace.items():
        expected=ref['sha256']
        if digest(root/loc)!=expected or digest(Path(ref['origin']))!=expected:
            raise ValueError('Input source or staged copy changed: '+loc)
    deps=json.loads((root/'configs/observation_vision.json').read_bytes())['dependencies']
    for name,ref in deps.items():
        if digest(Path(ref['path']))!=ref['sha256']:
            raise ValueError('Frozen dependency digest differs: '+name)
    return {'status':'SEALED_INPUTS_AND_FROZEN_VISION_PASS',
        'copied_source_files':len(trace),'pinned_vision_dependencies':len(deps),
        'physical_or_visual_execution':False,'hardware_connection':False}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    print(json.dumps(audit(p.parse_args().root.resolve()),ensure_ascii=False,indent=2))
