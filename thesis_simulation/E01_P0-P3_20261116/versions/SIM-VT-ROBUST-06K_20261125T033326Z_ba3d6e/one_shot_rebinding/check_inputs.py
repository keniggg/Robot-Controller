"""Read-only completeness and byte-binding check. Has no signing, execution or release operation."""
import argparse
import hashlib
import json
from pathlib import Path
import re

SCHEMA='06K/release-inputs/v1'
def inspect(root, manifest, required):
    problems=[]
    if manifest.get('schema')!=SCHEMA:problems.append('schema')
    if not isinstance(manifest.get('build_id'),str) or not manifest['build_id']:problems.append('missing_build_id')
    bindings=manifest.get('bindings')
    if not isinstance(bindings,dict): return problems+['missing_bindings_object']
    if set(bindings)-set(required):problems.append('unexpected_bindings')
    for key in required:
        entry=bindings.get(key)
        if not isinstance(entry,dict):
            problems.append(key+':missing'); continue
        if entry.get('build_id')!=manifest.get('build_id') or not entry.get('build_id'):
            problems.append(key+':different_build')
        path=entry.get('relative_path')
        if not isinstance(path,str) or not path or Path(path).is_absolute() or '..' in Path(path).parts:
            problems.append(key+':invalid_path'); continue
        p=root/path
        if p.resolve()!=p.absolute() or not p.is_file():
            problems.append(key+':missing_or_link');continue
        h=entry.get('sha256')
        if not isinstance(h,str) or not re.fullmatch('[0-9a-f]{64}',h) or hashlib.sha256(p.read_bytes()).hexdigest()!=h:
            problems.append(key+':digest')
    return problems

def main():
    root=Path(__file__).resolve().parents[1]
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('manifest',type=Path)
    args=parser.parse_args()
    required=json.loads((root/'one_shot_rebinding/dependencies.json').read_text())['required_evidence']
    errors=inspect(root,json.loads(args.manifest.read_text()),required)
    print(json.dumps({'status':'BLOCKED' if errors else 'BYTES_PRESENT_FOR_INDEPENDENT_REVIEW',
                      'errors':errors,'proof_verified':False,'motion_permission':False}))
    return bool(errors)
if __name__=='__main__': raise SystemExit(main())
