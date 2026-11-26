"""Verify an independently extracted 06K approval packet, read-only, Python standard library."""
import argparse
import hashlib
import json
import re
from pathlib import Path

def verify(root):
    root=root.resolve()
    manifest=(root/'SHA256SUMS').read_text(encoding='utf-8')
    expected={}
    for line in manifest.splitlines():
        m=re.fullmatch(r'([0-9a-f]{64})  (.+)',line)
        if not m:raise ValueError('bad checksum row')
        h,n=m.groups()
        parts=n.split('/')
        if any(part in ('','.','..') or ':' in part or '\\' in part for part in parts) or n.casefold() in expected:
            raise ValueError('invalid or duplicate path')
        expected[n.casefold()]=(n,h)
    if not expected:raise ValueError('empty package')
    files={p.relative_to(root).as_posix() for p in root.rglob('*') if p.is_file()}
    if files!={n for n,_ in expected.values()}|{'SHA256SUMS'}:raise ValueError('file set mismatch')
    for n,h in expected.values():
        p=root/n
        if p.resolve()!=p or hashlib.sha256(p.read_bytes()).hexdigest()!=h:raise ValueError('hash/source mismatch: '+n)
    status=json.loads((root/'APPROVAL_STATUS.json').read_text(encoding='utf-8'))
    lock=json.loads((root/'EXECUTION_LOCK_STATUS.json').read_text(encoding='utf-8'))
    if status['status']!='NOT_FOUND' or lock['status']!='LOCKED' or any(status['effective_budget'].values()) or any(lock['this_task'].values()):
        raise ValueError('waiting-state mismatch')
    return {'verified_files':len(expected),'status':'PASS'}
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True)
    print(json.dumps(verify(p.parse_args().root)))
