"""Read-only, standard-library package verifier for Windows and Ubuntu.

python -B audit/portable_verify.py --root <extracted-package-directory>
"""
import argparse
import hashlib
import json
import os
from pathlib import Path, PurePosixPath, PureWindowsPath
import re
import stat
import sys
import unicodedata
sys.dont_write_bytecode=True
NAME='PACKAGE_SHA256SUMS'
def portable_name(raw):
    if not raw or raw[0]=='/' or '\\' in raw or PureWindowsPath(raw).drive:
        raise ValueError('absolute/escaped or empty name: '+repr(raw))
    parts=raw.split('/')
    for part in parts:
        if (not part or part in ('.','..') or part.endswith(('.', ' ')) or
                any(ord(c)<32 or c in '<>:"|?*' for c in part) or PureWindowsPath(part).is_reserved()):
            raise ValueError('invalid package path: '+repr(raw))
    return '/'.join(unicodedata.normalize('NFC',part).casefold() for part in parts)
def unlinked(path,kind):
    s=path.lstat()
    if (getattr(s,'st_file_attributes',0)&getattr(stat,'FILE_ATTRIBUTE_REPARSE_POINT',0x400) or
            not (stat.S_ISDIR(s.st_mode) if kind=='dir' else stat.S_ISREG(s.st_mode))):
        raise ValueError('unsafe '+kind+': '+str(path))
def digest(p):
    d=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):d.update(block)
    return d.hexdigest()
def verify(base):
    root=Path(base).absolute();unlinked(root,'dir'); manifest=root/NAME;unlinked(manifest,'file')
    expected={};marked={}
    for line in manifest.read_text(encoding='utf-8-sig').splitlines():
        m=re.fullmatch(r'([0-9a-fA-F]{64})  (.+)',line)
        if not m:raise ValueError('malformed checksum line')
        h,raw=m.groups();normalized=portable_name(raw)
        if normalized in marked or normalized==NAME.casefold():raise ValueError('duplicate or recursive: '+raw)
        marked[normalized]=raw;expected[raw]=h.lower()
    if not expected:raise ValueError('empty manifest')
    actual=set();aliases=set()
    for folder,dirs,files in os.walk(root,followlinks=False):
        for n in dirs+files:
            p=Path(folder)/n;raw=p.relative_to(root).as_posix();key=portable_name(raw)
            if key in aliases:raise ValueError('cross-platform alias: '+raw)
            aliases.add(key);unlinked(p,'dir' if n in dirs else 'file')
            if n in files and raw!=NAME:actual.add(raw)
    if set(expected)!=actual:
        raise ValueError('inventory mismatch: missing='+repr(sorted(set(expected)-actual)[:8])+' unexpected='+repr(sorted(actual-set(expected))[:8]))
    for rel,h in expected.items():
        if digest(root/PurePosixPath(rel))!=h:raise ValueError('digest mismatch: '+rel)
    return {'status':'PASS','verified_regular_files':len(expected),'manifest_sha256':digest(manifest)}
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--root',required=True)
    try: receipt=verify(parser.parse_args().root)
    except (ValueError,OSError,UnicodeError) as e:
        print(json.dumps({'status':'FAIL','reason':str(e)},ensure_ascii=True));sys.exit(1)
    print(json.dumps(receipt,ensure_ascii=True))
