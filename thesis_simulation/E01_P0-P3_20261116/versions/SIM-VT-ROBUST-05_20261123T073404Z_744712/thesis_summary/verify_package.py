"""Usage: python thesis_summary/verify_package.py --root <freshly extracted ZIP root>."""
import argparse,hashlib,sys
from pathlib import Path,PurePosixPath
ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,default=Path(__file__).resolve().parents[1]);args=ap.parse_args()
root=args.root.resolve()
manifest=root/'PACKAGE_SHA256SUMS'
if not manifest.is_file():sys.exit('Missing PACKAGE_SHA256SUMS: select one extracted package.')
def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as fp:
        for buf in iter(lambda:fp.read(1024*1024),b''):h.update(buf)
    return h.hexdigest()
expected={}
for line in manifest.read_text(encoding='utf-8').splitlines():
    h,rel=line.split('  ',1);n=PurePosixPath(rel)
    if len(h)!=64 or n.is_absolute() or '..' in n.parts or '\\' in rel or rel in expected:sys.exit('Invalid entry: '+rel)
    expected[rel]=h
actual={p.relative_to(root).as_posix() for p in root.rglob('*') if p.is_file()}
missing=set(expected)-actual
extra=actual-set(expected)-{manifest.name}
if missing or extra:sys.exit('Missing / additional files: '+str((sorted(missing),sorted(extra))))
for name,h in expected.items():
    if digest(root/name)!=h:sys.exit('SHA-256 mismatch: '+name)
print('PASS',len(expected),'files')
