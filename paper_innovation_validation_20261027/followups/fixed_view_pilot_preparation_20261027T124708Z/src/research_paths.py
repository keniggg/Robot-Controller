"""New explicit boundary for reused pure helpers; no historical fallback."""
import hashlib,json
from pathlib import Path
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
class MappingError(ValueError):pass
def no_alias(value):
    p=Path(value).absolute()
    if '..' in p.parts or any(q.is_symlink() for q in (p,)+tuple(p.parents)):
        raise MappingError('path traversal or alias forbidden')
    return p
def run_root():return ROOT/'runs'
def checked_output(value):
    p=Path(value)
    if not p.is_absolute():p=run_root()/p
    p=no_alias(p)
    if run_root() not in p.parents:raise MappingError('output outside new run root')
    return p
def load_context():
    value=json.loads((ROOT/'sources/context.original.json').read_text())
    value.update(code_dir=str(HERE),run_dir=str(run_root()))
    return value
def frozen_source(identity):
    names={'collector_legacy':'legacy_capture.py','upstream_depth':'upstream_depth.py','geometry_bitmap':'geometry_helpers.py'}
    if identity not in names:raise MappingError('unknown helper identity')
    p=no_alias(HERE/'vendor'/names[identity])
    rows=json.loads((HERE/'reuse_mapping.json').read_text())['entries']
    if len({r['copy'] for r in rows})!=len(rows):raise MappingError('ambiguous copy mapping')
    selected=[r for r in rows if r['copy']==str(p)]
    if len(selected)!=1:raise MappingError('missing or ambiguous full path mapping')
    r=selected[0]
    old=json.loads((ROOT/'sources/path_mapping.json').read_text())['entries']
    if sum(x==r for x in old)!=1:raise MappingError('mapping differs from retained provenance')
    if hashlib.sha256(p.read_bytes()).hexdigest()!=r['sha256']:raise MappingError('wrong source SHA')
    return p
