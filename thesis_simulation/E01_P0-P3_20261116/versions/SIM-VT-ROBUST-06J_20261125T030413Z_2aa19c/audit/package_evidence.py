"""Make portable, byte-verified copies of the exact published certificate inputs."""
import hashlib
import json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
files=json.loads((ROOT/'bench_evidence/source_hashes.json').read_bytes())['files']
records=[]
known={}
for item in json.loads((ROOT/'historical_mjb_identity.json').read_bytes())['sources']:
    known[item['sha256']]=item['snapshot']
for item in files:
    sha=item['sha256']
    src=ROOT.parent/item['relative_to_versions']
    raw=src.read_bytes()
    if len(raw)!=item['size'] or hashlib.sha256(raw).hexdigest()!=sha:raise ValueError(str(src))
    dest=Path(known.get(sha,'certificate_inputs/'+item['key']))
    p=ROOT/dest;p.parent.mkdir(exist_ok=True,parents=True)
    if p.exists():
        if p.read_bytes()!=raw:raise ValueError(str(p))
    else:
        with p.open('xb') as f:f.write(raw)
    records.append(dict(source_key=item['key'],snapshot=dest.as_posix(),sha256=sha,bytes=len(raw)))
    known[sha]=dest.as_posix()
(ROOT/'audit/certificate_sources_portable.json').write_text(json.dumps(records,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
