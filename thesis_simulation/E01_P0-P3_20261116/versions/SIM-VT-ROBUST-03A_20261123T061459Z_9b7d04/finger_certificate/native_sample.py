"""Paired distance-only checks at interior stations. No simulator or control interfaces."""
import csv
import json
import os
import sys
from pathlib import Path

here=Path(__file__).resolve().parent
plan=json.loads((here/'sample_plan.json').read_text())
if os.environ.get('INTEGRATED_SANDBOX')!='1':
    raise SystemExit('Original isolation required')
out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
if out.resolve() != (here/'native_static_run').resolve(): raise ValueError('unexpected output')
sys.path.insert(0,plan['adapter_directory'])
from endpoint_native import query
queries=plan['queries']
rows,meta=query([q['q8'] for q in queries],True,receipt=True)
assert len(rows)==len(queries) and meta['source_sha256']==plan['source_sha256']
names=['station','error','finger_state']+['q'+str(i) for i in range(1,9)]+['bounds','collision','contacts','world_a','world_b','self_a','self_b','world','self','Link7_table','Link7_carton','Link8_table','Link8_carton']
with (out/'fcl_rows.csv').open('x',newline='') as f:
    w=csv.DictWriter(f,fieldnames=names);w.writeheader()
    for q,r in zip(queries,rows):
        assert q['q8']==list(map(float,r['q8_readback']))
        row={k:q[k] for k in ('station','error','finger_state')}
        row.update({'q'+str(i+1):v for i,v in enumerate(q['q8'])})
        row.update({k:r[k] for k in ('bounds','collision','contacts','world_a','world_b','self_a','self_b','world','self')});row.update(r['pairs'])
        w.writerow(row)
(out/'fcl_metadata.json').write_text(json.dumps(meta,indent=2)+'\n')
