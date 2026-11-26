"""Validate new P3-R figures by deleting only owned derived image copies and rebuilding."""
import argparse
import datetime as dt
import json
from pathlib import Path
import shutil
import sys
import time
import uuid
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'project/visualization'))
from p3r_figures import check_storage,execution_gate,generate,read,sha,write


def run(root):
 root=Path(root).resolve();check_storage(root,root/'results');execution_gate(root)
 manifest=root/'figure_manifest.json';source_manifest_hash=sha(manifest);fm=read(manifest)
 entries=fm.get('figures',[])
 if not entries:raise ValueError('No canonical new P3-R figures to validate')
 canonical=[]
 for e in entries:
  for kind in ['png','pdf']:
   p=Path(e[kind+'_path']).resolve()
   if root not in p.parents:raise RuntimeError('Canonical figure must be inside new P3-R root: '+str(p))
   if sha(p)!=e['sha256'][kind]:raise ValueError('Canonical figure hash does not match new manifest: '+str(p))
   canonical.append((p,kind,e['sha256'][kind]))
 testroot=root/'results'/('figure_rebuild_validation_'+dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+uuid.uuid4().hex[:8]);copies=testroot/'owned_test_copies';copies.mkdir(parents=True,exist_ok=False);before={str(p):h for p,k,h in canonical};deleted=[];started=time.perf_counter()
 try:
  for p,kind,h in canonical:
   execution_gate(root);q=copies/kind/p.name;q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
   if sha(q)!=h:raise ValueError('Derived test copy differs: '+str(q))
   # Only this newly created, hash-verified image copy is removed. The canonical and raw data are never deleted.
   q.unlink();deleted.append({'path':str(q),'sha256_before_delete':h})
  execution_gate(root);regenerated=testroot/'regenerated';generate(root,regenerated)
  comparisons=[]
  for p,kind,h in canonical:
   q=regenerated/('thesis_png' if kind=='png' else 'thesis_pdf')/p.name;actual=sha(q);comparisons.append({'canonical':str(p),'regenerated':str(q),'expected_sha256':h,'actual_sha256':actual,'equal':h==actual})
  unchanged=all(sha(p)==h for p,kind,h in canonical) and sha(manifest)==source_manifest_hash
  result={'status':'PASS' if unchanged and all(x['equal'] for x in comparisons) else 'FAIL','figure_count':len(entries),'file_count':len(canonical),'source_figure_manifest_sha256':source_manifest_hash,'engine_sha256':sha(root/'project/visualization/p3r_figures.py'),'validator_sha256':sha(Path(__file__)),'comparisons':comparisons,'canonical_figures_and_manifest_unchanged':unchanged,'deleted_only_owned_derived_test_copies':deleted,'raw_data_deleted':False,'old_parent_outputs_modified':False,'wall_seconds':time.perf_counter()-started,'scope':'New P3-R saved-data figure reconstruction; not physics or vision re-execution'}
  write(testroot/'validation.json',result);write(root/'reports/figure_rebuild_validation.json',result)
  if result['status']!='PASS':raise RuntimeError('New P3-R figure reconstruction differs; see '+str(testroot/'validation.json'))
  print(json.dumps({'status':'PASS','figures':len(entries),'files':len(canonical),'testroot':str(testroot)}))
 except Exception as exc:
  failure={'status':'PAUSED' if 'PauseRequested' in type(exc).__name__ else 'FAIL','error':str(exc),'deleted_only_owned_test_copies':deleted,'canonical_expected_sha256':before,'raw_data_deleted':False,'source_figure_manifest_sha256':source_manifest_hash}
  write(testroot/'partial_validation.json',failure);write(root/'reports/figure_rebuild_validation.json',failure);raise

if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True);a=p.parse_args();run(a.root)
