"""Copy only pinned, versioned evidence used for this requalification."""
from prepare_inputs import ROOTS,use,IDX,put,OUT
from pathlib import Path
import json,hashlib
def main():
 for stage in ('terminal_set','prefix_247','timing_493','inflight_986'):
  use('02','validators/'+stage+'_check.py')
 for rel in ('validators/evidence.py','validators/evaluate.py','validators/branches.py'):
  use('02',rel)
 for p in (ROOTS['02']/'validators/basis').iterdir():
  if p.is_file():use('02','validators/basis/'+p.name)
 for p in sorted((ROOTS['A']/'controller_integration').glob('static_*/result.json')):
  if json.loads(p.read_text()).get('compiled_mjb_sha256'):use('A',p.relative_to(ROOTS['A']).as_posix())
 use('E','interval_branch_bound/setup_model.py')
 use('E','nonlinear_invariance/export.py')
 x=json.loads((OUT/'inputs/F/implicitfast_error/native_transfer.json').read_text())
 for path,h in x['sources'].items():
  version,rel=path.split('/',1);cand=[k for k,p in ROOTS.items() if p.name==version]
  if cand:f=use(cand[0],rel)
  else:
   assert '06B_' in version
   ROOTS['B']=OUT.parent.parent/version;f=use('B',rel)
  assert hashlib.sha256(f.read_bytes()).hexdigest()==h
 put(OUT/'extra_input_manifest.json',IDX)
if __name__=='__main__':main()
