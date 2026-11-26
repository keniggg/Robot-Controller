"""Verify exact, registered build resources and previous evidence without inspecting any model via the SDK."""
from pathlib import Path
import json,hashlib,csv,os
R=Path(__file__).resolve().parents[1];V=R.parent
def sh(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for b in iter(lambda:f.read(1<<20),b''):h.update(b)
 return h.hexdigest()
def get(p):return json.loads(p.read_bytes())
def out(p,d):p.write_text(json.dumps(d,indent=2,ensure_ascii=False)+'\n')
def version(prefix):p,=V.glob('SIM-VT-ROBUST-'+prefix+'_2*');return p
D2=version('06K-PREBUILD-02');D3=version('06K-PREBUILD-03');D4=version('06K-PREBUILD-04');J=version('06J');F=version('06F');E=version('06E');P=version('06-PREP')
ledger=[];indices={}
def record(p,expected,role):
 measured=sh(p); size=p.stat().st_size
 ledger.append(dict(path=str(p),bytes=size,sha256=measured,expected_sha256=expected,role=role))
 if measured!=expected:raise ValueError('source hash mismatch '+str(p))
def member(parent,n):
 if parent not in indices:
  indices[parent]={k:h for h,k in (line.split('  ',1) for line in (parent/'SHA256SUMS').read_text().splitlines())}
 record(parent/n,indices[parent][n],'sealed parent member')
def source_report():
 for d,files in [(D2,['SOURCE_FREEZE_FINAL.json','BUILD_TOOLCHAIN_IDENTITY.json','CERTIFICATE_REBINDING_READY.csv']),
  (D3,['requalification_orchestrator/STAGE_DEPENDENCY_GRAPH.json']),
  (D4,['admission/GATE_RECEIPT.json','source/PARENT_INPUTS.json']),
  (J,['historical_mjb_identity.json','bench_evidence/source_hashes.json','certificate_rebinding_matrix.csv']),
  (E,['bench_single_axis/bench_path.npz','bench_single_axis/new_initial_108.npy']),
  (F,['native_launcher_06f/initial.bin','native_launcher_06f/identity_receipt.json','prefix_rebinding/final_binding.json']),
  (P,['source/stop_owner.py','source/stop_owner_adapter.py'])]:
  for f in files:member(d,f)
 frozen=get(D2/'SOURCE_FREEZE_FINAL.json')
 for row in frozen['rows']:
  p=Path(row['original_path']); record(p,row['parent_and_current_sha256'],row['role'])
  assert p.stat().st_size==row['parent_and_current_size']
 for x in get(J/'bench_evidence/source_hashes.json')['files']:
  record(V/x['relative_to_versions'],x['sha256'],x['key'])
 tool=get(D2/'BUILD_TOOLCHAIN_IDENTITY.json')
 def visit(tree):
  if isinstance(tree,dict):
   if {'path','sha256'}.issubset(tree):
    loc=Path(tree.get('realpath',tree['path']))
    if not loc.is_absolute():loc=D2/loc
    record(loc,tree['sha256'],'registered toolchain or library')
   else:
    for item in tree.values():visit(item)
  elif isinstance(tree,list):
   for item in tree:visit(item)
 visit(tool['identity'])
 with (R/'sources/CONSUMED.csv').open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=ledger[0]);w.writeheader();w.writerows(ledger)
 out(R/'sources/IDENTITY.json',dict(frozen_xml=frozen['xml_sha256'],source_recipe=frozen['source_recipe_sha256'],mesh_count=frozen['mesh_count'],scene_contract=frozen['canonical_source_recipe']['scene_contract_sha256'],toolchain=tool['identity_sha256'],source_records=len(ledger),
  frozen_source_rows=len(frozen['rows']),case_id=R.name,prior_request_status=get(D4/'admission/GATE_RECEIPT.json')['review_status'],task_text_sha256=sh(R/'audit/user_scope.txt'),legacy_mjb_expected=get(J/'historical_mjb_identity.json')['expected_historical_mjb_sha256']))
if __name__=='__main__':source_report()
