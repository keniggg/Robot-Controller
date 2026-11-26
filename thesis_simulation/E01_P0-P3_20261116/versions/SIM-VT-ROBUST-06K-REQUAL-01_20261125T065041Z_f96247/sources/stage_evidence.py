"""Preserve pinned inputs used by the numerical and control consumers in the portable package."""
from pathlib import Path
import csv,json,shutil,hashlib
from freeze import R,V,D2,D3,E,F,P,sh
def copy(a,b):
 b.parent.mkdir(exist_ok=True,parents=True)
 if not b.exists():shutil.copyfile(a,b)
 assert sh(a)==sh(b)
def main():
 dest=R/'checks';inventory=[]
 def put(a,b,h):
  assert sh(a)==h,str(a);copy(a,b);inventory.append(dict(source=str(a),destination=b.relative_to(R).as_posix(),sha256=h,bytes=b.stat().st_size))
 rows=json.loads((D2/'SOURCE_FREEZE_FINAL.json').read_bytes())['rows']
 for r in rows:
  a=Path(r['original_path'])
  if r['role'] in {'bench geometry','bench scene authority','bench MJCF source'}:
   b=R/'sources'/'bench'/('assets' if r['role']=='bench geometry' else '')/a.name
   put(a,b,r['parent_and_current_sha256'])
 frozen=D3/'requalification_orchestrator/frozen_validators'
 valid={n:h for h,n in (line.split('  ',1) for line in (D3/'SHA256SUMS').read_text().splitlines())}
 for a in sorted(frozen.rglob('*')):
  if a.is_file():put(a,dest/'base'/a.relative_to(frozen),valid[a.relative_to(D3).as_posix()])
 for d,n,b in [(P,'source/stop_owner.py','stop_owner.py'),(P,'source/stop_owner_adapter.py','stop_owner_adapter.py'),
               (E,'bench_single_axis/bench_path.npz','bench_path.npz'),(F,'native_launcher_06f/initial.bin','historical_108.bin')]:
  book={n:h for h,n in (line.split('  ',1) for line in (d/'SHA256SUMS').read_text().splitlines())}
  put(d/n,dest/'ownership'/b,book[n])
 (R/'sources/packaged_inputs.json').write_text(json.dumps(inventory,indent=2,ensure_ascii=False)+'\n')
if __name__=='__main__':main()
