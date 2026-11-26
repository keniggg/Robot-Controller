"""Copy byte-identical inputs for Windows review. Offline execution still needs the pinned Ubuntu runtime."""
import csv, shutil, sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from sources import ROOT,sha,V,VERS,verified,save,write_rows
dest=ROOT/'audit/frozen_inputs'
rows=[]
def cp(src,target):
    target.parent.mkdir(parents=True,exist_ok=True)
    with target.open('xb') as out, src.open('rb') as inp:
        shutil.copyfileobj(inp,out)
    assert sha(src)==sha(target)
    rows.append(dict(original=str(src),portable=str(target.relative_to(ROOT)),sha256=sha(target)))
for label,names in {
    'prep':['models/stop_bench/model.xml','models/stop_bench/scene_contract.json','geometry/pair_roster.csv','geometry/joint_limits.csv','configs/planning_limit_provenance.json','source/stop_owner.py','source/stop_owner_adapter.py'],
    'a':['bench_trajectory/bench_path.npz','bench_trajectory/bench_path.csv','bench_trajectory/bench_path_manifest.json','local_safe_domain/local_safe_domain.json','local_safe_domain/local_safe_domain_certificate.json','local_safe_domain/pair_interval_separators.csv','reachable_sets/zero_step_dynamics.json','reachable_sets/reachable_set_model.json','controller_integration/native_port.py','controller_integration/boundary.py','admission/first_integration.json','tests/legacy_replay/result.json','tests/current_local_cases/summary.json','tests/hold_protocol.json','tests/step0_capability.json']
}.items():
    if label=='prep':
        names=names+[p.relative_to(VERS/V['prep']).as_posix() for p in sorted((VERS/V['prep']/'models/stop_bench/assets').iterdir()) if p.is_file()]
    for name in names:
        cp(verified(label,name),dest/label/name)
cp(verified('a','handoff_tools/verify_package.py'),ROOT/'audit/verify_package.py')
task=Path('/home/zhuyupei/.codex/attachments/87880338-a39b-44d6-a2a2-3fec2fc26e3e/已粘贴的文本.txt')
cp(task,ROOT/'audit/任务原文.txt')
write_rows('audit/handoff_input_sources.csv',rows)
print(len(rows),'portable inputs checked')
