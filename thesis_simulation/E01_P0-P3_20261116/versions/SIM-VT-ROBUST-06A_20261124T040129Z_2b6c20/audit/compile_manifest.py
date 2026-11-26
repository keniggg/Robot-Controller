"""Create study provenance (local SSD only) after successful zero-motion readback."""
import ast
import csv
import hashlib
import json
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def read(rel):
    return json.loads((ROOT / rel).read_bytes())


def dump(name, val):
    with (ROOT / name).open('x',encoding='utf-8') as f:
        json.dump(val,f,ensure_ascii=False,indent=2)
        f.write('\n')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def original_writer():
    parent=ROOT.parent / 'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
    with (parent/'owner_audit/interfaces.csv').open(encoding='utf-8-sig',newline='') as f:
        row=next(r for r in csv.reader(f) if len(r)>3 and r[3]=='_command_arm_joint_positions')
    src=Path(row[0]); assert digest(src)==row[1]
    txt=src.read_text()
    node=next(x for x in ast.parse(txt).body if isinstance(x,ast.ClassDef) and x.name=='MujocoDigitalTwinBackend')
    method=next(x for x in node.body if isinstance(x,ast.FunctionDef) and x.name==row[3])
    lines=txt.splitlines(keepends=True)
    text=''.join(lines[method.lineno-1:method.end_lineno])
    with (ROOT/'audit/原写入函数只读摘录.txt').open('x',encoding='utf-8') as f:
        f.write(text)
    return dict(source=str(src),source_sha256=row[1],module='MujocoDigitalTwinBackend',method=method.name,
                from_line=method.lineno,to_line=method.end_lineno,excerpt_sha256=digest(ROOT/'audit/原写入函数只读摘录.txt'))


def main():
    accepted=read('audit/final_readback.json')
    assert accepted['status']=='PASS_OFFLINE_DELIVERY'
    writer=original_writer()
    decision=read('admission/first_integration.json')
    sources=read('audit/source_lineage.json')
    files={
        'P0':['audit/frozen_identity.json','audit/source_lineage.json',decision['local_start_evidence'],'audit/原写入函数只读摘录.txt'],
        'P1':['local_safe_domain/local_safe_domain.json','local_safe_domain/local_safe_domain_cells.csv','local_safe_domain/local_safe_domain_certificate.json','local_safe_domain/all_native_pairs.csv','local_safe_domain/local_collision_counterexamples.csv'],
        'P2':['reachable_sets/reachable_set_model.json','reachable_sets/stop_reachable_set.csv','reachable_sets/stop_reachable_set_certificate.json','reachable_sets/clearance_over_reachable_set.csv','reachable_sets/stop_margin_report.md','reachable_sets/native_error_budget_target.json'],
        'P3':['bench_trajectory/bench_path.npz','bench_trajectory/bench_path.csv','bench_trajectory/bench_path_manifest.json','bench_trajectory/bench_path_clearance_certificate.json'],
        'P4_P5':['controller_integration/preflight_index.json','controller_integration/native_port.py','controller_integration/boundary.py','measurement/native_sample.py',decision['native_sample_evidence']],
        'P6':['tests/legacy_replay/result.json','tests/current_local_cases/summary.json','tests/current_local_cases/cases.csv','tests/hold_protocol.json','tests/step0_capability.json'],
        'P7':['admission/first_integration.json','admission/首次积分准入矩阵.csv','admission/native_denial.json','admission/试验预算与停机条件.json','admission/watchdog_software_receipt.json'],
        'PHASE_C':['dynamic_trials/未启动回执.json'],
        'thesis':['thesis_summary/第一阶段论文进度.md','thesis_summary/历史静止参考来源.json','figures/figure_manifest.json','audit/final_readback.json'],
        'reports':[p.relative_to(ROOT).as_posix() for p in sorted((ROOT/'reports').glob('*.md'))]}
    by_phase={k:{n:digest(ROOT/n) for n in names} for k,names in files.items()}
    dump('experiment_manifest.json',dict(task='SIM-VT-ROBUST-06A',version=ROOT.name,
        scope='offline local bench geometry, zero-step native derivatives and collision, synthetic software STOP tests',
        source_group_count_new_physical=0,physical_steps_new=0,actuator_dispatches_new=0,
        parent_versions=dict(Counter(x['version'] for x in sources)),source_lineage='audit/source_lineage.json',
        original_writer=writer,model_and_other_identities=decision['hashes'],phase_evidence_sha256=by_phase,
        decision=decision['first_integration'],new_robot_motion='NONE',formal_M0_M6='HOLD',
        integrity='SHA256SUMS across non-handoff contents, each ZIP contains its own PACKAGE_SHA256SUMS.'))
    with (ROOT/'audit/研究资料索引.csv').open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(['phase','artifact','sha256','new_physical_source_groups'])
        for phase,entries in by_phase.items():
            w.writerows((phase,n,h,0) for n,h in entries.items())
    print('Manifest ready:',sum(len(v) for v in by_phase.values()),'phase evidence entries')

if __name__=='__main__':main()
