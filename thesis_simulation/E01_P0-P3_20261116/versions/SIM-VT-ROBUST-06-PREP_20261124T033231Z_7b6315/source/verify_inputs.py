"""Verify every selected predecessor file against its sealed, relative-path digest."""
import argparse, csv, hashlib, json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
PARENT=ROOT.parent
def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''): h.update(block)
    return h.hexdigest()
SOURCES={
 'SIM-VT-ROBUST-05_20261123T073404Z_744712':['experiment_manifest.json','results/停止决策.json','raw_index/history_summary.json','controller_audit/source_evidence_with_config.csv','stop_response/stop_metrics.csv','path_clearance/four_segments_summary.csv','segment_protocols/frozen_segment_parameters.json','thesis_summary/第一阶段实验台账.csv'],
 'SIM-VT-ROBUST-04A_20261123T070016Z_173aff':['results/decision.json','certificate_binding/coverage.json','certificate_binding/verified_certificate_readback.json','source_snapshot/launch_once.py'],
 'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04':['restore_design/locked_inputs.json','finger_certificate/native_platform/simulation_validation/child_bootstrap.py'],
 'SIM-VT-ROBUST-02_20261123T031125Z_069836':['candidate_paths/B/trajectory.npz','results/design_analytic_limits.csv'],
}
def main(output):
    rows=[]
    for version,names in SOURCES.items():
        p=PARENT/version
        catalog=p/'SHA256SUMS'
        table={name:h for h,name in (s.split('  ',1) for s in catalog.read_text().splitlines())}
        for name in names:
            file=p/name
            expected=table[name]
            actual=digest(file)
            if actual!=expected: raise ValueError(str(file))
            rows.append((version,name,file.stat().st_size,actual,digest(catalog),'MATCH'))
    output.parent.mkdir(parents=True,exist_ok=True)
    with output.open('x',encoding='utf-8',newline='') as out:
        w=csv.writer(out); w.writerow(['parent_version','relative_path','bytes','sha256','manifest_sha256','result']); w.writerows(rows)
    print(len(rows),'verified',output.name)
if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('output',type=Path)
    main(parser.parse_args().output)
