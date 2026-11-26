"""Verify the exact parent bytes; create only a new research inventory or repeat a readback."""
import csv, hashlib,json,sys
from pathlib import Path
from shutil import copyfile
ROOT=Path(__file__).resolve().parents[1]
VERS=ROOT.parent
PREP='SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
PRE=VERS/PREP
def sha(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()
def catalog(d):
    return {n:h for h,n in (x.split('  ',1) for x in (d/'SHA256SUMS').read_text().splitlines())}
def write(p,data):
    with p.open('x',encoding='utf-8') as f:json.dump(data,f,ensure_ascii=False,indent=2)
files={
 PREP:sorted(set([str(p.relative_to(PRE)) for p in (PRE/'models/stop_bench').rglob('*') if p.is_file()]+
 ['geometry/pair_roster.csv','geometry/joint_limits.csv','geometry/source_hashes.json','geometry/local_geometry_domain.json','geometry/range_receipt.json','geometry/compiled_identity.json','geometry/fcl_bench_static','geometry/fcl_static.cpp','geometry/static_fcl_pairs.csv','audit/fcl_binary.json','source/stop_owner.py','source/stop_owner_adapter.py','source/measurement.py','source/measurement_geometry.py','source/measurement_clearance.py','source/bench_clearance.py','source/shadow_handoff.py','source/verify_package.py','source/seal.py','configs/planning_limit_provenance.json','results/decision.json','tests/owner_tests.py','tests/shadow_handoff_cases.py','tests/measurement_cases.py','owner_audit/source_identities.json','owner_audit/interfaces.csv','isolation/probe_xmcbi0_h/measured/metrics.json'])),
 'SIM-VT-ROBUST-05_20261123T073404Z_744712':['raw_index/history_summary.json','thesis_summary/第一阶段实验台账.csv','path_clearance/four_segments_summary.csv','segment_protocols/frozen_segment_parameters.json','results/停止决策.json'],
 'SIM-VT-ROBUST-04A_20261123T070016Z_173aff':['results/decision.json','certificate_binding/coverage.json'],
 'SIM-VT-ROBUST-02_20261123T031125Z_069836':['results/decision.json','results/design_analytic_limits.csv','candidate_paths/B/trajectory.npz'],
 'SIM-VT-M3-INDEP-01_20261122T042025Z_e2d526':['results/acceptance.json','results/coobs/coobservation_summary.json'],
 'SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9':['results/acceptance.json','results/coobs/coobservation_summary.json']}
def main():
    verify='--readback' in sys.argv
    rows=[]
    for version,names in files.items():
        p=VERS/version; idx=catalog(p); manifest=sha(p/'SHA256SUMS')
        for name in names:
            file=p/name; actual=sha(file)
            if idx.get(name)!=actual:raise ValueError(str(file))
            rows.append(dict(version=version,file=name,sha256=actual,bytes=file.stat().st_size,manifest_sha256=manifest))
            if version==PREP and (name.startswith('models/') or name in ('geometry/pair_roster.csv','geometry/joint_limits.csv','source/stop_owner.py','source/stop_owner_adapter.py','source/measurement.py','source/measurement_geometry.py','source/measurement_clearance.py','source/bench_clearance.py','source/shadow_handoff.py','geometry/fcl_static.cpp','geometry/fcl_bench_static')):
                dst=ROOT/'audit/frozen_parent'/name
                if not verify:
                    dst.parent.mkdir(parents=True,exist_ok=True)
                    if dst.exists():raise FileExistsError(dst)
                    copyfile(file,dst)
                if sha(dst)!=actual:raise ValueError(str(dst))
    ref=json.loads((PRE/'models/stop_bench/scene_contract.json').read_bytes())
    sources=json.loads((PRE/'owner_audit/source_identities.json').read_bytes())
    # Some audited source entries are directories/metadata in other tasks. Only verify the exact declared files.
    for k,r in sources.items():
        if sha(Path(r['path']))!=r['sha256']:raise ValueError(k)
    claims={'model_hash':sha(PRE/'models/stop_bench/model.xml'),'scene_hash':sha(PRE/'models/stop_bench/scene_contract.json'),
      'mesh_hash':ref['asset_sha256'],'joint_limit_hash':sha(PRE/'geometry/joint_limits.csv'),'controller_config_hash':sha(PRE/'models/stop_bench/model.xml'),
      'servo_source':'eight MJCF position elements, equality and integration options in this exact XML',
      'stop_owner_source_hash':sha(PRE/'source/stop_owner.py'),'measurement_source_hash':sha(PRE/'source/measurement.py'),
      'approved_pair_roster_hash':sha(PRE/'geometry/pair_roster.csv'),'reference_q8':ref['bench_static_inspection_q8'],'actual_historical_q8_metadata':ref['historical_actual_q8_metadata'],
      'production_sources':{k:{a:r[a] for a in ('path','sha256')} for k,r in sources.items()},'bench_identity':'independent stop_bench, no carton'}
    for n,h in ref['asset_sha256'].items():assert sha(PRE/'models/stop_bench/assets'/n)==h
    if verify:
        assert rows==json.loads((ROOT/'audit/source_lineage.json').read_bytes()) and claims==json.loads((ROOT/'audit/frozen_identity.json').read_bytes())
    else:
        write(ROOT/'audit/source_lineage.json',rows);write(ROOT/'audit/frozen_identity.json',claims)
    print(len(rows),'sealed inputs;',len(sources),'original source identities verified')
if __name__=='__main__':main()
