"""Cross-check the scientific ledger and generate experiment and figure manifests before archive packaging."""
from pathlib import Path
import csv, json, hashlib
import numpy as np
from PIL import Image
D=Path(__file__).resolve().parents[1]
F=D/'figures'
titles=['六轴跟踪误差时间线','参考位置与实际反馈','Link8 与 carton 的净距','停机前一步与停机步的 Link8 几何','逐关节替换及联合扰动','四条候选路径的碰撞裕量','原位置伺服的负载分解']
def read(rel):
    return json.loads((D/rel).read_text())
def table(rel):
    with (D/rel).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1<<20),b''):h.update(block)
    return h.hexdigest()
def record(rel):
    path=D/rel
    return dict(path=str(rel),bytes=path.stat().st_size,sha256=sha(path))
def write(path,rows):
    path.write_text(json.dumps(rows,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
def index():
    lineage=sorted((F/'numerical_sources').glob('F*_lineage.json'))
    assert len(lineage)==7
    rows=[]
    md=['# 论文图表清单','','每张图来自同一封存物理源。图 4 展示最后两个真实状态；停止后的物理状态没有采样。图 5 的替换与图 6 的候选姿态属于静态反事实。','','| 图 | PNG | PDF | 数值及绘图代码 |','|---|---|---|---|']
    for i,path in enumerate(lineage):
        rec=json.loads(path.read_text())
        for item in [rec['script'],rec['numeric'],*rec['sources'],*rec['outputs']]:
            assert sha(D/item['path'])==item['sha256'],item
        png,pdf=rec['outputs']
        with Image.open(D/png['path']) as im:
            assert im.format=='PNG' and min(im.size)>600
            im.verify()
        with (D/pdf['path']).open('rb') as f:assert f.read(5)==b'%PDF-'
        assert table(rec['numeric']['path'])
        rec['lineage_file']=record(path.relative_to(D))
        rows.append(rec)
        md.append(f"| {i+1}　{titles[i]} | [PNG](../{png['path']}) | [PDF](../{pdf['path']}) | [CSV](../{rec['numeric']['path']}) · [脚本](../{rec['script']['path']}) |")
    write(F/'figure_manifest.json',dict(figures=rows,source_groups=1,rendered_new_camera_frames=0,shared_plotting_code=record('source_snapshot/thesis_figures.py')))
    (D/'reports/图表清单.md').write_text('\n'.join(md)+'\n',encoding='utf-8')
def main():
    index()
    inp=read('audit/source_verification.json'); inputs=table('raw/input_sha256.csv')
    assert len(inputs)==48 and all(sha(Path(r['absolute_path']))==r['sha256'] for r in inputs)
    old=read('results/reference_native_readback.json'); assert len(old['batch_sources'])==45 and old['unique_reference_rows']==35665
    assert all(sha(Path(r['path']))==r['sha256'] for r in old['batch_sources'])
    pair=table('collision_analysis/pair_distance_timeline.csv')
    assert len(pair)==22836
    with np.load(D/'tracking/joint_feedback.npz',allow_pickle=False) as z:
        assert np.array_equal(z['source_step'],np.arange(128,22964))
        assert np.allclose(z['sim_time'],z['source_step']*.002,atol=1e-8,rtol=0)
        assert np.all(np.diff(z['monotonic_ns'])>0)
        assert all(np.allclose(z['q_native'][:,i]-z['ctrl'][:,i],z['error'][:,i]) for i in range(8))
        assert np.allclose(np.array([float(r['clock_s']) for r in pair]),z['sim_time'])
    actual=np.array([float(r['actual_pair_m']) for r in pair]);assert np.all(actual[:-1]>0) and np.argmin(actual[:-1])==22834 and np.isclose(actual[-1],-3.620420e-6,atol=1e-12,rtol=0)
    fcl=read('candidate_trajectories/plan/stop_actual_fcl.json')['rows']
    assert [r['readback']['collision'] for r in fcl]==['false','true','false','true']
    cw=read('candidate_trajectories/admission_decision.json')
    assert cw['motion_admission']=='BLOCKED' and cw['authorized_candidate'] is None
    counts=[v['within_limits_collision'] for v in cw['endpoint_witness_summary']['A'].values()]
    assert counts==[20,1,64]
    comp=table('candidate_trajectories/candidate_comparison.csv');fp=table('figures/numerical_sources/F6_candidate_margins.csv')
    for r,p in zip(comp,fp):
        assert r['candidate']==p['route'] and r['error_envelope_decision']=='BLOCKED' and r['nominal_continuous_pass']=='True'
        for a,b in [('nominal_fcl_lower_mm','nominal_world_continuous_lower_mm'),('empirical_lower_mm','world_lower_empirical_mm'),('individual_lower_mm','world_lower_single_mm'),('joint_box_lower_mm','world_lower_box_mm'),('hull_carton_sparse_empirical_min_mm','sampled_signed_pair_min_mm')]:
            assert abs(float(r[a])-float(p[b]))<1e-10
    assert len(comp)==len(fp)==4
    decision=dict(motion_admission='BLOCKED',development_candidate='VIA_PITCH',approved_motion=None,formal_observation='NOT_AUTHORIZED',M0_M6='HOLD',
        fixed_endpoint_A_counterexample='Apply the archived eight-axis error at formal local step 22835 to frozen A; both original engines report fingers against the table.',independent_physical_sources=1,
        receipt=record('candidate_trajectories/admission_decision.json'))
    write(D/'results/decision.json',decision)
    manifest=dict(study=D.name,parent_archive=inp['parent'],parent_manifest_sha256=inp['parent_manifest_sha256'],observed_source_groups=1,
        source_group_ids=inp['source_groups'],historical_formal_steps=22835,feedback_records_including_boundary=22836,archived_reference_rows=35665,
        new_physical_steps=0,new_trials=0,new_exposures=0,new_yolo_forwards=0,hardware_connections=0,
        historic_guard='PREGRASP_UNEXPECTED_PHYSICAL_CONTACT',motion_admission='BLOCKED',development_candidate='VIA_PITCH',M0_M6='HOLD',
        historical_coverage_end='move_A terminated; no post-contact feedback and no formal A/B exposures',
        evidence_classes=['reference-based FCL','actual feedback replay','counterfactual static geometry','candidate trajectory simulation-free analysis'],
        model_sha256=read('collision_analysis/distance_summary.json')['model_sha256'],
        indexes=[record(k) for k in ['raw/input_sha256.csv','audit/source_verification.json','results/reference_native_readback.json','tracking/tracking_input_receipt.json','collision_analysis/distance_summary.json','sensitivity/joint_summary.json','results/force_balance.json','candidate_trajectories/candidate_comparison.csv','figures/figure_manifest.json','results/decision.json']],
        reports=[record(p.relative_to(D)) for p in sorted((D/'reports').glob('*.md'))])
    write(D/'experiment_manifest.json',manifest)
    print('Validated 48 source identities, 45 original FCL batches, 22836 time-aligned poses, terminal geometry, 4 counterfactual states, 4 candidates and 7 figure lineages.')
if __name__=='__main__':main()
