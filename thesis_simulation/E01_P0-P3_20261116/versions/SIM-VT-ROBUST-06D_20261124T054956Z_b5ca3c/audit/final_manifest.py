"""Record the decision, data lineage, readback and argument boundaries before sealing."""
from io06d import *
from sys import argv
assert get(ROOT/'audit/final_readback.json')['status']=='PASS'
key=['audit/任务原文.txt','audit/baseline.json','audit/primary_sources.csv','audit/portable_inputs.csv','terminal_sets/terminal_set_certificate.json','nonlinear_invariance/global_real_enclosure.json','admission/equality_submap_certificate.json','admission/whole_mass_certificate.json','admission/finite_energy_certificate.json','settling_criteria/policy.json','prefix_coverage/coverage.json','prefix_coverage/timing_subcases.csv','tests/20项回归覆盖.csv','tests/quadratic_edge_receipt.json','tests/final_review_receipt.json','wallclock_monitor/receipt.json','wallclock_monitor/exit_paths.json','admission/decision.json','admission/准入矩阵.csv','admission/首次积分预算.json','thesis_draft/第一阶段论文初稿.md','thesis_draft/06D终端与准入.md','thesis_draft/复核回执.json','phase2_preparation/实验矩阵.json','phase2_preparation/第二阶段执行协议.md','thesis_figures/figure_manifest.json','reports/SIM-VT-ROBUST-06D_总体进度与首次积分准入.md','reports/P1_终端非线性.md','reports/P6_软件回归.md','reports/复现与Windows交接.md','audit/final_readback.json']
assert len(key)==len(set(key))
a=get(ROOT/'admission/decision.json')
put('experiment_manifest.json',dict(version=ROOT.name,task='SIM-VT-ROBUST-06D',result=a['result'],gate_counts=a['matrix_counts'],frozen_inputs=get(ROOT/'audit/baseline.json')['parent_manifest_hashes'],
    output_primary_sha256={p:sha(ROOT/p) for p in key},scope='historical single-configuration discrete mathematical states and offline software checks; historical visual physical runs kept separate',
    initial_integration_budget=0,actual_actions=a['actual_actions'],qualified_motion=False,M0_M6='HOLD',mutable_production_files=[],figures='thesis_figures/figure_manifest.json',full_inventory='SHA256SUMS',separate_zip_receipts='handoff/双包独立解压回执.json'))
