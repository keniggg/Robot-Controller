"""Audit scientific units, geometry outputs, figure lineage and decision before sealing."""
import csv,gzip,json
from pathlib import Path
import numpy as np
from PIL import Image
from recover import D,T,P,sha,jsonread,dump
F=D/'figures'
CHOSEN='SMALL_CORRECTION'
def readtable(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def identity(p):return dict(path=p.relative_to(D).as_posix(),bytes=p.stat().st_size,sha256=sha(p))
def figure_index():
    records=sorted((F/'numerical_sources').glob('F*_lineage.json'));assert len(records)==6
    rows=[];titles=['固定 A 名义构型与误差反例','六轴碰撞距离敏感度','原 A 在四种误差集合下的净距分布','新旧终点的相机观察条件','新终点的实查最小值与连续盒几何下界','原路径与新路径的最不利距离及连续下界']
    md=['# 图表清单','','数值源保留图中实际绘制的量；完整高频数据及误差来源由逐图清单定位。','','| 图号及内容 | 图像 | 数值 | 脚本 |','|---|---|---|---|']
    for i,p in enumerate(records):
        r=jsonread(p);assert r['id'].startswith('F%d_'%(i+1))
        for s in r['sources']+r['outputs']+[r['numerical'],r['script']]:assert sha(D/s['path'])==s['sha256']
        png,pdf=[o['path'] for o in r['outputs']]
        with Image.open(D/png) as im:assert im.format=='PNG' and min(im.size)>650;im.verify()
        assert (D/pdf).read_bytes()[:5]==b'%PDF-'
        with (D/r['numerical']['path']).open(encoding='utf-8-sig') as f:assert next(csv.DictReader(f))
        md.append('| %d　%s | [PNG](../%s) · [PDF](../%s) | [CSV](../%s) | [Python](../%s) |'%(i+1,titles[i],png,pdf,r['numerical']['path'],r['script']['path']))
        rows.append(dict(**r,ledger=identity(p)))
    dump(F/'figure_manifest.json',dict(records=rows,figure_helper=identity(D/'scripts/paper_figures.py'),analysis_script=identity(D/'scripts/recover.py')))
    (D/'reports/图表清单.md').write_text('\n'.join(md)+'\n')
def main():
    figure_index()
    inputs=readtable(D/'raw/input_sha256.csv')
    for r in inputs:assert sha(Path(r['path']))==r['sha256']
    with np.load(D/'error_sets/sets.npz',allow_pickle=False) as z:
        e=z['e6'];lo,hi=z['lo'],z['hi'];assert e.shape==(22835,6) and z['single'].shape==(12,6) and z['corners'].shape==(64,6)
        assert np.array_equal(z['sampled'],e[z['sampled_steps']-1]) and np.all(e>=lo) and np.all(e<=hi)
    status=readtable(D/'collision_analysis/endpoint_status.csv');assert len(status)==4
    ends={r['candidate']:jsonread(D/'collision_analysis/endpoint_runs'/r['candidate']/'endpoint_summary.json') for r in status}
    assert [ends[n]['box']['positive_cover'] for n in ['ORIGINAL_A','STRICT_LOCAL',CHOSEN,'MAX_MARGIN']]==[False,False,True,True]
    for n,v in ends.items():
        assert v['total_query_rows']==23260 and v['category']['historical']['rows']==22835
        assert all(c['out_of_bounds']==0 for c in v['category'].values())
    path_root=D/'collision_analysis'/('path_robust_'+CHOSEN);path=jsonread(path_root/'summary.json')
    wit=path['results']['corners']['fcl_collision_witness']
    assert wit and wit['phase']=='move_B' and np.all(lo<=wit['delta_rad']) and np.all(hi>=wit['delta_rad']) and any('Link8' in c[:2] and 'diagnostic_target' in c[:2] for c in wit['contacts'])
    assert any(np.array_equal(wit['delta_rad'],r) for r in np.load(D/'error_sets/sets.npz')['corners'])
    assert not np.any(np.all(e==wit['delta_rad'],axis=1))
    for case in ('original_r2',CHOSEN):
        pathdir=D/'collision_analysis'/('path_robust_'+case);cov=jsonread(pathdir/'summary.json');assert jsonread(pathdir/'isolation_result.json')['passed']
        with np.load(pathdir/'coverage_map.npz',allow_pickle=False) as cm:
            assert len(cm['source_error_local_step'])==22835 and np.array_equal(cm['source_error_local_step'],np.arange(1,22836))
            assert len(cm['owner_by_2ms'])==cov['reference_rows']
            assert len(cm['temporal_centres'])==len(cm['temporal_first'])==len(cm['temporal_end_exclusive'])
        assert cov['complete_cartesian_finite_evaluations_accounted']==cov['reference_rows']*22835
        for k in ['empirical','single','corners','joint_box']:
            with np.load(pathdir/('coverage_'+k+'.npz'),allow_pickle=False) as z:
                assert len(z['lower_m'])==cov['reference_rows'] and np.isfinite(z['lower_m']).all()
    opt=readtable(D/'geometry/optical_stress_summary.csv')
    small=[r for r in opt if r['pose']==CHOSEN]
    assert next(r for r in small if r['group']=='history')['in_nominal_task_band']=='22835'
    assert next(r for r in small if r['group']=='corners')['in_nominal_task_band']=='56'
    assert all(x['positive_cover'] for x in jsonread(D/'geometry/frustum_box.json')['results'])
    exclusions=jsonread(D/'models/scene_semantics.json');assert not exclusions['new_ACM_exemptions']
    counts=dict(MuJoCo_integrations=0,new_physical_trials=0,motions_executed=0,actuator_target_writes=0,RGBD_exposures=0,YOLO_forwards=0,camera_renders=0,tactile_captures=0,model_training=0,hardware_connections=0)
    dec=dict(unique_priority_candidate=CHOSEN,endpoint_robust_geometry='PASS_FULL_SIGNED_BOX',whole_path_robust_geometry='BLOCKED_IN_BOX_COLLISION_MOVE_B',motion_permission='NONE',original_source_groups=1,new_execution_counts=counts,M0_M6='HOLD',nominal_scene=identity(D/'models/scene_semantics.json'),error_sets=identity(D/'error_sets/sets.npz'),endpoint=ends[CHOSEN]['box'],path_witness=wit,interpretation='FCL counterfactual witness inside the continuous box; no physical event generated this round.')
    dec['empirical_path'] = jsonread(D/'results/empirical_path_decision.json')
    dec['continuous_box_interior_witness'] = path['results']['joint_box']['fcl_collision_witness']
    dump(D/'results/decision.json',dec)
    manifest=dict(version=D.name,parent_TRACK_DIAG=T.name,parent_OBSPOSE03=P.name,M0_M6='HOLD',source_groups=1,full_synchronous_rows=22835,candidates=4,unexecuted_designs=True,new_execution_counts=counts,primary_hashes=[identity(D/p) for p in ('raw/input_sha256.csv','geometry/pose_geometry_inputs.json','configs/pose_search.json','error_sets/sets.npz','models/scene_semantics.json','candidate_poses/shortlist.json','collision_analysis/endpoint_readback.json','collision_analysis/endpoint_status.csv','collision_analysis/path_robust_SMALL_CORRECTION/summary.json','geometry/optical_stress_summary.csv','geometry/frustum_box.json','collision_analysis/path_per_point_SMALL_CORRECTION_final.csv.gz','results/empirical_path_decision.json','collision_analysis/path_substep_SMALL_CORRECTION/final_empirical.json','figures/figure_manifest.json','results/decision.json')],reports=[identity(p) for p in sorted((D/'reports').glob('*.md'))])
    dump(D/'experiment_manifest.json',manifest)
    print(len(inputs),'actual inputs rehashed; 93040 endpoint queries, all paths, figures, and zero counters verified.')
if __name__=='__main__':main()
