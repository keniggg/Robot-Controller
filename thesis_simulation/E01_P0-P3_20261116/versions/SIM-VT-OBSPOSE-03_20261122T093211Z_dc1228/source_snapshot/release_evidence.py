"""Gather checkable terminal evidence, assert exposure denominators, and write the study ledger."""
from collections import deque
from pathlib import Path
import csv
import json
from make_windows_handoff import file_digest
ROOT=Path(__file__).resolve().parents[1]
def read(p):return json.loads(p.read_text())
def save(p,o):p.write_text(json.dumps(o,indent=2,ensure_ascii=False)+'\n')
def rows(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def main():
    run=ROOT/'raw/physics/formal_001'
    last=deque(maxlen=2)
    with (run/'physics_trace.jsonl').open('rb') as f:
        for row in f:last.append(row)
    (ROOT/'results/final_two_feedback_rows.jsonl').write_bytes(b''.join(last))
    before,terminal=map(json.loads,last)
    assert not before['actual_robot_target_contact'] and terminal['actual_robot_target_contact']
    contacts=[p for p in terminal['all_pairs'] if p['target_finger']]
    assert len(contacts)==1 and contacts[0]['efc_address']>=0 and contacts[0]['normal_force_n']>0 and contacts[0]['distance_m']<0
    stop=read(ROOT/'results/physical_exposure_readback.json')
    audit=read(ROOT/'audit/formal_visual_counts.json');geom=read(ROOT/'results/formal_geometric_admission.json')
    assert stop['formal_attempts']==1 and stop['formal_integrations']==22835 and stop['settling_integrations']==128 and audit['exposures']==audit['formal_detection_records']==0
    assert read(ROOT/'plans/fcl_actual_references/reference_coverage.json')['rows']==35665
    assert all(not rows(ROOT/p) for p in ['results/formal_exposures.csv','results/formal_quality.csv','results/formal_detection.csv','supervision/frame_scores.csv','supervision/branch_scores.csv'])
    lat=rows(ROOT/'results/formal_latency.csv')
    assert len(lat)==27 and all(r['n']=='0' and not r['median_ms'] for r in lat)
    warm=read(run/'predictions/warmup.json')
    assert warm['result']['frame_id']==411 and warm['model_forward_count']==1
    iso=read(run/'isolation_result.json')
    assert not iso['passed'] and not iso['source_changed'] and not iso['import_violations'] and not iso['boundary_attempts']
    ff=read(ROOT/'figures/figure_manifest.json')
    assets=ff['drawn']+ff['guard_stop_diagnostics'];assert len(assets)==6 and ff['unavailable']==[2,3,4,5,6]
    def identity(rec):
        assert file_digest(ROOT/rec['path'])[1]==rec['sha256']
    for g in assets:
        for k in ('source','numeric','inputs','script'):
            if k in g:identity(g[k])
        for asset in g['outputs']:identity(asset)
        sources=read(ROOT/(g.get('source') or g['inputs'])['path'])
        for item in sources['inputs']:identity(item)
    states=[
      ('NEW_INITIALIZATION','PASS','新源独立复位，146 项积分状态可逐位重建'),
      ('SETTLING_STABILITY','PASS','128 步预备沉降，第 28–128 步的 101 个状态稳定'),
      ('A_POSE_REPRODUCTION','PARTIAL','冻结 A 的条件 FK 及限位通过，运行在 move_A 途中停止'),
      ('B_POSE_REPRODUCTION','PARTIAL','冻结 B 的条件 FK 及限位通过，B 段未执行'),
      ('NATIVE_PLANNING','PASS','原生两段规划、受限重定时、35,665 项控制参考及采样间下界核验通过'),
      ('COLLISION_GUARD','PASS','原守卫在首个非预期物理接触步停机；试次的全程无接触条件失败'),
      ('RGBD_CAPTURE','BLOCKED','两组正式曝光均为 0'),
      ('YOLO_A','BLOCKED','A 正式检测调用 0，检测率不可计算'),
      ('YOLO_B','BLOCKED','B 正式检测调用 0，恢复情况不可评价'),
      ('CONFIDENCE_FILTER','BLOCKED','正式帧分母为 0；历史预热的筛选轨迹单列'),
      ('NMS','BLOCKED','正式帧分母为 0；历史预热 NMS 有 1 个输出'),
      ('INSTANCE_MASK','BLOCKED','正式帧分母为 0，无可评分的实例掩码'),
      ('M0_M3_QUALITY','BLOCKED','无正式估计器输入或跟踪输出'),
      ('Q1_Q2','BLOCKED','无正式质量判定，拒识数与覆盖率不可评价'),
      ('DEPTH_VALIDITY','BLOCKED','无正式深度图，目标域和预测域深度比例均不可计算'),
      ('LATENCY','BLOCKED','正式曝光至消费样本为 0；预热与整次 worker 墙钟分别记录'),
      ('ARTIFACT_REPRODUCIBILITY','PASS','有效状态、控制、触发步、空分母、图源逐项核对，包内 SHA-256 和外层双包独立解压回执供核验')]
    with (ROOT/'results/acceptance.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(['criterion','status','evidence']);w.writerows(states)
    save(ROOT/'audit/stop_decision.json',dict(state='ABORTED_AT_MOVE_A_GUARD',return_code=iso['returncode'],stop_reason=stop['formal_reason'],
         formal_index=terminal['step'],source_step=terminal['source_step'],simulation_time_s=terminal['simulation_time_s'],physical_contact=contacts[0],
         physical_source_group_id=terminal['source_group_id'],formal_run_id=terminal['run_id'],formal_dispatch_budget_consumed=True,
         formal_exposures=0,formal_forward_calls=0,offline_supervision_renders=0,additional_trials=0,M0_M6='HOLD',release_scope='seal actual physical records and reports'))
    paths=['audit/stop_decision.json','results/acceptance.csv','audit/parent_geometry_camera.json','audit/detector_camera_identity.json',
       'audit/formal_dispatch_once.json','results/physical_exposure_readback.json','results/formal_stop_geometry.json','results/final_two_feedback_rows.jsonl',
       'raw/independent_settled/trajectory.jsonl','plans/native_reference_admission.json','raw/physics/formal_001/physics_trace.jsonl',
       'raw/physics/formal_001/isolation_result.json','raw/physics/formal_001/predictions/seal.json','raw/physics/formal_001/predictions/warmup.json',
       'results/formal_geometric_admission.json','results/formal_visual_group_metrics.csv','results/formal_latency.csv','figures/figure_manifest.json']
    save(ROOT/'experiment_manifest.json',dict(task='SIM-VT-OBSPOSE-03',trial_state='ABORTED_AT_MOVE_A_GUARD',
        physical_source_group_id=terminal['source_group_id'],formal_run_id=terminal['run_id'],formal_motion_attempts=1,
        settling_steps=128,formal_motion_steps=22835,whole_task_integration_steps=22963,formal_RGBD_exposures={'A':0,'B':0},
        formal_forwards=0,archived_warmup_forwards=1,dynamic_contact_rows=1,actual_supplied_comparison=False,
        planned_schemes={'A':geom['A']['id'],'B':geom['B']['id']},model_sha256=geom['model_sha256'],
        no_hardware=True,M0_M6='HOLD',registered_figures=6,requested_image_dependent_groups_unavailable=[2,3,4,5,6],
        receipts=[dict(path=n,sha256=file_digest(ROOT/n)[1]) for n in paths]))
if __name__=='__main__':main()
