"""Seal the finite ANCHOR-01 screen when no current-scene candidate is admitted."""
import argparse
import csv
import hashlib
import json
from pathlib import Path


def read(p):
    return json.loads(p.read_bytes())


def sha(p):
    h = hashlib.sha256()
    with p.open('rb') as stream:
        for buf in iter(lambda:stream.read(1024*1024),b''):
            h.update(buf)
    return h.hexdigest()


def save(p, value):
    with p.open('x',encoding='utf-8') as stream:
        json.dump(value,stream,ensure_ascii=False,indent=2,allow_nan=False)
        stream.write('\n')


def final(root):
    def reference(name):
        p = root/name
        return dict(path=p.relative_to(root).as_posix(),sha256=sha(p))

    p1=read(root/'raw/p1/p1_result.json')
    p2=read(root/'results/p2_summary.json')
    verified=read(root/'results/anchor_archive_readback.json')
    figures=read(root/'figure_manifest.json')
    assert p1['status']=='P1_CONTRASTS_PASS'
    assert p2['current_scene_qualified']==0 and p2['actual_candidate_count']==p2['prescribed_candidate_count']
    assert verified['new_physical_steps']==0 and not verified['physical_attempts']
    checked=p2['actual_candidate_count']
    previews=p2['current_scene_static_previews']
    outcomes={
        'HISTORICAL_POSITIVE_REPRODUCTION': dict(status='PASS', historical_positives=p1['positive_matches'],
             pilot02_negatives=p1['negative_matches'], frozen_detector_calls=p1['inference_calls']),
        'CURRENT_SCENE_CANDIDATE': dict(status='BLOCKED_NO_QUALIFIED_CANDIDATE', checked=checked,
             native_geometry_passes=p2['geometric_passes'], static_previews=previews, qualified=0),
        'NATIVE_NEW_OBSERVATION_PLAN': dict(status='NOT_RUN', reason='No static candidate passed visual qualification'),
        'PHYSICAL_NONCONTACT_EXECUTION': dict(status='NOT_RUN', trials=0,new_mj_steps=0,control_writes=0),
        'FRESH_RUNTIME_ANCHOR': dict(status='NOT_RUN', formal_exposures=0, anchors=0),
        'ONLINE_TRACKING_AFTER_ANCHOR': dict(status='NOT_EVALUABLE', detector_seed=None, tracker_update=None),
        'OFFLINE_VISIBLE_MASK_EVALUATION': dict(status='PARTIAL_STATIC_ONLY',
              candidate_visible_masks=previews, formal_visible_masks=0, quality_ratio=None),
        'Q1_DEVELOPMENT_EVALUATION': dict(status='NOT_EVALUABLE', formal_q1_rows=0),
        'ONLINE_OFFLINE_RECONCILIATION': dict(status='NOT_RUN', formal_delivery_rows=0)
    }
    save(root/'results/acceptance.json',dict(task='SIM-VT-ANCHOR-01',status='STOP_AT_P2_VISUAL_QUALIFICATION',
        acceptance=outcomes, prior_pilot02_physical_and_delivery_pass_retained=True,
        formal_m0_m6='HOLD', hardware_connected=False, new_independent_groups=0))
    rows=[]
    for item in p2['candidates']:
        count=item.get('visible_carton_px')
        reproj=item.get('camera_goal_position_error_m')
        bounds=item.get('native_robot_world_min_m')
        values=(item['candidate_id'],f"`{item['historical_source_group_id']}` #{item['historical_frame_id']}",
            f"{item['historical_time_s']:.3f}",f"{item['historical_confidence']:.6f}",item['native_geometry'],
            f"{reproj*1e6:.3f}" if reproj is not None else '—',
            f"{bounds*1e3:.3f}" if bounds is not None else '—',
            f"{count:,}/{item['projected_carton_px']:,}" if count is not None else '—',
            ('`'+item['frozen_detection_status']+'`') if item.get('frozen_detection_status') else '未采集')
        rows.append('| '+' | '.join(values)+' |')
    candidate_table='\n'.join(rows)
    status_table='\n'.join(f"| `{name}` | `{x['status']}` |" for name,x in outcomes.items())
    report=f"""# SIM-VT-ANCHOR-01 历史阳性观察构型迁移验收

**历史检测阳性复现通过。{checked} 个当前场景候选均未取得合格视觉锚点，流程停在 P2。** 新轨迹规划和物理先导未启动，本轮新增 MuJoCo 积分 **0 步**、控制参考写入 **0 次**、正式曝光 **0 帧**。

## 固定五帧对照

E02-B 的 `view_a_01` 第 0 帧和 `view_contact_01` 第 95 帧由当前冻结入口重现，检测分数分别为 0.82088685 和 0.84163946，框和实例掩码与历史一致，预测域有效深度比例均为 1.0。PILOT-02 正式曝光 000000、000012、000024 继续返回 `no_detection`。五次调用均使用来源锁定的裸 RGB、同一冻结权重与全图预处理，历史未记录的张量字段保持为空。原始数据、实际预处理和逐帧回执见 `evidence/p1_inputs/` 与 `raw/p1/`。

## 当前场景的三候选筛查

从历史的相机世界位姿和目标世界位姿得到 `O_T_C = inverse(W_T_O_history) × W_T_C_history`，再用当前 carton 位姿计算 `W_T_C_goal = W_T_O_current × O_T_C`。通过冻结测量安装关系反解末端目标。每个实际候选使用原生 IK、静态 MoveIt/FCL 与独立 MuJoCo 状态副本核验腕部视角。相机光学轴、场景和模型资产的来源记录在 `configs/candidate_sources.json` 和原生回执。

| 候选 | 历史来源 | 历史仿真时间 s | 历史分数 | 原生几何 | 相机位置残差 μm | 机器人–环境最小净距 mm | 可见 / 投影像素 | 当前冻结检测 |
| --- | --- | ---: | ---: | --- | ---: | ---: | ---: | --- |
{candidate_table}

独立后评估重建了 {previews} 张候选的可见目标监督，核对原始 RGB 和深度一致。所有有预览的候选均未返回可用预测掩码，预测域深度及掩码 IoU 记为不可计算。当前有限工作台使用原冻结灰色渲染，历史阳性记录使用黑色支撑外观。两种条件的外观确有差异，本轮证据无法单独归因于背景。

第一候选的原始视觉记录带有继承的 RUN 标志，实际是在独立诊断状态下零积分采集。保留原件并记录阶段标注纠正，第二、第三候选的采集入口显式标为静态预览。修正只影响阶段标签，冻结推理、原始图像和候选判定均按原件对账。见 `audit/p2_static_preview_label_correction.json`。第三候选首次启动因只读脚本的冻结导入清单缺项而提前停止，当时尚未调用原生 IK 或 FCL。归档原回执并补齐同一数据来源的 SHA-256 后，第三候选的正式静态几何检查通过。

## 运行及质量证据

P2 要求几何检查通过、当前场景冻结检测达到接收条件，且预测掩码与事后可见目标匹配。有限清单已用完，未触发 P3。没有本轮实际到位、运行锚点、锚点后相机运动、有效 tracker_update 或在线 Q1 状态，因此检测/非检测正式帧的交付分组耗时也无样本。P2 的候选预览和监督渲染各有单独回执。

| 验收项 | 结论 |
| --- | --- |
{status_table}

PILOT-02 的 859 步物理执行和 26 帧在线交付通过证据保留。本轮未连接硬件，T1–T6 新增独立源组为 0，正式 M0–M6 维持 HOLD。已补齐阶段记录、两组可追溯 PNG/PDF/CSV 以及 Windows 交接。
"""
    report_name='reports/SIM-VT-ANCHOR-01_总报告.md'
    with (root/report_name).open('x',encoding='utf-8') as f:
        f.write(report)
    columns=['figure_id','output','output_sha256','input_rgb','input_rgb_sha256','evidence','evidence_sha256',
             'run_id','source_group_id','frame_id','source_step','simulation_time_s','script','script_sha256']
    with (root/'data_lineage.csv').open('x',encoding='utf-8',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(columns)
        for f in figures['plots']:
            for item in f['source_records']:
                evidence=item.get('inference',item.get('qualification'))
                for asset in f['outputs']:
                    for r in (asset,item['raster'],evidence,f['script']):
                        assert sha(root/r['path'])==r['sha256']
                    writer.writerow([f['figure_id'],asset['path'],asset['sha256'],item['raster']['path'],
                        item['raster']['sha256'],evidence['path'],evidence['sha256'],item['run_id'],
                        item['source_group_id'],item['frame_id'],item['source_step'],item['sim_time_s'],
                        f['script']['path'],f['script']['sha256']])
    evidence=[report_name,'reports/P0_P1_历史阳性与固定五帧对账.md','results/p2_summary.json',
              'results/p2_candidate_table.csv','results/acceptance.json','results/anchor_archive_readback.json',
              'configs/candidate_sources.json','configs/p1_contrast_manifest.json','raw/p1/p1_result.json',
              'raw/p1/contrast_table.csv','figure_manifest.json','data_lineage.csv']
    save(root/'manifest.json',dict(task='SIM-VT-ANCHOR-01',version=root.name,status='STOP_AT_P2_VISUAL_QUALIFICATION',
        evidence=[reference(x) for x in evidence], physical_trials=0, actual_robot_reference_writes=0,new_mj_steps=0,
        formal_exposures=0,hardware_connected=False,formal_m0_m6='HOLD',new_independent_groups=0,
        windows_handoff='handoff/Windows_手动交接_'+root.name+'.zip'))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    final(p.parse_args().root.resolve())
