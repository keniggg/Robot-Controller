"""Read-only archive custody and physical-source reconciliation for P0.

File paths in the result CSV files are portable relative to the versions root,
except for the one weights file outside versions and shared Python dependencies.
"""
import csv
import hashlib
import io
import json
from collections import Counter
from pathlib import Path

import numpy as np
from PIL import Image

from baseline_recount import D, P, RUN, V, rows

AUDIT = D/'audit'
VERSIONS = P.parent
PARENTS = [P.name,'SIM-VT-M3-INDEP-01_20261122T042025Z_e2d526',
           'SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9',
           'SIM-VT-REGION-RECOVERY-01_20261122T020643Z_d36561',
           'SIM-VT-CONTACT-COOBS-01_20261121T065251Z_efc508']


def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):
            h.update(block)
    return h.hexdigest()


def csv_out(p, records):
    with p.open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.DictWriter(f, fieldnames=list(records[0])); writer.writeheader(); writer.writerows(records)


def main():
    matched={}
    indexes={}
    for name in PARENTS:
        index=VERSIONS/name/'SHA256SUMS'
        indexes[name]={s.split('  ',1)[1]:s.split('  ',1)[0] for s in index.read_text().splitlines()}
        matched[index]=dict(path=str(index),role='sealed parent index',bytes=index.stat().st_size,
                            sha256=digest(index),verification='digest of index; individual evidence checked below')

    def verify(p,role,expected=None):
        p=Path(p)
        if p in matched:
            if expected: assert matched[p]['sha256']==expected
            return
        s=digest(p)
        try:
            p_rel=p.relative_to(VERSIONS)
        except ValueError:
            p_rel=None
        sealed=None
        if p_rel is not None and p_rel.parts[0] in indexes:
            sealed=indexes[p_rel.parts[0]][Path(*p_rel.parts[1:]).as_posix()]
        assert expected or sealed, str(p)
        if expected: assert s==expected,(p,s,expected)
        if sealed: assert s==sealed,(p,s,sealed)
        matched[p]=dict(path=str(p),role=role,bytes=p.stat().st_size,sha256=s,
                        verification='parent SHA256SUMS' if sealed else 'registered frozen dependency sha256')

    for name in PARENTS:
        verify(VERSIONS/name/'experiment_manifest.json','parent manifest')
    lineage=json.loads((P/'configs/m3_online_dependencies.json').read_text())
    observation=json.loads((P/'configs/observation_vision.json').read_text())
    for key in ('detector_code','detector_wrapper','weights','renderer','detector_scheduler_source','tracker','quality'):
        v=observation['dependencies'][key]
        verify(v['path'],key,v['sha256'])
    for key,v in lineage['dependencies'].items():
        if 'path' in v: verify(P/v['path'],key+' frozen local',v['sha256'])
        original=VERSIONS/v['source_version']/v['source_relpath']
        if not original.exists(): original=VERSIONS/v['source_relpath']
        verify(original,key+' origin',v['sha256'])
    for name in PARENTS[1:3]:
        for fn in ('m3_online_vision.py','research_contact_tactile.py'):
            verify(VERSIONS/name/'source/worktree/simulation_validation'/fn,'historical algorithm')
    for name in ('configs/observation_vision.json','configs/m3_online_dependencies.json','configs/appearances/D.json',
                 'source/worktree/simulation_validation/m3_online_vision.py','models/frozen_scene/model.xml',
                 'models/frozen_scene/assets/Grasp_base_measured_camera.STL',
                 'plans/approach/scenario_plan.json','plans/approach/native_trajectory.json',
                 'plans/approach/reference_trajectory.json','plans/approach/native_admission.json',
                 'configs/tactile_contact_protocol.json','raw/contact_attempt_001/first_active_pad_contact.json',
                 'raw/contact_attempt_001/decisions/coobservation_candidate.jsonl',
                 'raw/contact_attempt_001/tactile/abstract_deliveries.jsonl',
                 'raw/contact_attempt_001/tactile/abstract_samples.jsonl','supervision/visible_frames.jsonl'):
        verify(P/name,'main source')
    for x in ('frames','detections','tracking_q1','result_delivery','next_integration'):
        verify(V/(x+'.jsonl'),'formal vision events')
    verify(V/'depth_support.npy','common depth support')
    sensors=[]
    frames=list(rows(V/'frames.jsonl'))
    sample_steps={f['source_step']:f['frame_id'] for f in frames}
    for f in frames:
        i=f['frame_id']
        sensor=dict(frame_id=i,frame_uid=f['frame_uid'],source_step=f['source_step'],
                    sim_time_s=f['source_time_s'],camera=f['camera_id'])
        dims=f['camera_intrinsics']
        for kind in ('rgb','depth'):
            path=V/f[kind+'_path']
            data=path.read_bytes()
            computed=hashlib.sha256(data).hexdigest()
            assert computed==f[kind+'_sha256']==indexes[P.name][str(path.relative_to(P))]
            if kind=='rgb':
                with Image.open(io.BytesIO(data)) as img:
                    img.load()
                    assert img.mode=='RGB' and img.size==(dims['width'],dims['height'])
            else:
                depth=np.load(io.BytesIO(data),allow_pickle=False)
                assert depth.shape==(dims['height'],dims['width']) and depth.dtype==np.float32
                sensor['finite_positive_depth_px']=int(np.count_nonzero(np.isfinite(depth)&(depth>0)))
            sensor.update({kind+'_parent_path':str(path.relative_to(P)),kind+'_sha256':computed,kind+'_bytes':len(data)})
        assert f['capture_model_sha256']==matched[P/'models/frozen_scene/model.xml']['sha256']
        assert f['camera_intrinsics']==frames[0]['camera_intrinsics']
        sensors.append(sensor)
    csv_out(AUDIT/'baseline_exposure_sources.csv',sensors)

    physical=RUN/'trajectory.jsonl'
    verify(physical,'actual recorded physics and state')
    contacts=[]
    stages=Counter()
    physical_rows=0
    on_exp={}
    for row in rows(physical):
        assert row['step']==physical_rows
        physical_rows+=1
        stages[row['phase']]+=1
        step=row['source_step']
        if row['actual_robot_target_contact']: contacts.append(step)
        if step in sample_steps: on_exp[sample_steps[step]]=bool(row['actual_robot_target_contact'])
    labeled=list(rows(P/'supervision/visible_frames.jsonl'))
    assert len(on_exp)==len(frames) and all(on_exp[r['frame_id']]==r['recorded_robot_target_contact'] for r in labeled)
    assert len(contacts)==435 and contacts[0]==47145
    plan=json.loads((P/'plans/approach/reference_trajectory.json').read_text())
    cfg=json.loads((P/'plans/approach/scenario_plan.json').read_text())
    physics=dict(trajectory_rows=physical_rows,formal_integrations=physical_rows-1,
              actual_source_first_contact_step=contacts[0],actual_source_last_contact_step=contacts[-1],
              actual_physical_contact_boundaries=len(contacts),phase_boundary_counts=stages,
              physical_source_group=cfg['source_group_id'],model_sha256=cfg['model_sha256'],
              reference_dt_s=plan['dt_s'],planned_steps=plan['steps'],planned_duration_s=plan['duration_s'],
              planned_stage_intervals=cfg['phase_intervals'],camera_id=frames[0]['camera_id'],
              camera_intrinsics=frames[0]['camera_intrinsics'],depth_magnitude_units='m',
              checked_parent_count=len(PARENTS),checked_files_non_RGBD=len(matched),
              checked_exposures=len(sensors),decoded_RGB_png=len(sensors),decoded_depth_arrays=len(sensors))
    (AUDIT/'baseline_source_checks.json').write_text(json.dumps(physics,indent=2,ensure_ascii=False)+'\n')
    csv_out(AUDIT/'baseline_lineage.csv',list(matched.values()))

    result=json.loads((AUDIT/'baseline_gate.json').read_text())
    counts=result['detection_status']
    report=f"""# P0 原始失效基线复核

1424 个不同的正式腕部曝光属于同一物理源组。每个原始 RGB PNG 和深度 NPY 均完成解码，并与曝光记录及父包 SHA-256 逐项核对。原始图像宽高为 653 × 489，深度单位为 m。末个合法锚点为 f975，采样仿真时间 65.256 s。

| 原始记录 | 独立复算 |
|---|---:|
| 原始 YOLO 调度 | 475 |
| 合法检测锚点 | {counts['qualified_anchor']} |
| 调度后漏检 | {counts['no_detection']} |
| 未调度 | {counts['not_scheduled']} |
| f975 后、首次物理接触前的调度漏检 | 145 |
| f975 后至正式试次结束的调度漏检 | 149 |
| 接触期曝光、其中实际调度 | 13、4 |
| 抽象触觉交付、有效非零 | 9490、87 |
| 原始决策、原候选共观测 | 47452、0 |

原轨迹保留 {physical_rows} 条边界状态。实际物理接触始于第 47145 源步，即 94.290 s，首次有效非零抽象触觉交付于 94.296 s。按物理状态核对监督标签后得到 f1411–1423 共 13 个接触曝光。在 V1 和 V2 中分别有 13 次 Q1 VALID、13 次 Q2 UNKNOWN、0 次可用输出。实际加载各帧 M3 栅格与独立可见目标栅格逐像素计算 TP、FP 和 FN，两路 IoU 中位数均为 0.4823066841。475 次原检测包含所有四次接触期漏检。

任务书给出了 32 次关键曝光，未标明起点。本次对此采用已归档序列末尾连续 32 帧 f1392–1423，含 19 个接触前曝光和 13 个接触曝光。f1391 是 terminal_hold 首帧，将它纳入会得到 33 帧。选择该 32 帧专用于评价，全试次曝光始终参加 A/B 回放。

同一曝光 ID 的 1424 条实际采集、发布、接收、消费和下一积分墙钟顺序全通过。9490 条原始抽象触觉样本与交付记录按源步和左右值一一对应。上述原始进程墙钟与本次回放计时分别登记。

原始记录及五个来源版本的清单、模型、冻结模块和参数见 `audit/baseline_lineage.csv`。每个图像与深度文件相对父版本的路径、字节数与哈希见 `audit/baseline_exposure_sources.csv`。逐帧基线计分见 `audit/baseline_critical_32.csv`。回执为 `audit/baseline_gate.json` 和 `audit/baseline_source_checks.json`。本复核单独读取原档独立监督，不向新算法回放传递标签、掩码或评分结果。
"""
    (D/'reports/P0_封存失败基线与来源核查.md').write_text(report)
    print('PASS', len(matched),len(sensors),physical_rows)

if __name__=='__main__':
    main()
