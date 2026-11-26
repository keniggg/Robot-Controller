"""Assemble thesis reports and the decision ledger from validated archived inputs."""
import csv
import hashlib
import json
import math
import sys
from pathlib import Path

root = Path(sys.argv[1]).resolve()
reports = root / 'reports'


def read(relative):
    return json.loads((root / relative).read_bytes())


def rows(relative):
    return [json.loads(line) for line in (root / relative).read_bytes().splitlines()]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def ref(relative):
    return dict(path=relative, sha256=digest(root / relative))


def write(relative, value):
    with (root / relative).open('x', encoding='utf-8') as stream:
        stream.write(value.rstrip() + '\n')


protocol = read('configs/protocol.json')
worker = read('raw/physical/observation_result.json')
gate = read('raw/physical/formal_first_anchor_gate.json')
isolation = read('raw/physical/isolation_result.json')
metrics = read('results/p4_tracking/appearance_tracking_metrics.json')
comparison = read('results/gray_black_comparison.json')
static = read('supervision/matrix/score_receipt.json')
baseline = read('evidence/pilot02/acceptance.json')['acceptance']
cells = rows('supervision/matrix/scored_index.jsonl')
exposures = rows('raw/physical/vision/frames.jsonl')
poses = rows('raw/physical/trajectory.jsonl')
dial = read('configs/effective_render_config.json')
assert worker['complete_admitted_sequence'] and isolation['passed'] and gate['status']=='PASS'
v1,v2 = (metrics['tracker_and_quality'][key] for key in ('V1','V2'))
lat = metrics['latency_by_detector_scheduling']
dt = worker['elapsed_simulation_s']
wall = worker['wall_timing']
t = worker['actual_camera_net_translation_m'] * 1000
r = math.degrees(worker['actual_camera_net_rotation_rad'])
roi = next(x for x in cells if x['cell_id']==protocol['reference_cell'])
geometry = ['| 状态 | 图内投影 px | 图内可见 px | 实体遮挡 px | 完整轮廓入画比例 | 裁切 |',
            '|---|---:|---:|---:|---:|---|']
for cell in cells[::4]:
    geometry.append(f"| {cell['state_id']} | {cell['projected_pixels_in_frame']} | {cell['visible_pixels_in_frame']} | "
                    f"{cell['occluded_pixels_in_frame']} | {cell['fov_coverage']:.2%} | "
                    f"{'有' if cell['fov_truncated'] else '无'} |")
table = ['| 状态 | A 灰 α0.35 | B 黑 α0.35 | C 灰 α1 | D 黑 α1 |',
         '|---|---|---|---|---|']
for state in ('D0','D1','D2'):
    labels = []
    for x in [record for record in cells if record['state_id']==state]:
        if x['qualified_static_anchor']:
            labels.append(f"合格 {x['detector']['confidence']:.3f} / {x['mask_iou']:.3f}")
        else:
            labels.append('漏检 / —')
    table.append('| ' + ' | '.join([state,*labels]) + ' |')
pair_name = 'SIM-VT-APPEARANCE-01_外观配对结果.md'
run_name = 'SIM-VT-APPEARANCE-01_条件先导与在线跟踪结果.md'
summary_name = 'SIM-VT-APPEARANCE-01_总报告.md'
pair_table = '\n'.join(table)
geo_table = '\n'.join(geometry)
write('reports/'+pair_name, f"""# 工作台外观配对结果

矩阵固定 D0 原起点、D1 和 D2 封存诊断状态。三个状态共享物理源组。D1、D2 仅静态恢复。预登记历史不透明黑色 D 是 D0 唯一续跑参考。遮罩估计使用整幅 RGB 和冻结 carton YOLO，conf 0.50、NMS IoU 0.45、输入 640、CPU 原预处理。两份 ANCHOR-01 历史阳性控制复用已封存入口回执，本实验没有重新调用它们。静态实际调用 12 次，积分、控制写入和正式运行曝光均为零。

## 实际渲染

工作台 geom `carton_work_support_geom` 的 ID 是 23，body ID 10，group 0，`geom_matid=-1`，没有关联材质和纹理。XML 的灰色 RGBA 为 `[0.65,0.65,0.65,0.35]`。编译、Capture 初始化及绘制前场景实际读回均为 `[0.649999976,0.649999976,0.649999976,0.349999994]`。历史参考读回为 `[0,0,0,1]`。光源与 headlight、透明设置、carton 纹理与 skin、腕部内外参和逐帧覆盖检查保存在 `configs/effective_render_config.json`。MuJoCo 3.2.3，CPU 渲染 llvmpipe。腕部有效帧分辨率 653×489。干预发生在视觉模块自有 MjModel，物理模型保持原始身份。

## 冻结矩阵

单元格列出接收结果、置信度和离线掩码 IoU。漏检保留预测域深度及 IoU 空值。全部 5 个合格预测的掩码内有效深度比例为 1.00。

{pair_table}

同一状态的四格共享以下几何结果。D2 实体遮挡仅 3 像素，同时有 26.98% 的完整投影在画幅外。

{geo_table}

A 的三组裸 RGB 与原生深度逐字节复现。B–A 和 D–C 是固定 alpha 的 RGB 对照，分别恢复 3/3 和 2/3 个静态锚点。C–A 的灰色 alpha 对照始终漏检。D–B 的黑色 alpha 对照中，D0、D1 仍合格，D2 由合格变为漏检。18 组同状态配对的深度、图内投影和可见掩码均完全一致，裁切状态一致。D0 在预登记 D 条件置信度 {roi['detector']['confidence']:.4f}、有效预测域深度 1.00、离线 IoU {roi['mask_iou']:.4f}，源步 228、0.456 s。

固定渲染器下，工作台外观足以改变冻结模型的输出。黑灰 RGB 和 alpha 的效果受诊断状态影响。目标与背景的局部对比、合成、上下文以及 D2 的裁切如何共同起作用，本矩阵无法分别估计。三个状态共享物理源，真实 D405 成像、环境照明和其他物体实例仍无对应实验。

逐格来源见 `diagnostics/matrix.csv` 和 `diagnostics/prediction/prediction_index.jsonl`。配对证据见 `diagnostics/paired_comparisons.json`，离线监督见 `supervision/matrix/scored_index.jsonl`。全部推理封存后才计算投影与掩码 IoU。
""")
methods = ['| 方法 | 检测播种 | 未调度 YOLO 的实际更新 | IoU 合格 / 不合格 | 运动期严格更新 | Q1 对合格帧拒绝 | Q1 误接受率 |',
           '|---|---:|---:|---:|---:|---:|---|']
for name,val in (('V1',v1),('V2',v2)):
    s=val['status']
    methods.append(f"| {name} | {s['detector_seed']} | {s['tracker_update']} | "
                   f"{s['tracker_updates_with_iou_pass']} / {s['tracker_update']-s['tracker_updates_with_iou_pass']} | "
                   f"{s['moving_valid_update_with_iou_pass']} | 0/{val['q1_good_denominator']} | 无分母（0/{val['q1_bad_denominator']}） |")
method_table='\n'.join(methods)
timing_rows = ['| 正式曝光组 | n | 采集开始→发布中位 ms | 采集开始→收到中位 ms | 采集开始→完成取用中位 / p95 ms |',
               '|---|---:|---:|---:|---:|']
for label,key in (('调度冻结 YOLO','scheduled_yolo'),('未调度、跟踪更新','unscheduled_yolo')):
    l=lat[key]
    finish=l['sample_to_consumer_finish_ms']
    timing_rows.append(f"| {label} | {finish['n']} | {l['sample_to_publish_ms']['median']:.1f} | "
                       f"{l['sample_to_receive_ms']['median']:.1f} | {finish['median']:.1f} / {finish['p95']:.1f} |")
timing='\n'.join(timing_rows)
write('reports/'+run_name, f"""# 条件先导与在线跟踪结果

隔离组合 worker 通过模型预热与零步进预检，PID 3 同一进程。预检帧和 12 格静态诊断各自有独立身份。正式开始前清空检测、跟踪及 Q1 历史。正式第 0 帧在源步 228 / 0.456 s 完成曝光、推理、发布、收到和取用。实际帧键为 `{gate['frame_uid']}`。首帧验收发生在写控制和积分均为 0 时，独立离线掩码 IoU 为 {metrics['runtime_anchor_gate_frame']['iou']:.4f}。验收回执见 `raw/physical/formal_first_anchor_gate.json`。

原 a_physics_worker 在一次先导中执行原 859 步和 859 次控制写入，仿真时钟 0.456–2.174 s，保留原连续衔接段及双指参考。相机实际净平移 {t:.3f} mm，净转动 {r:.3f}°。860 个状态边界均有活动承托，机器人—carton 接触为 0。正常完成 `{worker['status']}`，原有碰撞、限位、支撑与停止守卫保留，研究视觉没有改写控制值。未产生非零抽象触觉共观测。

## 跟踪与质量门

{method_table}

26 次曝光全部完成消费，9 次实际冻结检测均被接收并且通过独立 IoU 复核，17 次未调度 YOLO。运动阶段各有 7 条更新日志，其中 6 条同时满足相邻实际相机变换发生变化及掩码栅格变化。帧号为 {', '.join(map(str,v1['moving_updates']))}。两方法在同一批曝光更新。跟踪更新的 IoU 最小值为 0.887，中位数为 0.899。IoU ≥0.50 仅为当前掩码诊断口径。

各方法 Q1 的 26 条状态全部为 VALID，其中 9 条为冻结检测锚点、17 条为未发现合格覆盖风险信号。按曝光间隔左保持统计覆盖 {dt:.3f} / {dt:.3f} s。拒绝合格观测为 0/26。低于 IoU 门限的可评样本为 0，拒识能力及误接受率不可评价。三阶段离线评价使用独立隔离回执。所有 26 幅监督复算的 RGB 与深度匹配封存数据，52 条因果重放比较没有发现差异。

## 实际时钟

{timing}

墙钟使用同一进程单调时钟，正式取用仿真年龄为 0 s，运行在锁步条件下等待消费完成。模型与渲染初始化 {wall['vision_model_and_render_initialization_s']:.3f} s，预热 {wall['warmup_s']:.3f} s，零步进同进程预检 {wall['same_process_zero_step_preflight_s']:.3f} s，正式运行墙钟 {wall['formal_run_wall_s']:.3f} s。上述现场测量只适用于本次 CPU 锁步路径。

## 灰色运行对账

原 PILOT-02 保留物理、RGB-D 和因果交付 PASS，冻结 YOLO 调度 9 次、锚点 0。黑色运行与灰色运行的 860/860 个边界逐值位级一致，26/26 对曝光的完整积分状态、相机位姿、采集步和原生深度一致，26 对 RGB 均发生改变。匹配规则逐步检查 qpos、qvel、ctrl、参考索引、时钟、相机位姿和接触摘要，曝光另验完整积分状态哈希。已读回历史首帧和第 11 帧的原始 RGB-D 副本。静态外观和本次动态结果继续以同一开发物理源组登记，独立新增源组为 0。

完整运行、守卫和时钟见 `raw/physical`。逐曝光盲分离评价、重放和评分见 `supervision/p4_evaluate`、`supervision/p4_reconcile` 和 `results/p4_tracking`。逐步和逐曝光对账见 `results/gray_black_physical_comparison.csv` 与 `results/gray_black_exposure_comparison.csv`。
""")
write('reports/'+summary_name, f"""# SIM-VT-APPEARANCE-01 总报告

有限外观对照完成。预设 D0 不透明黑色取得合格锚点，原观察轨迹完成一次在线跟踪先导。

| 核验问题 | 本轮实证 |
|---|---|
| Capture 实际工作台 RGBA | 灰色基线为 `[0.65,0.65,0.65,0.35]`（浮点读回见配置），历史参考和正式运行读回为 `[0,0,0,1]`。 |
| 固定 alpha 改 RGB | 灰→黑在 α=0.35 时合格数 0/3→3/3，在 α=1 时 0/3→2/3。 |
| 固定 RGB 改 alpha | 灰色 0/3→0/3，黑色 3/3→2/3。仅 D2 黑色分支在 α 上调时丢失锚点。18/18 组配对深度及可见几何完全一致。 |
| 可归因范围 | 受控仿真中工作台的渲染外观影响冻结检测。背景局部对比、合成和裁切交互的具体机制仍未分离。 |
| D0 资格 | 静态参考置信度 {roi['detector']['confidence']:.3f}、预测域有效深度 1.00、离线 IoU {roi['mask_iou']:.3f}。正式首帧又独立取用合格锚点，之后开始运动。 |
| 实际计数 | 静态积分 0、控制写入 0。实际先导 1 次、积分 859 步、控制写入 859 次、正式曝光 26 次，9 次冻结检测均合格。 |
| 运动跟踪 | V1、V2 各 17/17 次跟踪更新合格，其中各有 6 次严格运动更新。相机净平移 {t:.3f} mm。 |
| Q1 | 每方法 26/26 条 VALID，诊断合格帧被拒绝 0/26。低于 IoU 门限的可评价分母为 0，拒识能力仍缺负例。 |
| 原结果状态 | 灰色 PILOT-02 的物理、RGB-D 和因果交付 PASS，原 0/9 锚点保留。ANCHOR-01 的 P2 停止及原 COOBS `BLOCKED_AT_GATE_1` 保留。正式 M0–M6 继续 HOLD。 |

运行锁步，正式取用仿真帧龄为 0 s。采集开始至消费完成的墙钟中位数分别为 733.9 ms（调度 YOLO，n=9）和 189.9 ms（未调度，n=17）。原灰色与新黑色分支 26 对曝光均可按同物理状态配对，深度逐字节一致。黑色结果只归入本次外观分支。

工作台干预限定在隔离视觉模型。生产源码、冻结权重、原模型、历史归档和物理守卫未改。两次历史正例复用已封存回执。先导仅包含观察、原连续衔接段与保持，活动承托 860/860 个边界，机器人—carton 接触 0。本轮证据范围为单一仿真派生开发源，独立组新增 0。真实 D405 性能、非零触觉共观测、视触觉融合收益和独立 Q1 拒识性能均未获得验证。

结果封存于本目录，复现入口和 Windows 交接说明见 `复现说明.md` 与 `README_Windows手动交接.md`。
""")
evidence = [
    ('render','PASS','configs/effective_render_config.json'),
    ('matrix_prediction','PASS','diagnostics/prediction/prediction_receipt.json'),
    ('matrix_offline_scoring','PASS','supervision/matrix/score_receipt.json'),
    ('preset_d0','PASS','configs/continuation_gate.json'),
    ('native_admission_860_boundaries','PASS','plans/native_admission.json'),
    ('zero_step_same_process_preflight','PASS','raw/physical/same_process_preflight.json'),
    ('fresh_formal_anchor','PASS','raw/physical/formal_first_anchor_gate.json'),
    ('original_observation_path','PASS','raw/physical/observation_result.json'),
    ('branch_counterfactual_pairs','PASS','results/gray_black_comparison.json'),
    ('formal_tracker_updates','PASS','results/p4_tracking/appearance_tracking_metrics.json'),
    ('q1_good_sample_retention','PASS','results/p4_tracking/appearance_tracking_metrics.json'),
    ('q1_rejection_of_bad_samples','NOT_EVALUABLE_ZERO_DENOMINATOR','results/p4_tracking/appearance_tracking_metrics.json'),
    ('formal_m0_m6','HOLD','evidence/pilot02/acceptance.json'),
]
decisions={'task':protocol['task'],'status':'COMPLETED_DEVELOPMENT_ONLY','decisions':[dict(stage=a,status=b,record=ref(c)) for a,b,c in evidence],
    'actual_dynamic_pilots':1,'static_calls':12,'formal_run_exposures':len(exposures),'formal_detector_calls':metrics['actual_yolo_calls'],
    'preflight_formal_exposures':0,'actual_mj_steps':worker['new_mj_steps'],'control_write_calls':worker['ctrl_write_calls'],
    'new_independent_source_groups':0,'contact_boundaries':sum(x['actual_robot_target_contact'] for x in poses),
    'formal_m0_m6':'HOLD','t1_t6':'NOT_STARTED','c0_c4':'NOT_STARTED','real_hardware':False,
    'new_experiments_authorized_by_this_receipt':False,
    'stopped_reason':'Prespecified static matrix and single original observation pilot completed'}
write('results/acceptance.json',json.dumps(decisions,ensure_ascii=False,indent=2))
write('audit/stop_decision.json',json.dumps({**decisions,'decision_manifest':ref('results/acceptance.json')},
                                          ensure_ascii=False,indent=2))
with (root/'audit/evidence_ledger.csv').open('x',encoding='utf-8-sig',newline='') as f:
    doc=csv.writer(f)
    doc.writerow(['stage','status','path','sha256'])
    for record in decisions['decisions']:
        doc.writerow([record['stage'],record['status'],record['record']['path'],record['record']['sha256']])
