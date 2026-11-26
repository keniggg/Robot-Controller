"""Build the signed-scope offline disposition and cross-check the completed deliverables before packaging."""
from pathlib import Path
from collections import Counter
import csv,hashlib,json
root=Path(__file__).resolve().parents[1]
def load(p):return json.loads((root/p).read_text(encoding='utf-8-sig'))
def tab(p):
    with (root/p).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return h.hexdigest()
def dump(p,value): (root/p).write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
def lines(p,s): (root/p).write_text(s.strip()+'\n',encoding='utf-8')
hist=load('raw_index/history_summary.json');safety=load('tests/software_and_replay_readback.json');p3=load('path_clearance/static_results.json')
groups=load('tests/archival_replay/summary.json');segments=tab('path_clearance/four_segments_summary.csv');s=tab('stop_response/stop_metrics.csv')
figures=load('figures/figure_manifest.json');assert len(figures)==8
for fig in figures:
    for rec in fig['inputs']+list(fig['outputs'].values())+[fig['script']]:
        assert sha(root/rec['path'])==rec['sha256'],rec['path']
expected=('P0_历史动态数据完整性.md','P1_六轴动态跟踪误差.md','P2_双指动态误差与保持漂移.md','方法B分段净距报告.md','原位置伺服STOP_HOLD源码审计.md','停止响应与制动距离分析.md','监督器软件测试与历史回放.md','第一阶段论文证据与实验完成度.md','下一次最小动态试验的必要条件.md','复现与Windows手动交接.md')
for f in expected:assert (root/'reports'/f).stat().st_size>200
assert p3['B_dynamic_feedback_rows']==0 and p3['command_writes']==0 and p3['integrations']==0 and p3['dynamic_admission']=='BLOCKED'
assert p3['detected_prior_bound_inconsistency_groups']==0 and len(segments)==24
assert len(s)==8 and safety['granted_motion']==0
assert hist['archived_integrated_rows']==safety['replayed_rows']==sum(g['rows'] for g in groups)
batches=[]
for cp in sorted((root/'path_clearance').rglob('counts.json')):
    iso=cp.parent/'isolation_result.json'
    if iso.is_file() and json.loads(iso.read_text()).get('returncode')==0 and (cp.parent/'actual_fcl.npz').is_file():
        batches.append(cp.parent.relative_to(root/'path_clearance').as_posix())
assert batches
complete=[]
for batch in batches:
    folder='path_clearance/'+batch+'/'
    c=load(folder+'counts.json');iso=load(folder+'isolation_result.json')
    assert c['physics_steps']==c['motion_dispatches']==0 and iso['returncode']==0
    assert not iso['source_changed'] and not iso['import_violations'] and not iso['boundary_attempts']
    complete.append(dict(batch=batch,counts=c,source_identity=iso['source_manifest_sha256'],wall_sec=iso['wall_sec'],receipt_sha256=sha(root/folder/'isolation_result.json')))
assert p3['total_native_queries']==sum(c['counts']['raw_queries'] for c in complete)
stages=[
('P0','PASS','14 份历史观测索引、逐字段缺项及源组归属'),
('P1','PASS_HISTORICAL','逐步六轴误差、速度和加速度、负载关联；仅一组有分解重力项'),
('P2','PASS_HISTORICAL','实测双指、共同与差分模式、保持及停闭漂移'),
('P3','PASS_OFFLINE_PARTIAL_DYNAMIC','离散参考和历史误差放置可回读；方法 B 的真实动态净距缺失'),
('P4','PASS_AUDIT','六轴 STOP 和独立夹指曲线的责任边界已查明'),
('P5','PARTIAL','8 条夹指停闭窗口；八轴运动中制动距离未知'),
('P6','PASS_LOG_ONLY','仅记录的监督器支持因果质量、停车事件和缺证拒用'),
('P7','PASS_SOFTWARE','合成注入、真实档案逐步回放与独立读回'),
('P8','DESIGN_ONLY','台架与四段草案；正式运动许可为 false'),
('P9','PASS_SCOPED','第一阶段分母、失败案例、源组与论文图清单'),
]
(root/'results').mkdir(exist_ok=True)
with (root/'results/验收矩阵.csv').open('w',encoding='utf-8-sig',newline='') as fp:
    w=csv.writer(fp);w.writerow(('phase','status','evidence_scope'));w.writerows(stages)
zero={k:0 for k in ('new_mujoco_integrations','formal_physical_trials','formal_A_W_B_motion','actuator_dispatch','hardware_connections','hardware_motion','new_RGBD_exposures','new_YOLO_forwards','new_training_runs')}
dump('results/停止决策.json',dict(task='SIM-VT-ROBUST-05',phase_a='OFFLINE_COMPLETED',phase_b='DESIGN_ONLY',method_b_dynamic_admission='BLOCKED',
    formal_M0_M6='HOLD',zero_new_execution=zero,minimum_future_task='independently approved eight-reference stop/hold bench remote from obstacles',
    missing=['active moving eight-axis request-receive-freeze-stop-drift evidence','independent braking enclosure and pairwise obstacle approach','actual Method B error trajectories','qualified numerical budget for operating envelope']))
dump('experiment_manifest.json',dict(study=root.name,decision='results/停止决策.json',scope='offline_analysis_and_design',historical_index=hist,
    completed_native_batches=complete,static_margins=p3,supervisor=safety,source_grouping='4 carton + 1 shared r27; CONTACT_COOBS/M3_ONLINE same physics feedback distinct original executions',
    source_ledgers=['raw_index/source_verification.csv','thesis_summary/requested_parent_readback.json','thesis_summary/上游文件核验.csv','path_clearance/margin_sources.json','stop_response/source_checksums.csv'],
    figures='figures/figure_manifest.json',archived_figure_inventory='thesis_summary/历史论文图索引.csv',paper_inventory='thesis_summary/第一阶段实验台账.csv',zero_new_execution=zero))
dynamic='\n'.join(f"| {r['segment']} | {float(r['nominal_grid_min_mm']):.4f} | {float(r['all_mapped_8axis_grid_lower_mm']):.4f} 至 {float(r['all_mapped_8axis_grid_upper_mm']):.4f} | {r['mapped_8axis_rows_directly_queried']} / {r['mapped_rows']} |" for r in segments if r['field']=='world')
header=f"""# SIM-VT-ROBUST-05 总体进度与停止决定

**离线分析、监督器回放和四段验证方案已完成。方法 B 动态运动准入为 BLOCKED，正式 M0–M6 为 HOLD。** 未取得方法 B 从源起点经 A、W 到 B 的实测八轴反馈；原六轴停止入口也没有同时取消独立夹指闭合曲线的契约。

## 误差来源与可用分母

14 条归档流共 {hist['archived_integrated_rows']:,} 个历史积分边界，其中正式或组件运行 {hist['formal_rows']:,} 行、三次初始化准备共 384 行。它们来自 4 个 carton 来源谱系和 1 个 r27 共享谱系。CONTACT_COOBS 与 M3_ONLINE 有不同的执行和墙钟，但 33,736 个同步八轴反馈、参考和误差完全相同。逐流保存这些运行，跨条件解读时分别标明共源。

OBSPOSE03 的 Joint2 最不利实测误差为 −12.959 mrad，其他 carton 轨迹达到 −16.231 mrad。独立初始化 INDEP 与 REAPPEAR 各有 18,147/33,709、29,095/47,451 步超出源自 OBSPOSE03 的六轴误差盒。OBSPOSE03 的双指最大误差约 1.8 µm，carton 接触工况中半差分误差达到约 0.317 mm。误差的符号、采样时刻、对象和阶段决定如何解释这些数字。

## 方法 B 的离线几何

保持原模型、安装支撑关系、场景碰撞规则和路径。37,617 个名义参考节点按四段处理，14 条历史误差流保持原八轴同步关系，通过三种预设时序放置得到 {p3['mapped_rows']:,} 个离散映射。{len(complete)} 批完成的原生 FCL 共 {p3['total_native_queries']:,} 次，其中登记批包含暂停前已完成的查询。缺少成功退出与读回回执的中断批，均未计入完成次数。原生查询报告接触 {p3['observed_overlap_rows']} 次。表中范围为这些离散状态最小净距的筛查下界与直接查询到的最小值。自碰和两指与 carton/台面的各自结果见专题表。

| 段 | 名义环境最小 mm | 八轴误差放置后的环境最小值范围 mm | 直接查询覆盖的八轴映射 / 全部映射 |
|---|---:|---:|---:|
{dynamic}

初筛出现 {p3['first_nonpositive_grid_rows']:,} 个八轴非正下界，追加直接查询后剩余 {p3['nonpositive_bounds_after_refinement']} 个。近邻距离外推在一个配对中偏高约 1.812 µm，已撤回。另在 47 个选定的指–盒几何对照中，FCL 与独立三角形直接计算的最大差约 6.91 µm，微米量级的距离变化需保留数值精度限制。原有 2.706169 mm 连续下界仅覆盖冻结六轴误差盒与名义双指。方法 B 的实际停止轨迹、反应距离和全场动态净距仍为未知。

## 停止、保持与监督

8 条历史夹指停闭记录来自 4 个物理源组。carton 指令从锁存到满足夹指速度驻留条件用时 338–352 ms 仿真时间；从请求到观察截止仍额外闭合 0.4671–0.4844 mm。普通六轴 STOP 不负责停止独立夹指曲线。停闭窗口内另用 4,026 个历史状态复算两指到台面的离散几何；carton 工况中最小值为 3.213440 mm，范围仅限这两对表面。4 次 carton 停闭的 1,701 行均有同一步目标位姿和八轴位置，目标相对请求时刻最多移动 0.342 mm。接触记录保留了允许的夹垫工作面接触，既有原生接口未在该接触条件下输出其余所有禁碰部位的净距。运动中八轴制动距离、停止期间所有禁碰对最坏逼近量仍缺实测。

纯离线监督器通过 38 个原合成场景、4 个无效配置检查及 3 个新增回归。对 {safety['replayed_rows']:,} 个历史边界逐行回放、读回，动作派发和运动授权均为 0。各行可追踪到实际反馈，但缺少用于方法 B 八轴监督器的反馈交付、同路径身份和制动预算，故全部保留缺证标志。各输入及拒用原因见 tests/archival_replay/。这些软件检验不测量物理制动能力。

## 第一阶段结论与后续最小工作

第一阶段已取得视觉可观测性、质量拒识、M3 区域恢复和实际在线共观测的条件性证据。M3-ONLINE 与 M3-INDEP 的接触曝光各有 13/13 合格，分别与 82 个有效非零抽象触觉样本连续重叠 0.804 s、0.818 s；M3-REAPPEAR 在重新入画后曾恢复，末端接触合格为 0/13。三条轨迹分别报告。A/W/B 已有规划和离线几何证据，正式 A/B 检测性能与动态执行安全留待验证。

下一次最小工作是经单独授权的仿真八轴停机台架。先核对无位移请求、接收、八路参考锁存和反馈；随后在具备独立全行程几何包络的远障碍工况测量制动、漂移和时钟。待取得可复核预算，再分别审查四个运动段。第二阶段可并行准备独立源组登记、按物理源划分数据、视觉与触觉消费者时钟关联和冻结评价方案。

新增 MuJoCo 积分、物理试次、八轴动作派发、正式 A/W/B 运动、RGB-D 曝光、YOLO 推理和硬件连接均为 0。新图为统计或离线几何图。完整交接与小包各自附逐文件校验清单。
"""
links='\n'.join('- ['+name[:-3]+']('+name+')' for name in expected)
lines('reports/SIM-VT-ROBUST-05_总体进度与准入结论.md',header+'\n## 证据索引\n\n'+links+'\n- [四段动态验证协议](../segment_protocols/四段动态验证协议.md)\n- [验收矩阵](../results/验收矩阵.csv)\n')
print('verified',len(stages),'stages',len(complete),'completed native batches',len(figures),'figures')
