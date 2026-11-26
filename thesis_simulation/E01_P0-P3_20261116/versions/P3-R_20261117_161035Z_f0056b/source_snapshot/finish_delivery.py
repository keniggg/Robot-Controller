from pathlib import Path
import json,hashlib,datetime,shutil,csv,subprocess,sys,os,statistics
R=Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/P3-R_20261117_161035Z_f0056b');B=R.parent.parent;sys.path.insert(0,str(R/'project/scripts'));from deadline_guard import check;from storage_guard import verify
check(R);verify(R)
def read(p):return json.loads((R/p).read_text())
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def new(p,v):
 p=Path(p);p.parent.mkdir(parents=True,exist_ok=True)
 with p.open('x',encoding='utf-8') as f:f.write(v if isinstance(v,str) else json.dumps(v,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
for name in ['actual_review.json','actual_review.md']:
 src=Path('/tmp/p3r_dynamics')/name
 if src.exists():shutil.copy2(src,R/'reports'/('dynamic_'+name))
E=read('experiment_manifest.json');V=read('results/vision/manifest.json');D=read('results/degradation/manifest.json');F=read('figure_manifest.json');Q=read('reports/figure_rebuild_validation.json');A=read('reports/dynamic_actual_review.json');P=read('source_snapshot/parent_protected_baseline.json')
assert A['all_checks_passed'] and len(A['checks'])==78 and E['new_physics_steps']==29472
assert Q['status']=='PASS' and Q['file_count']==20 and Q['canonical_figures_and_manifest_unchanged']
for f in F['figures']:
 for kind in ['png','pdf']:assert sha(f[kind+'_path'])==f['sha256'][kind]
for x in P['old_files']:assert sha(x['path'])==x['sha256']
assert V['input_files_unchanged'] and D['source_inputs_unchanged'] and not D['calibrated_for_dynamic_scene']
# Old root manifests are not updated: the complete P3-R experiment is a new immutable snapshot.
release=R/'manifests/P3R_delivery_v1';release.mkdir(parents=True,exist_ok=False)
files={}
for m in [E,V,D]:
 for group in ['files','input_files']:
  for p,h in m.get(group,{}).items():
   if p in files:assert files[p]==h
   files[p]=h
for p in ['experiment_manifest.json','results/vision/manifest.json','results/degradation/manifest.json','figure_manifest.json','data_lineage.csv']:
 files[p]=sha(R/p)
combined={'schema':1,'version':'P3-R_delivery_v1','run_id':E['run_id'],'scope':'P3-R finite true-dynamics observation validation and predictor/degradation evidence; full P3 remains PARTIAL','created_at_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'immutable_physics_manifest':{'path':'experiment_manifest.json','sha256':sha(R/'experiment_manifest.json')},'trials':[{**t,'vision_result':next(x for x in V['trials'] if x['trial_id']==t['trial_id']),'degradation_result':next(x for x in D['trials'] if x['trial_id']==t['trial_id'])} for t in E['trials']],'new_physics_steps':E['new_physics_steps'],'state_prescriptions_during_stepping':0,'figure_manifest':{'path':'figure_manifest.json','sha256':sha(R/'figure_manifest.json')},'data_lineage':{'path':'data_lineage.csv','sha256':sha(R/'data_lineage.csv')},'files':files,'full_P3_accepted':False,'formal_E01_started':False,'E02_started':False,'network_training_started':False,'hardware_connected':False,'old_manifests_overwritten':False}
new(release/'experiment_manifest.json',combined);shutil.copy2(R/'figure_manifest.json',release/'figure_manifest.json');shutil.copy2(R/'data_lineage.csv',release/'data_lineage.csv')
new(R/'CURRENT_DELIVERY.json',{'manifest_directory':str(release.relative_to(R)),'experiment_manifest_sha256':sha(release/'experiment_manifest.json'),'figure_manifest_sha256':sha(release/'figure_manifest.json'),'data_lineage_sha256':sha(release/'data_lineage.csv'),'all_paths_in_manifest_relative_to':str(R)})
# Exact observed outcomes, not inferred success rates.
stage_table=['|对象|S0|S1|S2|S3|S4|末双侧保持|结果|','|---|---|---|---|---|---|---|---|'];vis_table=['|对象|帧数|部分遮挡帧|无图内投影帧|最大采样失视区间|','|---|---:|---:|---:|---:|']
for t in A['trials']:
 tags=t['observed_stages'];times=[]
 for s in ['S0','S1','S2','S3','S4']:
  x=tags[s];value=x.get('timestamp_sim') if isinstance(x,dict) else x;times.append('—' if value is None else f'{value-230.:.3f}s')
 stage_table.append('|'+t['object_id']+'|'+'|'.join(times)+f'|{t["final_bilateral_hold_streak_s"]:.3f}s|'+('完成有限阶段链' if t['S4_pass'] else '未接触，保留不完整结果')+'|')
 counts=t['visibility_state_counts'];vis_table.append(f'|{t["object_id"]}|{t["all_saved_frames"]}|{counts.get("partial_occlusion",0)}|{counts.get("out_of_fov_or_no_projection",0)}|{t["max_sampled_no_visible_target_interval_s"]:.3f}s|')
long=E['trials'][0];tid=long['trial_id'];cpu_rows=[]
for label in ['dynamic_batch_02','vision_dynamic_01','conditions_01','new_figures_01']:
 q=read('logs/'+label+'_result.json');cpu_rows.append(f'|{label}|{q["wall_seconds"]:.3f}s|{q.get("cpu_seconds_last_sample",0):.3f}s|{q["peak_rss_bytes_sampled"]/1024**2:.1f}MiB|')
report=f'''# P3-R 动态视觉观测链补充验收报告

日期：2026-11-17（America/Los_Angeles）。新版本根：`{R}`。

**结论：本轮P3-R有限补充验证已完成并停止；完整P3仍未达到全部验收条件。** 已获得新的真实MuJoCo动态阶段证据、真实YOLO运行结果、明确范围的退化对照和可重建图表。尚缺与训练类别相匹配且几何有据的动态对象、有效动态分割/跟踪与完整物体位姿验证，以及正投影下完全遮挡条件。本轮不能晋级正式E01。

以下相对路径均以本版本根为准。父工程旧manifest、63帧、43项检查、11张图及cwd事故/恢复回执保持原样；复用原验收回执，没有重跑旧试验。

## 1. 已完成项目

- 建立新版本和独立Git；37个旧交付锚点在运行前冻结SHA，图表和收尾均核验未变。
- 从历史230.000s状态每试次初始化一次；冻结9324条8通道控制、原模型与整个源轨迹SHA。之后每2ms真实`mj_step`，没有回填历史qpos/qvel/time。它是**控制输入重放下的新物理求解**，不是原63帧的状态重渲染，也不是原生产完整闭环抓取。
- 三对象各9824步（9324原控制+500末控制保持），共29472真实物理步；895帧（301/297/297）、9段连续规则采样视频、全部步级反馈和事件截图。
- 10项动力契约、12项视觉观察契约、4项新增退化契约通过。另有78项实际产物独立核验、4608文件SHA一致；旧43项仅引用未重复。
- 真实CPU YOLO、预测掩码/GT分离、因果跟踪状态、代理姿态接口、深度支持域、有效比例、帧龄和失视时长已验证或明确未可用。
- 708条A/B1/C派生记录，原始输入SHA回验不变；10张新图共20个PNG/PDF重建一致。

## 2. 未完成项目与对象来源

|对象|来源及精度等级|carton训练类别关系|本轮使用|
|---|---|---|---|
|历史真实carton视觉对象|真实RGB-D；物体实例身份、准确尺寸/质量/CAD未核定|权重类别为carton，具体训练实例成员未知|一张历史样本离线可用性检查；不捏造动态数字孪生|
|长盒40×30×12.5mm|精确解析仿真几何，源参考密度；硬件材料/尺寸未标定|不认定属于已训练carton|真实动态小试|
|小盒15×12×12.5mm|精确解析仿真几何，人工参数|不认定属于已训练carton|真实动态小试|
|圆柱直径20×高12.5mm|精确解析仿真几何，人工参数|不认定属于已训练carton|真实动态小试|

只改变允许的目标几何/惯量与独立mesh路径；机器人、碰撞、摩擦、执行范围、积分/求解等物理字段29项及全部opt保持一致。没有为使小物体成功修改限位/碰撞保护或自动调参重试。

缺少训练类别一致且有可靠几何的动态对象；没有已验完整物体6D估计器、正投影完全遮挡样本或受控距离/材质噪声标定。三例不构成统计性抓取成功率结论。

## 3. 动态S0—S4实际证据

下表为从230s初始化开始的**本试次局部仿真时间**，不是墙钟时间。

{chr(10).join(stage_table)}

长盒S2绝对源时刻248.304s，S3为248.306s；S4候选248.646s，249.144s确认已连续双侧接触0.500s，最终双侧保持1.004s。判据为左右MuJoCo数值接触力均>1e-6N且最终持续≥0.5s，属于预注册的数值组件判据，不是电子皮肤实测力或抬升/实物成功。

原始证据：`datasets/physics/<trial_id>/steps.jsonl`（准确路径见manifest.physics_path）、`datasets/ground_truth/<trial_id>/frames.jsonl`、`datasets/processed/<trial_id>/quality_report.json`。

关键阶段截图：`screenshots/{tid}/S0_triptych.png`、`S1_triptych.png`、`S2_triptych.png`、`S3_triptych.png`、`S4_confirmed_triptych.png`；每张有source时间/局部时间、frame_id、对象/相机、左右接触及GT路径sidecar。全部姿态在新动力学中求得。

## 4. 部分遮挡与完全失视

{chr(10).join(vis_table)}

长盒保存43帧部分遮挡。小盒与圆柱分别有88/82个无图内投影样本；最大采样失视区间约5.780/5.380s，原因是**出视野**。截图保存于各试次`out_of_fov_or_no_projection`及`partial_occlusion`前缀；具体原RGB/scene/depth字段由对应metadata给出。

没有`projected_pixels>0 && visible_pixels==0`的完全几何遮挡证据，也没有人为补造严重遮挡截图。图像内V/P与完整物体FOV覆盖不同；边界裁切单列。以上时长按15Hz相机样本估计，边界受66/68ms采样量化；不伪称精确连续时间阈值。

## 5. 部署视觉预测器验证

原有冻结carton单类分割权重SHA `8aa5ff5112ac9912471323feaba61d3ecc955b91959233d57ba6c41857853ef6`，输入640、conf0.50、IoU0.45、CPU，未降低阈值调参制造输出。

- 历史真实样本：一次实际推理得到5009像素预测掩码，允许从预测掩码和深度计算可见表面质心/PCA代理。没有该实物语义GT，不能报告分割准确率；该单帧的零sim时间只是接口占位，真实帧龄/失视时序未评价，见`results/vision_history_probe/timing_scope_annotation.json`。
- 新动态样本：每5个规则帧预测一次，3试次各59次、共177次真实调用；无推理异常，全部`no_detection`。未调度帧为`not_scheduled`，没有复制旧掩码称新预测。
- 因此本批跟踪始终lost，连续模型失视约19.648s，动态代理姿态及完整物体姿态均不可用。目标图内仍可见时模型也可能未检出；模型失视与几何失视不能混用。
- 新因果关联器是独立研究适配，不称已有生产跟踪器已验收。原PoseEstimator主要依赖TF/配置朝向，未找到可直接认定通过的完整物体6D估计器。PCA只是可见表面代理，符号/对称/遮挡歧义保留，不能用GT物体原点制造6D误差曲线。
- GT只在先冻结`prediction_metrics.json`后的离线mask评价阶段打开；无检测用空预测评价IoU，不能把GT完美mask传入预测器。

接口与实际结果：`project/perception/visual_observer.py`、`results/vision/<trial_id>/prediction_metrics.json`、`metrics.json`、`results/vision/manifest.json`。本批直接使用Ubuntu现有CPU能力，不依赖WSL；用户启动WSL不等于本轮远端服务已接入或核验。

## 6. 视觉退化适用范围

- A：新MuJoCo理想RGB-D原件不改；派生A观测层显式应用历史校正画布支持域307200像素，12117个结构空白单列。动态原始理想depth_support为全栅格，两种定义各自留证，不混为实测缺失。
- B0：同历史条件模板银行/映射证据复用，不重建通用噪声模型，也不重跑旧43项检查。
- B1：实际应用了同一个A历史短burst的10个二维缺失模板；模板原路径/SHA/相机签名/支持域/condition_id与选择种子17逐帧保存。**转移至新合成场景属于显式压力测试假设：transfer_assumption=true，calibrated_for_dynamic_scene=false。** 不估计新物体真实失效率，未放宽旧degradation.py的同条件守卫。
- C：sigma1mm、10%8像素块缺失、1%正偏10mm异常；时序drop/repeat各0.1、delay0.1±0.02s、depth_lag=1个选取观测，全为假设参数，种子29/41。深度更新不同步与RGB/depth各自source_id、delivery、age均保存；一个选取观测约3Hz，不冒称15Hz相机帧丢失。

三试次各选59帧，A/B1/C空间/C时序共708条记录。RGB不变，复用相同RGB推理结果避免重复推理；没有拿GT补预测。各条件分母分别为全支持域、预测mask域与离线GT可见域；无可见目标的GT分母保持null。C时序观察帧龄本批约0.080—0.774s，是注入值，不是实测网络延迟。

历史D405只有30帧原生、单场景三短burst，仍不足建立通用噪声/绝对误差/距离×材质模型。

## 7. 数据与版本保存

新物理run_id：`{E['run_id']}`。新原始RGB653×489、float32米深度、全局视角、支持mask、GTmask/位姿、dense2ms反馈、实际控制和阶段事件均保存。每个试次仅一次state初始化，此后qpos/qvel/time没有处方写入。原始与A/B/C派生目录分离。

9个视频均295帧、15fps、19.6667s；规则相机源时刻为66/68ms间隔，额外首触/阶段事件另存而不扰乱固定fps视频。每试次真实仿真时长19.648s。15Hz是仿真源采样率/编码率，非宿主实际吞吐或实时性能验收。

为同时满足“不覆盖旧manifest”与“更新新追溯”，本版本动态`experiment_manifest.json`冻结后未覆盖；最终新增汇总快照`manifests/P3R_delivery_v1/experiment_manifest.json`及同目录figure_manifest/data_lineage，关联物理、真实预测、退化与新图。`CURRENT_DELIVERY.json`定位该快照；所有路径以本版本根解释。父工程原manifest保持不变。

本轮资源记录：

|任务|墙钟|最后采样CPU累计|采样峰值RSS|
|---|---:|---:|---:|
{chr(10).join(cpu_rows)}

数值为实际任务采样，不把线程配置当CPU利用率，也不声明并发加速倍数。

## 8. 图表重建

生成10张新图（20个PNG/PDF），包含动力/接触、实际阶段、FOV、预测与GT对照、IoU/位姿范围、帧龄失视和A/B1/C对照。只删除自建派生测试副本后重建，20文件SHA一致；canonical图及manifest未改，旧11图未动。回执：`reports/figure_rebuild_validation.json`。

外层监测工具会话一次返回143；子验证器已在此之前写完整PASS回执并打印成功。之后核实子进程已退出，独立重查20个canonical/重建文件SHA，未重跑工作或伪称外层exit0，见`reports/figure_wrapper_termination_reconciliation.json`。

```bash
cd '{R}'
python3 -B scripts/rebuild_all_figures.py --root '{R}' --output-dir '{R}/results/explicit_new_figure_copy'
```

复现时用新的输出目录，不覆盖已完成图表。独立真实动态runner发现已有experiment_manifest即拒绝覆盖；不能删旧manifest后隐式再跑。

## 9. 失败案例与未覆盖条件

1. 首次启动在物理推进前因相对`__file__`在cwd切换后无效而失败，零步；日志和空runtime目录保留。随后以绝对脚本路径执行同一冻结源，没有改控制/模型。
2. 小盒和圆柱在本固定源控制下未接触；末控制开口23.85mm，与其较小横向尺寸及零接触力证据一致。不是泛化闭合控制器已通过，也不能按GT尺寸硬写特定开口放行。
3. 177次合成场景carton预测为空；这些原语没有被认定为已训练类别，不能把“模型可执行”写成“部署有效”。
4. 完整物体6D位姿及正投影完全遮挡仍无有效证据。未把出FOV、理想mask或可见表面PCA包装成缺失结果。
5. 上述监测会话退出异常已单独留证；此前cwd事故和恢复记录未删除或改写。

## 10. 正式E01启动条件与P3判断

**完整P3：尚未达到。P3-R有限动态/记录/负例/退化/图表补充审查已完成，当前停止。**

正式E01前至少需要：有可靠几何与实例来源的实际任务对象；在相应合成/真实域有效的分割与跟踪；明确可观测估计量和GT的物体位姿方案；在不改碰撞保护的前提下补齐小物体有效交互与需要的完全几何遮挡条件；真实D405继续按维修后补采计划完善标定/长期记录。不能用本轮3例估计正式统计结论。

用户50分钟截止为17:06:54 UTC（洛杉矶09:06:54），本轮若提前完成即停止；未启动正式E01、E02、CMAFNet/TCN/GRU训练或真实机械臂，未修改原双视角实现。
'''
# User-requested report is new in both the version and parent report index; never replaces prior reports.
name='P3-R_动态视觉观测链补充验收报告.md';new(R/'reports'/name,report);new(B/'reports'/name,report)
new(R/'README.md',f'# P3-R 有限动态视觉观测链\n\n版本根：{R}\n\n见[补充验收报告](reports/{name})。本轮动态29472步/895帧，长盒阶段链完成、小盒/圆柱未接触；177次真实YOLO动态无检出，完整P3仍PARTIAL。旧工程和manifest未覆盖。CURRENT_DELIVERY定位完整汇总manifest。禁止自动启动正式E01/E02或训练/真机。\n')
old_ok=[{'path':x['path'],'sha256':x['sha256'],'unchanged':sha(x['path'])==x['sha256']} for x in P['old_files']];assert all(x['unchanged'] for x in old_ok)
new(R/'reports/old_parent_immutability_check.json',{'status':'PASS','anchors':old_ok,'old_tests_rerun':False,'old_trials_rerun':False,'old_incident_receipts_preserved':True})
new(R/'reports/P3R_acceptance_decision.json',{'P3R_limited_supplement_delivered':True,'full_P3_accepted':False,'dynamic_cases':3,'actual_mj_steps':29472,'frames':895,'S0_to_S4_cases':1,'retained_no_contact_cases':2,'actual_dynamic_YOLO_calls':177,'dynamic_fresh_masks':0,'new_contract_checks':26,'saved_output_independent_checks':78,'figures':10,'reconstructed_png_pdf':20,'old_parent_anchors_unchanged':37,'formal_E01_started':False,'E02_started':False,'network_training_started':False,'hardware_connected':False,'automatic_progress':False,'next_action_requires_user_instruction':True})
# Preserve exact development/review scripts in this new version only.
for p in ['/tmp/p3r_root/conditions.py','/tmp/p3r_root/derive_conditions.py','/tmp/p3r_root/test_conditions.py','/tmp/p3r_root/install_dynamic.py','/tmp/p3r_root/install_analysis.py','/tmp/p3r_root/finish_delivery.py']:
 if Path(p).exists():shutil.copy2(p,R/'source_snapshot'/Path(p).name)
subprocess.run(['git','add','README.md','CURRENT_DELIVERY.json','reports','documentation','source_snapshot','project','scripts','experiment_manifest.json','manifests/P3R_delivery_v1/experiment_manifest.json'],cwd=R,check=True)
subprocess.run(['git','-c','user.name=Thesis Local Research','-c','user.email=thesis-local@localhost','commit','-m','Deliver bounded P3-R evidence with explicit full-P3 gaps and immutable old records'],cwd=R,check=True,capture_output=True)
# Do not automatically push, launch another trial, train or promote full P3.
print(json.dumps({'status':'P3R_REPORTS_SAVED','full_P3_accepted':False,'new_root':str(R),'parent_report':str(B/'reports'/name),'combined_experiment_manifest':str(release/'experiment_manifest.json'),'old_anchors_unchanged':len(old_ok)},ensure_ascii=False))
