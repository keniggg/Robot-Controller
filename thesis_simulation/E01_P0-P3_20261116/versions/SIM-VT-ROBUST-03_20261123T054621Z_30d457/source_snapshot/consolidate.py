"""Independent result readback. Does not load the MuJoCo or FCL libraries."""
import ast
import csv
import hashlib
import json
from pathlib import Path
import numpy as np
root=Path(__file__).resolve().parents[1]
def read(name): return json.loads((root/name).read_text())
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def write(name, value):
    with (root/name).open('x',encoding='utf-8') as f:
        json.dump(value,f,ensure_ascii=False,indent=2,allow_nan=False); f.write('\n')
def table(name):
    with (root/name).open(encoding='utf-8-sig') as f: return list(csv.DictReader(f))
def csvout(name,rows):
    with (root/name).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def report(name,text):
    with (root/'reports'/name).open('x',encoding='utf-8') as f:f.write(text.strip()+'\n')
p0=read('scene_identity/receipt.json')
r=read('restored_state/recovery_receipt.json')
n=read('native_fcl/isolated/source_only_actual_native.json')
nat=n['native_result']
path=read('path_binding/path_identity.json')
cert=read('certificate_binding/certificate_readback.json')
fk=read('restored_state/source_kinematics.json')
contacts=read('restored_state/contact_comparison.json')
assert p0['p0'] and all(p0['checks'].values())
assert n['p0_sha256']==sha(root/'scene_identity/original_fixture_audit/receipt.json')
assert all(obj['model_sha256']==p0['active_mjcf_sha256'] for obj in [r,cert])
assert n['native_metadata']['mujoco_model_sha256']==p0['active_mjcf_sha256']
assert path['path_sha256']==cert['path_sha256']
assert len(table('path_binding/historical_stations.csv'))==10
a=np.load(root/'restored_state/vectors.npz')
raw=a['source']
asbits=lambda x:np.ascontiguousarray(x,dtype='<f8').view('<u8')
mismatch=lambda x,y:np.flatnonzero(asbits(x)!=asbits(y)).tolist()
assert mismatch(raw,a['masked_import'])==list(range(44,52))
assert mismatch(raw,a['after_forward'])==list(range(30,52))
assert np.all(raw[44:52]!=0) and all(np.all(a[key][44:52]==0) for key in ('fresh','masked_import','after_forward'))
assert np.array_equal(asbits(raw[1:9]),asbits(np.array(nat['q8_readback'],dtype=float)))
assert nat['bounds']=='true' and nat['collision']=='false' and n['all_eight_binary64_exact']
assert r['qpos15_exact'] and r['qvel14_exact'] and fk['camera_position_exact'] and fk['camera_rotation_exact']
assert contacts['contact_pair_multiset_equal'] and all(c['geom_names']==['target_obb','carton_work_support_geom']
     and c['efc_address']>=0 for c in contacts['current']) and contacts['current_contact_count']==4
assert cert['positive_unresolved_cells']==0 and cert['optional_target_unmet_cells']==19200 and cert['corners']==64
assert cert['checked_two_legs_space_time_partition'] and not cert['covers_general_finger_offsets']
assert read('native_fcl/isolated/isolation_result.json')['passed']
# Cross-check the setter against the saved script and the original native ABI header.
probe=root/'source_snapshot/restore_readonly.py'
tree=ast.parse(probe.read_text())
native_calls=[node for node in ast.walk(tree) if isinstance(node,ast.Call) and isinstance(node.func,ast.Attribute)
              and isinstance(node.func.value,ast.Name) and node.func.value.id=='mj']
setters=[c for c in native_calls if c.func.attr=='mj_setState']
assert len(setters)==1 and isinstance(setters[0].args[-1],ast.Name) and setters[0].args[-1].id=='safe_spec'
assert not {c.func.attr for c in native_calls}&{'mj_step','mj_step1','mj_step2','mj_Euler','mj_RungeKutta','mj_inverse','mj_resetDataKeyframe'}
assert all(v==0 for k,v in r['calls'].items() if k not in {'MjData','masked_mj_setState','mj_forward'})
assert cert['empirical_rows']==22835 and 2.70616<cert['whole_signed_box_lower_mm'][0]<2.70618
runbase=next(p for p in (root/'source_snapshot/sealed_inputs').iterdir() if p.name.startswith('SIM-VT-M3-REAPPEAR-01'))
runtime=Path(json.loads((runbase/'configs/observation_vision.json').read_text())['mujoco_path'])/'mujoco'
files=[probe,runtime/'libmujoco.so.3.2.3',runtime/'include/mujoco/mjdata.h',runtime/'include/mujoco/mujoco.h',
       *sorted(runtime.glob('_functions*.so')),*sorted(runtime.glob('_structs*.so'))]
counts=dict(r['calls'],native_source_FCL_states=1,downstream_native_pose_queries=0,new_plans=0,
            new_scene_contracts=0,training=0,tactile_samples=0)
integrity=dict(counts=counts,p1_probe_sha256=sha(probe),abi_sources={str(p):sha(p) for p in files},
               only_setter_line=setters[0].lineno,only_setter_mask=8159,control_mask=32,
               original_state_time_s=r['source_time_s'],after_forward_time_s=r['time_after_forward_s'],
               user_requested_zero_operations_verified=True,control_callback=None,model_plugins=0,
               source_query_provenance='native_fcl/isolated/source_only_actual_native.json',
               original_query_p0='scene_identity/original_fixture_audit/receipt.json',
               supplemental_scene_contract_readback='scene_identity/receipt.json',
               probe_namespace='bubblewrap read-only /, isolated network, private /dev, only restored_state writable and empty temporary filesystem',
               probe_exit_code=0,probe_elapsed_seconds_rounded=0.88,
               integrity_evidence=['restored_state/vectors.npz','restored_state/recovery_receipt.json',
                    'native_fcl/isolated/isolation_result.json','native_fcl/source_only_readback.json'])
write('audit/zero_motion.json',integrity)
rows=[]
def row(group,item,status,evidence,meaning):
    rows.append(dict(matrix_row=group,item=item,status=status,evidence=evidence,meaning_zh=meaning))
row(1,'MODEL_IDENTITY','PASS','scene_identity/file_sha256.csv','原A、测量相机、MJCF、URDF/SRDF、夹指网格及源链哈希一致。')
row(2,'SOURCE_STATE_RESTORATION','BLOCKED','restored_state/state_components.csv','原状态含8个非零CTRL；定项恢复后有138/146项逐位相等。')
row(3,'FINGER_STATE_IDENTITY','PASS','finger_audit/finger_state_and_domains.csv','两指实测位置在源MuJoCo位置读回和原生FCL读回均逐位相等。')
row(4,'SCENE_CONTRACT','PASS','scene_identity/identity_fields.json','已核实历史固定安装契约身份及冻结几何；原单次沉降授权已到期。')
row(5,'ACM_IDENTITY','PASS','native_fcl/isolated/source_only_actual_native.json','原生场景的环境配对仅固定基座/安装垫板获准，旧SRDF自碰排除保留。')
row(6,'SUPPORT_GEOMETRY','PASS','restored_state/source_kinematics.json','安装支撑和有限工作台的源步世界变换相符。')
row(6,'CARTON_GEOMETRY','PASS','restored_state/contact_comparison.json','原纸盒几何与姿态相符，4条活动支撑接触与源步同对。')
row(7,'POSE_A','BLOCKED','path_binding/historical_stations.csv','冻结值已读回；P1停止，本轮A原生查询0次。')
row(8,'OBSERVATION_MIDPOINT','BLOCKED','path_binding/historical_stations.csv','冻结中间点已读回；P1停止，本轮中间点原生查询0次。')
row(9,'POSE_B','BLOCKED','path_binding/historical_stations.csv','冻结B已读回；P1停止，本轮B原生查询0次。')
row(10,'NATIVE_FCL','PARTIAL','native_fcl/isolated/source_only_actual_native.json','新查仅源步实测八轴，无碰撞；其余站点提供父版回执。')
row(11,'PATH_HASH','PASS','path_binding/path_identity.json','完整37,617行、参考双指、分段、时钟和轨迹字节一致。')
row(12,'CONTINUOUS_CERTIFICATE_BINDING','PARTIAL','certificate_binding/certificate_readback.json','冻结模型及方法B命令轨迹的离线证书绑定通过。本轮整态恢复条件未满足，不能将下界扩到实际双指偏移。')
row(13,'VISUAL_PROJECTION','PARTIAL','path_binding/historical_stations.csv','只读投影几何已复算；实测起点相机位姿已读回，其余位姿停在P1，图像计数为0。')
row(14,'ZERO_MOTION_INTEGRITY','PASS','audit/zero_motion.json','积分、执行器目标写入、派发、曝光、YOLO、硬件均为0。')
csvout('results/acceptance_15_fields.csv',rows)
matrix=[]
for group in range(1,15):
    g=[i for i in rows if i['matrix_row']==group]
    matrix.append(dict(row=group,fields=' / '.join(i['item'] for i in g),status=g[0]['status'],
                  interpretation=' '.join(i['meaning_zh'] for i in g),sources=' | '.join(i['evidence'] for i in g)))
csvout('results/acceptance_matrix_14.csv',matrix)
stations=table('path_binding/historical_stations.csv')
joined=[]
for s in stations:
    measured=s['point']=='physical_settled_start'
    joined.append(dict(point=s['point'],ref_index=s['trajectory_row'],t_ref_s=s['path_time_s'],q8=s['q8_native_units'],
        archived_world_mm=s['world_mm'],archived_self_mm=s['self_mm'],archived_world_pair=s['world_pair'],
        archived_self_pair=s['self_pair'],archive_source=s['fcl_source'],computed_geometric_in_frame_fraction=s['offline_matrix_frustum_fraction'],
        current_query='MEASURED_SOURCE_ONLY' if measured else 'NOT_RUN_AFTER_P1_STOP',
        current_world_mm=float(nat['world'])*1000 if measured else None,current_self_mm=float(nat['self'])*1000 if measured else None,
        current_all_disallowed_collision_pairs='[]' if measured else None,native_bounds=nat['bounds'] if measured else None))
csvout('native_fcl/station_result_scope.csv',joined)
write('results/decision.json',dict(task='SIM-VT-ROBUST-03',result='BLOCKED',stopped_at='P1 SOURCE_STATE_RESTORATION',
       cause='FULL_INTEGRATION_STATE_CONTAINS_NONZERO_CTRL',zero_motion_admission_pass=False,
       new_motion_permission=False,formal_M0_M6='HOLD',field_results={r['item']:r['status'] for r in rows},
       path_archive_identity='PASS',certificate_on_frozen_reference='PASS',counts=counts))
report('P1_完整状态恢复.md',f"""
# P1 源状态恢复

源组为 `{r['source_group']}`，初始标识为 `{r['initialization_group']}`。原物理步 128，对应仿真时间 {r['source_time_s']:.17g} s。比较以小端 binary64 的位模式为准。两份独立归档的 146 项向量完全一致，向量 SHA-256 为 `{r['sealed_integration_sha256']}`。

| 读取点 | 与归档逐位相同 | 差异字段 |
|---|---:|---|
| 源 JSON 对源 JSON | 146/146 | 无 |
| 新建 MjData，导入掩码 8159 后 | 138/146 | 44–51 号 CTRL |
| 同一 MjData 执行一次 mj_forward 后 | 124/146 | 30–43 号求解器热启动值及 44–51 号 CTRL |

MuJoCo 3.2.3 的 `mjSTATE_INTEGRATION` 为 8191，含掩码为 32 的 `mjSTATE_CTRL`。本次唯一一次 `mj_setState` 明确移除 32，然后按同一 ABI 顺序装入 138 项。导入前后及 forward 后，八个本地控制槽的字节都等于零。八个封存参考全部非零。直接恢复整个向量会改写八个控制槽。历史 worker 的整包恢复使用了这项操作，历史回执已随包保留。

六轴与双指的位置和速度、carton 自由关节及其速度、仿真时钟在本次均逐位读回。`na=0` 表示无独立的驱动器激活状态，模型仍有 8 路位置伺服输入。源相机位姿逐位相等。实算工具位姿与使用封存相机位姿、冻结相机安装和工具变换还原的位姿，矩阵最大元素差为 {fk['tool_max_abs_entry_diff']:.3g}。安装垫板、工作台与 carton 的位置及旋转矩阵在两边相同。

源和本次各得到四条 target_obb 与 carton_work_support_geom 的活动约束，efc 地址分别为 1、5、9、13。夹指与目标接触数为零。零参考下的 forward 仅检验几何和约束列表；其求解载荷不提供历史控制参考下的动态支撑证据。原生 FCL 的单点输入同源步八轴实测值，与 MuJoCo 的八轴读回逐位一致。

[逐项对账表](../restored_state/state_components.csv) · [状态字段布局](../restored_state/state_layout.csv) · [前后四个实际向量](../restored_state/vectors.npz) · [接触逐条对照](../restored_state/contact_comparison.json) · [FK 与场景位姿](../restored_state/source_kinematics.json)
""")
report('下一阶段准入.md',"""
# 下一阶段准入

当前决定为 **停在 P1**。方法 B 的路径哈希和冻结几何证书可以继续引用。按当前零写入条件，原生新建 MjData 中八个控制槽无法还原到对应的封存值。审查者若仅需要几何读回，可使用本轮已交付的八轴 FCL 回执。若仍要求整态逐位恢复，所需前提是可核实的、已具有封存控制值的源状态载体，或由研究协议另行明确是否允许向隔离 MjData 写回历史 CTRL。当前档案中的 JSON、NPZ 和旧的整包恢复回执不能满足这一前提。

后续动态准入仍缺方法 B 的实际关节跟踪误差、关节速度和加速度、停止距离、制动能力、动态碰撞裕量及独立运行验证。既有证书的六轴误差盒只覆盖冻结的双指参考。历史单次固定安装沉降契约已到期。本轮没有签发新契约或运动许可。正式 M0–M6 保持 HOLD。
""")
report('零运动完整性与复核说明.md',"""
# 零运动完整性与复核

原生 FCL 由既有隔离器运行，操作限定为一个源步的静态几何查询。完整回执保存在 native_fcl/isolated。MuJoCo 诊断程序使用只读根文件系统、独立网络命名空间与私有设备目录，唯一的原生 setter 排除了 CTRL。子进程允许写入 restored_state 及私有临时文件系统。程序未注册控制回调，模型插件数为零。实际执行一次 mj_forward。仿真时钟在诊断前后均为 0.25600000000000017 s。

Windows 可直接解压完整包，阅读 reports 和 results。在 PowerShell 中使用 Get-FileHash -Algorithm SHA256 核对 ZIP 外部校验文件；解压后用 PACKAGE_SHA256SUMS 校验包内项目。小包有独立的清单。handoff/双包独立解压回执.json 记载两个独立目录的逐文件校验。

离线复核可从 restored_state/vectors.npz 读四个向量，以小端 binary64 比较。新目录中重建图表须先复制 figures/numerical_sources 的上级目录结构、restored_state/recovery_receipt.json 以及 source_snapshot/sealed_inputs 的相对层次，再对空的图表输出目录运行 source_snapshot/plot_audit.py。manifest 记录每张图的输入、脚本和哈希。

带原生依赖的研究脚本保存在 source_snapshot，Linux 复核需要父版本中的冻结依赖与本机 MoveIt/FCL。原生脚本只在新隔离版本内使用，归档目录作为证据只读。source_snapshot/sealed_inputs 为校验过的关键上游文件副本。audit/source_subset_readback.csv 给出父路径与哈希。
""")
report('SIM-VT-ROBUST-03_中文总报告.md',f"""
# SIM-VT-ROBUST-03　方法 B 零运动准入预检

**结论为 BLOCKED，停止于 P1 完整源状态恢复。** 原平台能够无损表达并检查封存起点的八个实测关节。八个非零历史控制参考无法在零 CTRL 写入条件下装入新建的 MuJoCo 数据实例。因此本轮没有继续查询 A、观察中间点、B 或轨迹连接点。

| 核验对象 | 本轮证据 |
|---|---|
| 模型、支撑与纸盒 | 身份核查 13/13 通过。当前 MJCF、实测相机碰撞网格、原部件、URDF/SRDF、场景与固定安装关系可追溯。旧单次沉降契约已过期。 |
| 原始沉降状态 | 146 项完整源向量可读。排除 CTRL 后导入 138 项，138 项逐位相同；剩余 8 项与归档不同。 |
| 原生静态 FCL | 源起点的八轴实测值逐位读回，无禁碰。Link8 到工作台最小净距 {1000*float(nat['world']):.6f} mm，自碰最小净距 {1000*float(nat['self']):.6f} mm（Link1/Link4）。 |
| 方法 B 的轨迹 | 冻结轨迹 37,617 行，2 ms 网格，75.232 s。SHA-256 为 `{path['path_sha256']}`。 |
| 连续碰撞证书 | 只读复核父版全路径、两腿区间和签名误差盒。固定双指参考下连续净距下界 {cert['whole_signed_box_lower_mm'][0]:.6f} mm，正性未决单元 0；较高的 3.245505 mm 精度目标仍有 19,200 个单元未达到。 |
| 视觉几何 | A、中间点、B 的解析入画率约 23.7643%、60.5965%、92.5000%。原关节参考与模型输入可核验。正式曝光为 0。 |

原路径在全部行使用 −25/+25 mm 的双指参考。原生查询保留实测的 −24.999546247/+25.000444224 mm。右指实测位置在机械范围内；将它当作命令会超过原单侧命令上限 0.444224 μm。路径证书约束六轴跟踪误差，本轮没有针对实际双指偏移的全路径证明。

验收矩阵按委托的 14 行展示，支撑几何和 carton 几何同列一行，另附 15 个具名字段的独立状态。场景契约的 PASS 仅指固定场景身份和几何语义。积分 0 步，执行器目标写入 0 次，控制参考派发 0 次，运动、RGB-D 曝光、渲染、YOLO 和硬件连接均为 0。正式 M0–M6 保持 HOLD。

[14 行验收矩阵](../results/acceptance_matrix_14.csv) · [全部 15 个字段](../results/acceptance_15_fields.csv) · [源状态恢复](P1_完整状态恢复.md) · [本轮与历史 FCL 对照](../native_fcl/station_result_scope.csv) · [证书适用范围](../certificate_binding/certificate_readback.json) · [停止决策](../results/decision.json)
""")
figures=[]
for base,nums,inputs in [
 ('fig01_state_readback',['fig01_control_fields.csv'],['restored_state/recovery_receipt.json','restored_state/vectors.npz']),
 ('fig02_archived_method_B',['fig02_archived_stations.csv','fig02_archived_bound.csv'],[
 'source_snapshot/sealed_inputs/SIM-VT-ROBUST-02_20261123T031125Z_069836/collision_analysis/station_profile_final.csv',
 'source_snapshot/sealed_inputs/SIM-VT-ROBUST-02_20261123T031125Z_069836/collision_analysis/precision_frontier_B.json'])]:
    names=inputs+['source_snapshot/plot_audit.py','figures/thesis_png/'+base+'.png','figures/thesis_pdf/'+base+'.pdf']+['figures/numerical_sources/'+name for name in nums]
    figures.append(dict(figure=base,inputs=inputs,numerical_sources=nums,files_sha256={n:sha(root/n) for n in names}))
write('figures/figure_manifest.json',figures)
write('experiment_manifest.json',dict(version=root.name,scope='zero-motion source-state restoration and native static preflight',status='BLOCKED_AT_P1',
       motion_authority=False,counts=counts,parent_source_ledger='audit/source_subset_readback.csv',hash_index='SHA256SUMS',
       restore_source_ledger='restored_state/reference_chain.json',historical_path_ledger='path_binding/parent_sha_readback.csv',
       model_ledger='scene_identity/file_sha256.csv',acceptance='results/acceptance_matrix_14.csv',figures='figures/figure_manifest.json',
       handoff_verification='handoff/双包独立解压回执.json',formal_M0_M6='HOLD'))
print('Readback passed; 15 named indicators / 14 display rows. BLOCKED at P1.')
