"""Create STOP/HOLD capability and evidence reports from verified P4/P5 tables."""
import csv
import json
from pathlib import Path
import numpy as np
from audit_historical_stops import digest, manifest, rows
root=Path(__file__).resolve().parents[1]
out=root/"stop_response"
parent=root.parent
def read(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))
metrics=read(out/"stop_metrics.csv")
geometry=read(out/"finger_worktop_summary.csv")
source=next(parent.glob('SIM-REUSE-01_*'))
cfg=source/'source_snapshot/.worktrees/protocol-v3-upgrade/src/real-arm/alicia_d_driver/config/controllers.yaml'
assert digest(cfg)==manifest(source)[cfg.relative_to(source).as_posix()]
text=cfg.read_text()
assert 'stop_trajectory_duration: 0.5' in text and 'stopped_velocity_tolerance: 0.03' in text
capabilities=[
('六轴普通 STOP / 取消精确 action','源码可用，运动中后的八轴反馈未实测','VirtualExecution.stop/_cancel/_stop；StoppingCurve','停止六轴原曲线，根据当前 desired 的速度和位置生成停止多项式，终点为零期望速度。配置的 0.5 s 为曲线设计时长，0.03 rad/s 为关节控制器配置容差。','封存待测工况中运动臂的 T1–T5 并单独验实际速度、位移和反馈时效。'),
('原夹指命令及普通六轴 STOP 的联动','源码确认独立通道','VirtualExecution._joint_command/next_command','普通 STOP 替换 self.curve；独立 gripper_curve、gripper_start、gripper_goal 仍被 next_command 逐步读取。','若要同时停臂与指，需定义唯一八通道写入所有者、停止协议和旧命令拦截。'),
('作废旧目标和不新鲜的命令','部分核实，依接口而异','VirtualExecution._goal/_cancel/_joint_command/_feedback；GRIP01.request','普通 action 校验身份、重复 ID、时间、所有者，精确取消当前目标；普通夹指直发仅有来源、同步及 epoch 等自身门禁。固定夹指组件拒绝错误 run/curve、过期/未来步和冲突请求。','检查共用八轴路径的新鲜度、序号、跨写入者控制权和迟到命令；用独立反馈证明旧目标不会复活。'),
('固定闭合组件停止并锁存','8条历史夹指试次有数值回读','GRIP01.request/command/written/feedback；research_contact_coobs','仅在组件拥有固定闭合曲线、六轴参考保持原值时锁存全部8个上一条合法已写参考。每个试次从锁存至观察截止，八参考变更计数为零。','移动臂与指同时运动时的八轴原子锁存和动作撤销尚待开发验证。'),
('锁存当前实际位置','按接口区分','StoppingCurve.__init__；GRIP01.command；motion_gateway_node._hold_controller_command_after_failed_execution','普通 STOP 取当前期望。固定闭合锁存上一条已写 CTRL。网关故障恢复可在其特定新鲜反馈与运动判据下选择实际反馈或最后期望。','独立记录八轴 measured、last_written 和 chosen_hold 各自身份与来源。'),
('确认写回、停止和保持','闭合组件的速度条件有实际反馈','GRIP01.written/feedback；research_contact_tactile.feedback；eval_grip01.observe_stop','T3 对应实际写回；下一物理步验证参考已参加积分。双指及开口低速连续50 ms后给 T4，随后在定义的 T5 窗观察漂移。','移动臂停止确认、六轴驻留与时间戳因果对账；同时定义八轴 T4 和 T5。'),
('拒绝原闭合曲线重新接管','仅固定闭合所有权内通过','GRIP01.command','锁存后继续给旧曲线会抛出 GRIP01_OLD_CLOSING_CURVE_REUSED；8条回执 old_curve_resumed_count 均为0。','监督器模拟中确认新 run 清理、异步命令积压、遗漏 ACK 等拒绝路径。'),
('保持期物理不动','有条件的工程低速资格','research_contact_tactile.feedback；CONTROL-HANDOFF 的 WHOLE_ROBOT_STATIONARITY','有限保持的夹指位移仍可测；CONTROL-HANDOFF验证了既有静止状态保持0.20 s。','冻结新台架实际允许的八轴速度、驻留、漂移和不确定度，建立分段制动距离。')]
rows(root/"controller_audit"/"stop_hold_capabilities.csv",[dict(capability=a,status=b,owner=c,evidence=d,remaining=e) for a,b,c,d,e in capabilities])
t=read(root/'controller_audit'/'source_evidence.csv')
extra=dict(file=str(cfg.relative_to(parent)),sha256=digest(cfg),lines="18,31",symbol="stop_trajectory_duration / stopped_velocity_tolerance",finding="参数快照中臂停止曲线时长0.5 s、控制器目标停止速度容差0.03 rad/s；没有移动八轴的制动距离测量。")
rows(root/'controller_audit'/'source_evidence_with_config.csv',t+[extra])
def num(m,k,n):
    return f'{float(m[k]):.{n}f}'
with np.load(root/'raw_index/OBSPOSE03.npz') as arch:
    guard=dict(source_step=int(arch['source_step'][-1]),guard=str(arch['guard_failure'][-1]),actual_joint_rad_and_m=arch['q_actual'][-1].tolist(),actual_joint_speed_rad_s_and_m_s=arch['v_actual'][-1].tolist(),post_guard_feedback_rows=0,max_abs_arm_speed_rad_s=float(np.abs(arch['v_actual'][-1,:6]).max()))
(out/'terminal_guard_feedback.json').write_text(json.dumps(guard,ensure_ascii=False,indent=2)+'\n')
r1="""# 原位置伺服 STOP/HOLD 源码审计

机器人原平台有两条独立命令曲线。六轴 action 可取消，停止样条从当前六轴期望位置和期望速度开始；同时运行的夹指曲线仍有独立的采样入口。专用夹指停闭组件则在六轴参考已经固定的条件下，锁存上一条已写入的八路参考，并用后续物理反馈检查夹指运动。在现有数据中，这两个接口支持的运动状态有明确边界。

|问题|可复核的行为|尚缺的运动证据|
|---|---|---|
"""
for a,b,c,d,e in capabilities:
    r1+=f'|{a}|{d}|{e}|\n'
r1+="""
### 一次停止如何对齐

T1 取带 request_id 的 stop_sent。request_origin 或触觉采样可以早于 T1，另列在原始事件表。T2 取 stop_received。现有专用组件的这两条回执由同一工作进程、同一 request 调用连续产生，间隔包括构造和记录事件的成本。它不能度量跨主机、ROS 传输或执行器硬件的接收时延。T3 使用 hold_reference_written 的实际写后读回。adjudicated、selected 和随后第一个 hold_feedback_confirmed 各有不同含义。

T4 使用左右指和关节坐标开口三个实际速度同时进入原低速条件并持续 25 个 2 ms 间隔的确认步。T5 是确认后的观测窗口，G1–G4 的长度为 1.0 s，四条 carton 为 0.5 s。本次从原物理反馈重算，8/8 条 T4 与归档一致。每条试次对 T1–T5 全程验证了锁存参考及所有者回执；未将试次间的单调墙钟数值相减。

普通取消时 action 状态的改变可先于停止样条的物理结果。当前本地 ROS 仿真桥的 accepted feedback 消息由六个臂关节和一个夹指开口通道构成，八轴停止核验还要读取独立左右指反馈。原位置伺服包含力限幅，指令锁存后仍会随载荷和跟踪误差改变实际位置。

[原文件、函数、行号和 SHA-256](../controller_audit/source_evidence_with_config.csv) · [接口能力表](../controller_audit/stop_hold_capabilities.csv) · [完整事件序列](../stop_response/stop_receipt_timeline.csv) · [锁存及位移实测](../stop_response/stop_metrics.csv)
"""
(root/'reports'/'原位置伺服STOP_HOLD源码审计.md').write_text(r1)
r2="""# 停止响应、停止距离与保持漂移

**夹指停闭可按真实回执和速度反馈核验。方法 B 整机八路制动距离仍为 UNKNOWN。** 以下 8 次历史执行来自 4 个物理源组。G1–G4 共用 r27 检查点；CONTACT_COOBS 与 M3_ONLINE 共用源初态和一致的运动序列；M3_INDEP 和 M3_REAPPEAR 各有独立初始化。重复源的不同墙钟记录保留。各组保持相同六轴位置指令，无法从这些夹指停闭案例估计运动臂的最坏制动距离。

### 回执与实际位移

表内低速进入和确认均为相对 T3 的仿真时长。50 ms 驻留要求两侧速度以及两者速度差的绝对值均不超过历史诊断值 0.0001 m/s。额外闭合量以实测右指位置减左指位置得到的开口为准，取相对 T1 的最小值。保持漂移从 T4 起点取绝对偏移的峰值。

|历史执行|T1→T2 墙钟 ms|T2→T3 墙钟 ms|进入低速 / 确认 ms|T3→T4 墙钟 ms|确认前额外闭合 mm|观察截止额外闭合 mm|确认后开口漂移 µm|
|---|---:|---:|---:|---:|---:|---:|---:|
"""
for m in metrics:
    r2 += '|{}|{}|{}|{} / {}|{}|{}|{}|{}|\n'.format(m['series'],num(m,'T1_T2_wall_ms',4),num(m,'T2_T3_wall_ms',4),m['T3_speed_entry_sim_ms'],m['T3_T4_sim_ms'],num(m,'T3_T4_wall_ms',1),num(m,'T1_to_T4_max_extra_joint_closure_mm',5),num(m,'T1_to_T5_max_extra_joint_closure_mm',5),num(m,'T4_to_T5_max_abs_joint_aperture_drift_um',3))
r2+="""
所有执行的 T1、T2、T3 均在同一完成步。写回影响的第一份反馈在下一步。速度首次下降的描述性指标为两侧与开口实际速度绝对值的最大项，首次较前一样本下降。G4 为 4 ms，其余为 2 ms。这一变化不能单独证明停机生效。T4 命名遵从历史双指低速并驻留条件，未得到所有关节绝对速度为零的证明。每轴的正负位移、T4 实速、最大额外位移与保持漂移均保存在逐轴表。

### 实际静态几何回算

对 4,026 个从 T1 至 T5 的封存状态，只运行原冻结 MuJoCo 3.2.3 的 mj_kinematics，从实际六轴与双指反馈计算碰撞网格世界位置。r27 使用原无限平面；carton 使用原有限长方体台面。两侧都取实际参与接触的网格，计算其顶点在台面局部坐标下的最小高度；每个 carton 时刻、每一侧的最低顶点都位于顶面水平边界内且高度为正，因此垂足到顶面的长度就是这对几何的欧氏距离。对每条 carton 轨迹核对接近到位和终点快照中工作台的归档固定变换，对 r27 核对原 worktable mocap 固定回执。以下以 T1→T4 为窗，给出各指最小净距、从窗口起点起的最大逼近以及扫描窗口中任意较早点至随后点的最大逼近。单帧语义为由归档反馈重构的几何，未新运行控制或动力学。

|历史执行|Link7 / Link8 最小净距 mm|相对 T1 最大逼近 µm，Link7 / Link8|最大先高后低变化 µm，Link7 / Link8|
|---|---:|---:|---:|
"""
for m in metrics:
    rs=[x for x in geometry if x['series']==m['series'] and x['phase']=='T1_T4']
    def pair(k,scale):
        return ' / '.join(f'{float(x[k])*scale:.6f}' for x in rs)
    r2+=f"|{m['series']}|{pair('min_clearance_m',1000)}|{pair('max_approach_from_segment_start_m',1e6)}|{pair('max_peak_to_subsequent_min_approach_m',1e6)}|\n"
r2+=f"""
这些结果覆盖采样时刻的两个指定禁碰对。对表面法向方向，极小数值会受网格浮点编码与数值精度影响。未将该表解释为整个机器人所有禁碰对的连续最小净距。原轨迹中保存的 contact.dist 仅在接触被报告时有意义，夹指对目标的研究允许接触与固定桌面障碍必须分别处理。停闭时全部禁碰物体对的连续最小净距和最大逼近量，尚无同一停止窗口的直接观测或完整覆盖证书。

### 其他停止来源及应用范围

- ROBUST-03 的原零运动回执记录 mj_step=0、dispatch=0，没有可计量停止距离的轨迹。
- OBSPOSE-03 与 TRACK-DIAG 的历史末端是同一条轨迹。最后两步 Link8–carton 从 +1.863287 µm 到 −3.620420 µm，逼近 5.483707 µm。终止接触法向力为 7.415407 mN，最后一帧六轴最大绝对速度为 {guard['max_abs_arm_speed_rad_s']:.8f} rad/s。后继状态数为零，无法由进程终止推出物理系统完成制动。
- CONTROL-HANDOFF 以固定参考保持 100 个积分间隔，101 个历史样本满足其工程静止诊断。该组从已有保持态开始。G0 为闭合影子对照，均没有运动中整机同步收到 STOP 的记录。

下一次最小补证须在远离障碍的独立仿真等效台架预先核实整个可达包络及数值守卫。只允许在另行授权后选取已核验的有限小动作。每个请求关联试次及曲线身份、写入所有者的同钟收讫、八路实际写回、下一步双指及六轴反馈，覆盖低速驻留和漂移窗口。需记录申请时的速度、伺服负载、方向以及从申请至停稳的每对障碍物几何；分别冻结六轴及双指判据和误差预算。当前源组不能给出方法 B 运行中的停止距离上界。

[分窗指标](../stop_response/stop_metrics.csv) · [逐轴实测](../stop_response/axis_displacement.csv) · [工作台复算](../stop_response/finger_worktop_summary.csv) · [停机逐步反馈](../stop_response/historical_stop_samples.csv) · [适用性与缺项](../stop_response/missing_and_scope.csv) · [网格及快照来源](../stop_response/finger_worktop_geometry_sources.csv)
"""
(root/'reports'/'停止响应与制动距离分析.md').write_text(r2)
print('Archived two P4/P5 reports, interface matrix and numeric-source schema.')
