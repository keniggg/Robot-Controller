"""Archive derived results with source hashes. No ROS or device interfaces."""
import csv,hashlib,json,shutil
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
m=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
r1=m/'gen5_plane20_wide_authorized_20261123T050555701817Z'
r2=m/'gen5_plane20_wide_continuation_20261123T051849612595Z'
out=r2/'control_review';candidate=Path('/tmp/gen5_board_plane20.vUVZWtxw')
analysis=out/'view_comparisons';analysis.mkdir()
for name in ('gen5_stage10_multiframe.json','gen5_stage10_planes.json','gen5_stage16_multiframe.json','gen5_stage16_planes.json','gen5_stage16_from_original.json'):
    shutil.copyfile(Path('/tmp')/name,analysis/name)
sources=out/'offline_sources';sources.mkdir()
for name in ('control_response_audit.py','profile_comparison.cpp','profile_comparison.csv','finalize_control_review.py'):
    shutil.copyfile(candidate/name,sources/name)
rows=list(csv.DictReader((out/'recorded_response/joint_and_sdk_samples.csv').open()))
fig,axes=plt.subplots(2,1,figsize=(10,6.4),sharex=True)
folders=list(dict.fromkeys(r['source'] for r in rows))
for ax,j in zip(axes,[4,6]):
    for topic,label,color in [('/alicia_d/accepted_joint_states','Measured','#14639c'),('/alicia_d/sdk_command','Committed SDK','#b85c12')]:
        for idx,folder in enumerate(folders):
            a=sorted([r for r in rows if r['topic']==topic and r['source']==folder],key=lambda r:int(r['stamp_ns']))
            if a:ax.plot([float(r['t_sec']) for r in a],[float(r[f'J{j}_deg']) for r in a],'.-',ms=2,lw=.8,color=color,label=label if idx==0 else None)
    ax.axvline(0,color='black',lw=.7);ax.set_ylabel(f'J{j} (deg)');ax.grid(alpha=.2);ax.legend(loc='upper right')
axes[-1].set_xlabel('Seconds from J6 command; gaps between recordings remain disconnected')
fig.suptitle('Recorded J4 settling after J6 movement',y=.99)
fig.tight_layout(rect=(0,0,1,.96));fig.savefig(out/'joint_response.png',dpi=160);plt.close(fig)
closed=[json.loads((r1/'step_01_result.json').read_text())]
closed += [json.loads(f.read_text()) for root in (r1,r2) for f in root.glob('stage_*/result_*.json')]
complete=[r for r in closed if r['terminal'].get('status')=='completed']
failed=[r for r in closed if r['terminal'].get('status')!='completed']
assert len(complete)==25 and len(failed)==2
assert all(r['terminal']['commands_published']==0 for r in failed)
inventory={'completed_single_axis_steps':len(complete),'failed_prepublication_steps':len(failed),'step_records':closed,'reached_requested_35_degree_route_station':False,'state_after_last_failure':'No subsequent motion commands; passive measurements only','PID_changed':False,'production_configuration_changed':False}
(out/'motion_inventory.json').write_text(json.dumps(inventory,ensure_ascii=False,indent=2))
work=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
paths=[work/'src/real-arm/alicia_d_driver/src/alicia_d_driver_node.cpp',work/'src/real-arm/alicia_d_driver/include/alicia_d_driver/gui_direct_profile.hpp',work/'src/real-arm/alicia_d_driver/config/controllers.yaml',Path('/opt/ros/noetic/include/joint_trajectory_controller/hardware_interface_adapter.h')]
hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
(out/'source_sha256.json').write_text(json.dumps(hashes,indent=2))
text='''# 本轮大视角诊断及控制参数核对

## 实际执行

本轮完成 25 次单轴实测运动。独立固定板诊断模型净空下界为 20 mm；20 px 取景、120 mm 相机深度及原反馈/时效/碰撞检查不变。正式源码、驱动参数、标定、PID 均未更改。

以本次宽视角路线起点（03:47 UTC 静止站）为基线，两个静止测量站的纯 RGB 转角分别为 9.129°、16.044°，部署坐标链的板中心偏差中位数分别为 3.992、4.838 mm；归档 18 站重拟合手眼的对应结果为 2.520、2.659 mm。重拟合参数仅用于离线复算，没有部署。不能将此写成新的手眼标定已解决问题。

以更早的本轮初始站（03:09 UTC）为基线，最终纯 RGB 转角为 20.724°，板中心偏差中位数 2.834 mm。此值的基线不同，不是已到达计划的“相对路线起点 20°/35°”站。35° 站尚未取得，不能宣称大跨度原故障已排除。

在相同 24×24 对曝光中，用机器人变换配准深度平面的 p95 偏差为 2.302 mm，用纯 RGB 变换为 0.923 mm。这支持继续核对坐标链，但没有单独证明结构挠曲、关节零位或手眼参数是哪一个根因。

## 两次停止

1. 第一批第二段第 7 步：`accepted source stamp stale/future`，零指令。关节源记录最大接收延迟 793.101 ms。同期相机 host_wait 的单调时长为 37.564 ms，墙钟时长为 826.917 ms；这是时钟/时间采样异常线索，不是已证实 CPU 或网络因果。原失败回执保留。新鲜静止采样恢复且驱动仍 CONFIRMED 后，在新目录建立一次有界后续批次，未清故障、未改门限。
2. 后续批次第 4 步：`intervening movement since last station`，零指令。J6 动作后，J4 在已记录的成功 SDK 帧中目标保持 −5.9765625°；实测在前一后保持窗口为 −6.15234375°，下一基线为 −5.9765625°，后续静止站为 −5.888671875°。各已记录窗口内不是孤立尖峰。图像测得前后转角约 0.281°，FK 约 0.264°，说明这次变化伴有真实视觉姿态变化，不能简单删掉为坏反馈。录制空隙没有插值补数据。其是否由负载耦合、舵机保持特性或其他硬件因素引起，尚未区分。

## PID 与实际可调层

已加载配置是 `position_controllers/JointTrajectoryController`。安装的 PositionJointInterface 适配器直接转发期望位置，不读取 PID gains。当前固定板诊断走 gui_direct，驱动 `GuiDirectProfile` 已启用，启动日志给出的有效上限为速度 0.230097 rad/s、加速度 1 rad/s²、加加速度 10 rad/s³、最短时间 0.2 s。写帧 50 Hz，状态查询 10 Hz。该曲线没有把编码器残差作为 PID 输入。普通端点微调关闭，不应把 `endpoint_feedback_trim_gain` 当作此路径的 PID。

厂家系列介绍确实宣称 PID 调制，但查阅的公开 Alicia-D 通信协议和当前 SDK 未给出可核实的 PID 读写、当前增益、保存及恢复接口。尚不能验证本机固件具体支持哪一种调参方式。不得使用 Alicia-M 夹爪 PID 接口替代 Alicia-D 六轴控制。

来源：
- https://docs.sparklingrobo.com/docs/alicia-d-series
- https://docs.sparklingrobo.com/en/docs/alicia-d-series/protocol/doc_00_intro
- https://docs.sparklingrobo.com/docs/sparkling/single-arm-control
- 当前源码路径与 SHA256 见 source_sha256.json。

## 已完成的离线平滑对照

使用实际 `GuiDirectProfile` C++ 头文件，六轴、正负各 22 个编码字，共 24 条曲线（基线和候选各 12 条）。不连接 ROS、设备或执行物理动作。目标编码字、非编辑轴不变、方向单调、原限幅均通过断言，原始退出码 0。

候选仅将加速度上限 1→0.5 rad/s²、加加速度上限 10→5 rad/s³；速度上限不增加。22 字命令曲线时间 0.587216→0.739846 s；速度边界 0.107757→0.085527 rad/s；加速度边界 0.566046→0.356587 rad/s²；加加速度 10→5 rad/s³。最大相邻 20 ms 编码字变化仍为 2。它是输入曲线对照，不是 PID 调参，也不是实机响应仿真：不能从中声称终点误差或慢回稳已改善。

命令：`g++ -std=c++14 -O2 -I src/real-arm/alicia_d_driver/include profile_comparison.cpp -o profile_comparison`，随后运行独立二进制。源码和 CSV 见 offline_sources/；本轮没有重建或替换驱动。

## 剩余工作与当前边界

- 执行原先更宽路线前，需解决跨站停稳证据不连续：不能把 0.15° 调宽或丢弃上一站来跳过这次停止。应以保留旧原件的新证据描述实际慢回稳，并验证更长保持的充分性；当前没有实施新运动恢复逻辑。
- 若调硬件 PID，需要可验证的本机固件接口、原增益读回、范围和恢复方法。否则不写未知寄存器或套用猜测增益。
- 若试软件平滑，应使用相同起止姿态和负载做单变量实测，比较实际跟踪、超调、保持漂移和固定板误差。当前候选未加载，未改正式服务。
- 相机坐标链误差和本次时间异常分别保留，运动更平滑不自动证明标定/运动学正确。
'''
(out/'REPORT.md').write_text(text)
files=[p for p in out.rglob('*') if p.is_file() and p.name!='SHA256SUMS']
sums=''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+str(p.relative_to(out))+'\n' for p in sorted(files))
(out/'SHA256SUMS').write_text(sums)
assert all(hashlib.sha256((out/line.split('  ',1)[1]).read_bytes()).hexdigest()==line.split('  ',1)[0] for line in sums.splitlines())
print(out/'REPORT.md');print('files verified',len(files))
