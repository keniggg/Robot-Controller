"""Compose an inactive four-segment protocol from frozen reference ranges and archived geometry."""
import csv,json
from pathlib import Path
root=Path(__file__).resolve().parents[1]
P=root/'segment_protocols'
ss=json.loads((P/'frozen_segment_parameters.json').read_text())
def read_tab(name):
    with (root/name).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
N=read_tab('path_clearance/nominal_segment_minima.csv')
stress=read_tab('path_clearance/four_segments_summary.csv')
t=['# 方法 B 四段动态验证协议草案','',
'状态为 DESIGN_ONLY。四段参考均从同一个 37,617 行冻结文件读取，行号从零起，相邻段共用端点。每段单独授权。前段末态只能来自同模型同次合格执行，不能以参考姿态替代实测起点。','',
'|阶段与起止行|参考时长 s|最大角速度 rad/s 与最大角加速度 rad/s²（六轴取最大）|名义全场离散最小 mm|历史扰动全场保守最小 mm（已映射离散点）|参考切片 SHA-256|',
'|---|---:|---:|---:|---:|---|']
for s in ss:
    name=s['segment'];sel=[r for r in N if r['segment']==name and r['field'] in ('world','self')]
    ssmin=min(float(r['minimum_nominal_grid_mm']) for r in sel)
    ts=[float(r['all_mapped_8axis_grid_lower_mm']) for r in stress if r['segment']==name and r['field'] in ('world','self')]
    t.append(f"| {name}，{s['first']}–{s['last']} | {s['last_s']-s['first_s']:.3f} | {max(s['velocity_abs_max']):.6f} / {max(s['accel_abs_max']):.6f} | {ssmin:.6f} | {min(ts):.6f} | {s['sha256_q8_LE_f64_rows']} |")
t+=['','完整路径哈希为 '+ss[0]['sha256_full_file']+'。同目录 frozen_segment_parameters.json 给出每段 start_q8、end_q8、各轴 min/max、速度、加速度、jerk 与含时间的切片哈希。允许研究的参考范围限于该切片的逐点顺序，任意落在逐轴极值之间的组合仍需保留全部原守卫。历史扰动栏使用最终 four_segments_summary.csv；初筛中的非正下界另存。以上净距限于已映射离散状态，数值受原生 FCL 距离读数精度限制。','',
'## 分段交接与结束判据','',
'1. source_to_A 从冻结物理起点及原始合法控制参考开始，按源保持、过渡、接近 A 至其保持边界推进。原历史轨迹在到 A 前因意外接触停止。前置条件包括起点八路原样读回、模型与安装契约匹配、独立制动预算通过；退出时记录 A 实测状态、停止及保持反馈、净距。','',
'2. A_to_W 只从已验收的 A 实测末态进入。核对冻结 A 与观察中间点 W 的时间切片，监测离开 A 附近的两指、工作台和 carton 净距。W 末端保存完整位置、速度、参考与本次状态身份。','',
'3. W_to_B 只接受上一段 W 的合法末态。全程保留两指与目标、两指与工作台以及机器人自碰检查。B 端必须同时核对实际速度和保持资格；投影比例只作为观察几何记录。','',
'4. B_hold 的 1.332 s 为最短且指令恒定的设计段，起点必须已合法到达 B。保持八路参考并逐步记录实际反馈和漂移。不能为先测该段直接跳到近障碍的 B。','',
'每段目标除参考索引抵达之外，还须验证八轴映射及反馈时效、原关节限位、执行/看门狗与全部禁碰对，完成约定停稳与保持窗口，并保存源步、单调墙钟、控制器确认和终点物理状态。任何哈希不合、非预期接触、越界、超额接近、反馈中断、路径索引继续推进或停止证据缺失，均中止并封存该段；后段不得自动开始。','',
'## 可执行前的净距和停止条件','',
'动态可用净距须大于该阶段能证明的最坏采样与交付等待期间逼近量、从接收到八轴停稳的额外逼近量、保持漂移以及数值/几何误差预留之和。每项按实物量区分 rad、m、m/s 和 s；角位移须经本模型各禁碰对的位移上界转换。重复计算的误差不能重复扣减。所有项统一到同一场景、对偶、速度、负载范围，逐步检查最不利碰撞对。现有夹指停闭观察与静态净距不能独立填入全轴制动项。四段停止距离、八轴误差阈值、动态安全净距和超时均为待标定，任一缺项均保持 BLOCKED。']
(P/'四段动态验证协议.md').write_text('\n'.join(t)+'\n',encoding='utf-8')
