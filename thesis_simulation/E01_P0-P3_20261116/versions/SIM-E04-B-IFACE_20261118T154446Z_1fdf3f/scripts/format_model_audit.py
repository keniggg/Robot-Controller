"""Format the model audit from verified numeric receipts."""

import argparse
from pathlib import Path

from study_iface import check_root, load, need, sha


def write(root):
    check_root(root)
    m = load(root/"results/model_actuator_audit.json")
    s = load(root/"results/mujoco_static_feedback_audit.json")
    need(m["status"]=="PASS_model_readonly" and s["status"]=="PASS" and
         s["state_jsonl_sha256"]==sha(root/s["state_jsonl"]) and
         m["bundle_sha256"]==s["model_bundle_sha256"],"Feedback proofs did not match model")
    lines=[
        "# SIM-E04-B-IFACE P0 模型与执行器审计",
        "",
        "**冻结模型与无运动静态反馈核验通过。** 本轮使用 SIM-E02-B 封存 CARTON_REAL_001 的仿真代理模型。XML 与实际引用的网格及纹理独立复制，全部校对封存 SHA256。",
        "",
        "- 运行时为 MuJoCo 3.2.3。XML SHA256 为 "+m["xml_sha256"]+"。",
        "- 模型绑定使用资源包 SHA256 "+m["bundle_sha256"]+"，覆盖 XML 与实际引用的资源。各成员路径及哈希保存在模型数值审计中。",
        "- 编译模型维度为 nq=15、nv=14、nu=8。前八个公共关节按 Joint1–Joint6、left_finger、right_finger 排列。余下自由关节属于目标物真值，恢复时保持默认状态。末端位置为 Link6 在世界坐标中的位置，姿态以 wxyz 四元数表示。",
        "- 仿真步长为 2 ms，积分器为 implicitfast。旧 E02-B 驱动每物理步给定一次预先冻结的位置目标，频率为 500 Hz。旧记录每 15 Hz 规则采样一次公开机器人反馈，本轮建议重放采用封存 100 Hz 时钟。本轮执行器指令更新率为零。",
        "",
        "## 公共自由度与伺服",
        "",
        "|序号|关节|qpos / qvel 地址|关节位置限位|执行器位置目标范围|执行器力或扭矩范围|kp / kv|公开速度绝对值最大值|",
        "|---:|---|---|---|---|---|---|---:|",
    ]
    for i,(j,a) in enumerate(zip((j for j in m["joints"] if j["public"]),m["actuators"])):
        unit=a["command_unit"]
        jr=" … ".join(f"{v:g}" for v in j["position_range"])
        ar=" … ".join(f"{v:g}" for v in a["control_range"])
        fr=" … ".join(f"{v:g}" for v in a["force_range"])
        vm=s["maximum_observed_public_velocity"][j["joint_name"]]
        lines.append(f"|{i+1}|{j['joint_name']}|{j['qpos_address']} / {j['qvel_address']}|{jr} {unit}|{ar} {unit}|{fr} {a['effort_unit']}|{a['kp']:g} / {a['kv']:g}|{vm:.7g} {unit}/s|")
    a,b=(v * 1000 for v in s["stamped_opening_feedback_range_m"])
    da,db=(v * 1000 for v in s["stamped_opening_rate_range_m_s"])
    lines += [
        "",
        "八个执行器均为单位传动比的位置伺服，无独立速度执行器。编译参数体现位置误差增益与速度阻尼。实际运动依赖力限、关节限位、双指等式约束和碰撞动力学。静态读取只提供传动坐标位置和速度，命令回显、执行反馈和力反馈均为空。",
        "",
        "速度列是封存样本所观测的范围，用于描述历史数据。模型未定义公开关节的通用速度边界。旧脚本的 0.01 rad/s 是预抓取静定判据。编译模型独立传感器数量为 0，未来低层反馈的观测来源、速度限制、同步和故障回收仍需单独核验。",
        "",
        "## 指令、关节反馈与网格开口",
        "",
        "- 历史指令开口采用两指位置目标之差 u_right − u_left。左指目标更负且右指目标更正时打开，两个目标均朝零移动时闭合。各自位置目标范围为 [−0.025, 0] m 与 [0, 0.025] m，目标差值范围为 [0, 0.050] m。",
        "- 桥接选用的开口反馈为两滑动关节位置差 q_right − q_left，开口速度为 v_right − v_left。该数值按 m 和 m/s 保存，可与历史指令差独立对照。",
        "- 两滑动关节硬坐标范围分别为 [−0.05, 0] m 和 [0, 0.05] m，等式约束令两指反向。因此代数坐标差的全域为 [0, 0.100] m，存在几何干涉时的物理可达性未据此认定。沿用旧工况的 [0, 0.0501] m 开口守卫和 1e−6 的关节范围数值容差。",
        f"- 本批反馈开口范围为 {a:.6f}–{b:.6f} mm。按符号记录的速度范围为 {da:.6f}–{db:.6f} mm/s。旧关节速度峰值和指令更新率不推导新动作速度限值。",
        "- 刚体网格开口是两指碰撞网格投影到右指滑轴后的内侧支持间隔。它可量化该模型局部开口，电子皮肤厚度、刚体网格误差、实际夹持面和真实设备装配仍需物理校核。",
        "",
        "|试次|源物理步|历史位置目标差 / mm|关节开口 / mm|静态网格投影间隔 / mm|",
        "|---|---:|---:|---:|---:|",
    ]
    for p in s["geometric_opening_probes"]:
        lines.append(f"|{p['trial_id']}|{p['physics_step']}|{1000*p['historical_command_gap_m']:.9f}|{1000*p['q_gap_m']:.9f}|{1000*p['static_projected_collision_mesh_gap_m']:.9f}|")
    lines += [
        "",
        "## 碰撞与运动许可缺口",
        "",
        "模型同时包含机械臂及左右指爪的碰撞网格、detected_support_plane 平面支撑和 target_obb 长方体代理。透明目标主体的碰撞掩码有效，绿色侧面与纹理皮肤仅用于显示。默认父子碰撞过滤启用，模型有 world 与 Link1 的邻接排除。夹指和目标碰撞由各自掩码开启，其历史接触力只进入旧试次审计。",
        "",
        "旧实现用逐步接触检查识别非预期穿透，另核对关节位置、指爪开口、目标位移与倾斜。该检查没有从当前公开输入验证独立目标定位、实时运动学和整个计划区间的连续碰撞余量。正的静态投影间隔也没有涵盖轨迹扫掠与不确定物体位置。本轮运动许可证书生成仍为 unavailable。",
        "",
        "## 实际静态反馈核验",
        "",
        f"从 11 条冻结物理轨迹恢复 {s['public_states']:,} 份规则捕捉状态。每次使用新 MjData，仅设置八个公共位置、速度和原采集时刻。{s['static_forward_calls']:,} 次 mj_forward（含 3 次静态网格核对）逐次确认 ctrl、目标默认坐标和速度、支撑状态以及时间不变。运行时入口拒绝控制回调和不在只读白名单内的 API。",
        "",
        f"与原公开记录对齐的最大末端位置误差为 {s['errors_against_sealed_public_observation']['published_pose_position_m']:.3g} m。公开关节位置、开口、四元数及传动位置和速度核对的最大数值误差为 0。原始 qvel 作为静态快照恢复输入，其非零数值仍是封存速度。物理推进次数与执行器写入次数均为 0。",
        "",
        "完整位姿、关节与执行器坐标可在 results/mujoco_static_public_states.jsonl 查找。逐源路径、SHA256 和前向不变式另见 results/mujoco_static_feedback_audit.json。模型结构及绑定参数保存于 results/model_actuator_audit.json。",
    ]
    report=root/"reports/SIM-E04-B-IFACE_P0模型与执行器审计.md"
    with report.open("x",encoding="utf-8") as f:
        f.write("\n".join(lines)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    write(p.parse_args().root.resolve(strict=True))
