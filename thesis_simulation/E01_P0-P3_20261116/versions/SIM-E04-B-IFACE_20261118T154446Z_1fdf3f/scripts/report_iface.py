"""Write bridge preacceptance reports from the completed no-motion evidence."""
import argparse
from pathlib import Path

from study_iface import check_root, load, need, save

REPLAY=Path("results/archived_replay/replay_summary.json")
STATIC=Path("results/mujoco_static_feedback_audit.json")
MODEL=Path("results/model_actuator_audit.json")
TEST=Path("results/software_tests.json")
SOURCE=Path("audit/no_actuation_source_audit.json")
METHODS=("R0_quality","M0_prototype","M1_prototype")
CONDS=("nominal","delay30","drop_burst")
COMMANDS=("STOP","HOLD","REQUEST_NEW_OBSERVATION","REJECT","FAULT_LATCH")


def text(root,short,content):
    p=root/"reports"/("SIM-E04-B-IFACE_"+short+".md")
    with p.open("x",encoding="utf-8") as f:
        f.write("\n".join(content)+"\n")


def status(root,p0,static,replay,tests,src):
    need(p0["status"]=="PASS_model_readonly" and
         static["status"]==replay["status"]==tests["status"]==src["status"]=="PASS",
         "Incomplete model, integration, software or inspection receipts")
    need(static["public_states"]==replay["mujoco_static_public_frames"]==1054 and
         static["static_forward_calls"]==static["ctrl_unchanged_assertions"] and
         static["physical_data_stepping_calls"]==static["actuator_write_calls"]==replay["actuator_write_count"]==0,
         "The no-motion observation boundary did not hold")
    need(all(replay["totals"][k]==0 for k in ("physical_feedback_received","executed","accepted_for_execution","motion_permitted")),
         "Unexpected physical fields in archived replay")
    need(replay["stream_count"]==replay["independent_rebuild_matches"]==33 and
         replay["method_decisions"]==63000 and replay["event_audit"]["m0_contact_loss_rows"]==6 and
         replay["event_audit"]["m0_new_evidence_linked_stop_events"]==0,
         "Prior estimator/defect not strictly retained")
    need(tests["source"]=="software_fixture" and tests["test_count"]>=16 and tests["failed"]==0,
         "Software suite is incomplete or has mixed provenance")
    result=dict(status="PASS",bridge_interface="BRIDGE_INTERFACE_PASS",
                physical_closed_loop="HOLD",motion_certificate_generation="unavailable",
                ready_for_physical_stages=False,no_movement_preacceptance=True,
                model_bundle_sha256=p0["bundle_sha256"],static_public_frames=1054,
                static_forward_calls=static["static_forward_calls"],source_groups=replay["source_group_count"],
                archived_streams=33,decision_timestamps=replay["decision_timestamps"],shadow_advisories=63000,
                software_cases_passed=tests["passed"],frozen_m0_gap_cases=6,
                actuator_write_count=0,physics_step_calls=0,hardware_connected=False,
                original_model_changed=False,historical_artifacts_changed=False)
    save(root/"results/acceptance.json",result)
    return result


def main_report(root,s,p0,a,r,test):
    totals=r["totals"]
    opening=a["stamped_opening_feedback_range_m"]
    contents=[
        "# SIM-E04-B-IFACE 反馈桥接接口验收报告","",
        "**BRIDGE_INTERFACE_PASS。PHYSICAL_CLOSED_LOOP = HOLD。**",
        "已接通封存估计、原始建议、MuJoCo 静态公开状态和独立安全监督。"
        f"复用 {s['source_groups']} 个物理源组的 {s['archived_streams']} 条历史流，"
        f"在 {s['decision_timestamps']:,} 个决策时刻保存 {s['shadow_advisories']:,} 条桥接建议。"
        "R0、M0、M1 各自保留完整回放。原预测、检查点与前序建议不重算、不重选。","",
        "## 真实模型接口与静态读回","",
        f"冻结 CARTON_REAL_001 模型由 MuJoCo {p0['runtime_mujoco']} 实际编译核验，"
        f"含六个旋转关节和两个滑动夹指，对应 {p0['nu']} 个位置伺服。"
        f"模型物理时间步 {p0['timestep_s']*1000:.0f} ms，原封存试次在该步长上更新仿真指令。"
        "本版本用 15 Hz 历史公开状态及 100 Hz 决策，以因果最近源状态拼接。",
        "",
        f"{a['public_states']:,} 个公开状态通过真实静态 mj_forward 重建。"
        "可读取六轴和夹指的 qpos／qvel、世界坐标 Link6 位姿、开口及开口变化率、"
        "伺服传动坐标和速度。模型没有独立执行器传感器，执行回显和力矩反馈为空。"
        "公开状态与封存的关节、末端和开口读数逐项复核一致。",
        "",
        "开口反馈定义为 q_right − q_left，速度为 v_right − v_left。开口指令独立为 u_right − u_left。"
        "冻结两个伺服的指令区间合成 0–50 mm，滑动关节位置限位合成的代数区间为 0–100 mm，"
        "历史保护采用 50.1 mm 上限。"
        f"本批公开指位移差为 {opening[0]*1000:.4f}–{opening[1]*1000:.4f} mm。"
        "另按指部碰撞网格投影验证几何间距，该结果限模型静态几何，不代表带电子皮肤实机开口。",
        "",
        "## 命令语义和回执账本","",
        "STOP、HOLD、REQUEST_NEW_OBSERVATION、REJECT 与 FAULT_LATCH 已接通影子日志。"
        "保留原建议、独立安全结果、唯一命令 ID 和分阶段时间字段。",
        "",
        "| 阶段 | 数量 | 证据范围 |","| --- | ---: | --- |",
        f"| 创建 | {totals['created']:,} | 影子决策时钟 |",
        f"| 接收 | {totals['received']:,} | 影子日志入口 |",
        f"| 影子接受 | {totals['shadow_accepted']:,} | 记录合规建议或保护符号 |",
        f"| 拒绝 | {totals['rejected']:,} | 明确拒绝当前请求 |",
        f"| 执行器接受 | {totals['accepted_for_execution']:,} | 实验禁用执行传输 |",
        f"| 已执行 | {totals['executed']:,} | 执行时间保持为空 |",
        f"| 实际执行反馈 | {totals['physical_feedback_received']:,} | 静态读回和软件回执分别留证 |",
        "",
        "每条记录保留时间和门控语义，软件构造回执有 software_fixture 来源。"
        "归档状态仅当源时间不晚于决策才进入桥接。真实运动许可生成 unavailable，"
        "桥接对独立证书、时效、模型与状态身份、动作及目标作用域执行核验。",
        "",
        "## 验证与保留缺陷","",
        f"{test['passed']} 项软件测试通过，覆盖缺失或过期授权、模型／状态不匹配、反馈倒退、"
        "重复命令、机械限位、看门狗超时和试次复位。",
        "",
        f"33 条已桥接流从初始状态各重建一次，保存结果逐字节一致。"
        f"事后比对保留 {r['event_audit']['event_rows']} 条事件。"
        "M0 在两个失接触事件及三种条件下，共六个原始条件仍缺由合法失接触证据触发的新停闭转换。"
        "桥接的拒绝或故障锁存保留为新接口行为，未计作估计器修复。",
        "",
        f"共 {a['static_forward_calls']:,} 次静态向前计算，包含公开反馈和三个几何探针。"
        "每次均复核 ctrl 不变，其他隐藏模型状态未写入。"
        "mj_step、mj_step1、mj_step2、执行器命令写入和真实硬件通信均为零。"
        "起止核对冻结检查点、历史档案、A 模型、生产仓库状态与原标定哈希。",
        "",
        "下一阶段物理闭环仍需可信在线接口、独立运动学及连续碰撞检查、有效速度与动态停止的证据。真实电子皮肤 P0 保持 BLOCKED，C0–C4 保持 HOLD。"]
    text(root,"反馈桥接接口验收报告",contents)


def safety_report(root,r):
    counts={(row["condition"],row["estimator_id"]):row for row in r["counts"]}
    lines=[
        "# SIM-E04-B-IFACE 安全监督与许可审计","",
        "监督器检查 SHADOW_ONLY 模式、公开状态完整性、关节和开口限位、观测年龄、动作请求和凭据。"
        "当前执行器连接为空。所有许可字段仅用于软件合同测试，关闭真实和仿真运动发送路径。",
        "",
        "## 独立运动许可证书","",
        "MotionCertificate 将证书标识、模型包哈希、公开机器人状态哈希、"
        "动作和目标范围、有效起止时钟、关节位置／速度限制、夹爪增量／速度、运动学与连续碰撞校验字段绑定。"
        "状态改变时摘要改变，需要重新核验。缺失、过期、不匹配或碰撞证据缺失均拒绝授权。"
        "独立连续碰撞与可信签发程序仍缺，保留 motion_certificate_generation = unavailable。"
        "测试中的清距和速度仅用于构造数据。",
        "",
        "## 回放结果","",
        "| 条件 | 估计器 | STOP | HOLD | 重观测 | REJECT | FAULT_LATCH |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: |",
    ]
    for c in CONDS:
        for m in METHODS:
            n=counts[c,m]["bridge_command_counts"]
            lines.append("| "+c+" | "+m+" | "+" | ".join(str(n.get(k,0)) for k in COMMANDS)+" |")
    e=r["event_audit"]
    lines.extend(["",
        f"原始估计缺测或过期 {r['totals']['original_estimate_invalid']} 条方法记录，跨三方法共享相同物理时刻。"
        "安全监督不补写接触状态或动作结果。过期时保持禁止正向运动。"
        f"若失接触或看门狗进入故障，随后只有显式试次复位重置锁存。"
        f"前序 {sum(x['original_advice_counts'].get('HOLD_POSITION',0) for x in r['counts'])} 条保持建议经独立监督后保留 "
        f"{sum(x['bridge_command_counts'].get('HOLD',0) for x in r['counts'])} 条，其余因失接触后需要显式复位而被拒绝。",
        "",
        f"冻结的 {e['remaining_source_evidence_linked_stops']} 条有证据关联的新停闭事件中，"
        f"同一时刻保留映射至桥接 STOP 的为 {e['translated_source_evidence_linked_stops']} 条。"
        "被更保守门拦截的源建议继续保存，不能按执行事件补记。"
        f"M0 六个失接触条件的历史停闭建议存在于 {e['m0_any_archived_stop_events']} 个窗口，"
        f"桥接 STOP 出现在 {e['m0_bridge_mapped_stop_events']} 个窗口，原失接触新停闭为 0。"
        "详见逐事件关联记录。",
        "",
        "看门狗、重复 ID 与反馈时间倒退均在软件构造包中验证。"
        "软件测试使用明确的 software_fixture 来源，物理执行接受、执行时间和状态反馈在回放保持为空。"
        "双侧与保持没有赋予稳定性或滑移有效标签。",
        "",
        "本验收覆盖接口来源、拒绝、锁存、复位、时间关系和结构核验。碰撞裕量、实际停住时间、"
        "执行力或速度、夹持成功和物体稳定仍属于后续物理反馈试验。"])
    text(root,"安全监督与许可审计",lines)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",required=True,type=Path)
    r=p.parse_args().root.resolve(strict=True)
    check_root(r)
    p0,st,rs,sw,src=(load(r/x) for x in (MODEL,STATIC,REPLAY,TEST,SOURCE))
    s=status(r,p0,st,rs,sw,src)
    main_report(r,s,p0,st,rs,sw)
    safety_report(r,rs)
    print("Interface PASS and physical HOLD reports saved.",flush=True)


if __name__=="__main__":
    main()
