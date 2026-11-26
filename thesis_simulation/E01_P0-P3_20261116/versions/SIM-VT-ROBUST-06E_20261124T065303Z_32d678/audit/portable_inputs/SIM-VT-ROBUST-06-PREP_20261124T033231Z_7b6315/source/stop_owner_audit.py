"""Verify frozen control sources by bytes before producing the P0 interface map."""
from pathlib import Path
import argparse
import csv
import hashlib
import json


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--versions",required=True,type=Path)
    p.add_argument("--output",required=True,type=Path)
    p.add_argument("--live-worktree",type=Path,required=True)
    args=p.parse_args()
    b=args.versions
    reuse="SIM-REUSE-01_20261119T012026Z_3b8ebc"
    pre="source_snapshot/.worktrees/protocol-v3-upgrade/"
    m3="SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9"
    old="SIM-VT-ROBUST-05_20261123T073404Z_744712"
    a04="SIM-VT-ROBUST-04A_20261123T070016Z_173aff"
    src={
        "VE":(reuse,pre+"simulation_validation/virtual_execution.py"),
        "SG":(reuse,pre+"simulation_validation/production_sensor_graph.py"),
        "WK":(reuse,pre+"simulation_validation/a_physics_worker.py"),
        "BE":(reuse,pre+"tools/mujoco_digital_twin_server.py"),
        "MG":(reuse,pre+"src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py"),
        "MC":(reuse,pre+"simulation_validation/native_commander.py"),
        "TC":(reuse,pre+"simulation_validation/trajectory_component.py"),
        "PG":(reuse,pre+"src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/observation_path_guard.py"),
        "YC":(reuse,pre+"src/real-arm/alicia_d_driver/config/controllers.yaml"),
        "YL":(reuse,pre+"src/real-arm/alicia_d_moveit/config/joint_limits.yaml"),
        "G1":(m3,"source/worktree/simulation_validation/grip01_stop.py"),
        "GT":(m3,"source/worktree/simulation_validation/research_contact_tactile.py"),
        "GP":(m3,"source/worktree/simulation_validation/research_contact_coobs.py"),
        "MD":(m3,"models/frozen_scene/model.xml"),
        "GR":("SIM-E04-B-GRIP-01_20261119T015908Z_784150","scripts/eval_grip01.py"),
        "S5":(old,"safety_supervisor/supervisor.py"),
        "A5":(old,"controller_audit/source_evidence_with_config.csv"),
        "A4":(a04,"experiment_manifest.json"),
        "C4":(a04,"state_readback/CTRL.csv")}
    rows=[
 ("VE","378–406","VirtualExecution._goal","gateway FollowJointTrajectory","goals, active, curve, curve_start","bus.now_ns + relative trajectory time","校验动作标识、来源与速度绑定。"),
 ("MC","195–198","Native commander's stop","MoveIt local API","execution.stop","同步服务回调/总线时间","转交本地执行器。"),
 ("VE","420–451;650–653","_stop, _cancel, stop, _trajectory_command","精确动作取消、MoveIt stop、空控制曲线","active / arm curve from desired","bus.now_ns + step_ns","取消成功仅结束动作；安装六轴停机曲线，夹指曲线仍独立。"),
 ("VE","53–88","StoppingCurve","VirtualExecution._stop","six-dimensional stop polynomial","原停机时长和相对秒","以期望速度起始，复用原速度上界校验。"),
 ("VE","462–490","_joint_command","/joint_commands 本地订阅","gripper_curve, gripper_goal, gripper_start","bus.now_ns + step_ns","目标为总开口，软件命令范围0–50 mm。"),
 ("TC","40–69;191–226","SourceSpline.sample / TrajectoryComponent.command","组件或VirtualExecution","生产样条数值/六轴速度，组件阶段","相对仿真秒","独立软件测试直接调用原 SourceSpline 构造及采样入口。"),
 ("PG","597–631","segment_coefficients, _polynomial","SourceSpline; _joint_command; next_command","数学数组","归一化段时间","八路合成闭合用原五次多项式核与 ±gap/2 坐标映射。"),
 ("SG","478–497","next_command, commit_written","a_physics_worker.main","VirtualExecution pending/commit","sim_time、real_steps","原 transport 调度与物理写回分离。"),
 ("VE","491–564","next_command","ProductionSensorGraph.next_command","pending.target, requested_targets, command_velocity","epoch+round(sim_time*1e9); command_period","六轴轨迹和独立夹指曲线在同一个参考包合并，需上一提交完成。"),
 ("WK","716–740","main worker control loop","原a_physics_run隔离物理子进程","targets, backend, commit_written","每个2 ms物理步之前","在backend写入成功后核对指令，再推进积分；本轮只读。"),
 ("BE","2384–2403","_command_arm_joint_positions","a_physics_worker","data.ctrl[actuator_id]","worker步进前","唯一实际写入路径，本轮未调用。"),
 ("VE","565–588","commit_written","原worker经graph回执","pending -> written; write_step","实际控制参考写入后，步进前","实际8维值同提交完全一致才可回执。"),
 ("VE","252–278;589–631","_feedback / observe_step","accepted_joint_states; 原图 update","last_feedback, last_feedback_velocity; arm/hand state","可验的源步、总线仿真时戳","公开夹爪反馈只有一个开口，无法据此重建左右实际坐标。"),
 ("WK","742–756","测量记录","物理线程在步进后","data.qpos / qvel / ctrl / actuator_force","真实完成步与data.time","具备独立双指反馈的模型数据源。"),
 ("MG","2346–2435;2550–2568","_hold_feedback_after_failed_execution / _hold_controller_desired_command","特定失败路径","gateway controller hold","ROS时间与反馈新鲜度","保持方式依上下文；无证据允许将任意STOP替换为实际位置。"),
 ("G1","135–177;201–245","request / command / written","已有固定臂闭合组件","_last_written, _frozen, _stop_request","completed_step 与 time_s","该接口要求固定臂，可核查上次真实写回，拦截旧闭合参考。"),
 ("G1","246–273","feedback","固定臂闭合试验线程","实际两指速度/开口与锁存确认","步进后实际采样","提供特定夹指反馈确认。"),
 ("GT","291–325;397–445","request / feedback","既有接触研究 worker","触觉/夹指状态","实际物理步及停后观察段","历史接触试次，范围局限于固定臂。"),
 ("GP","745–812","formal physics owner","接触试次原worker","真实执行器/积分/读回","2 ms物理步","本轮仅定位源码。"),
 ("GR","144–192","observe_stop","r27停闭评价","左右及相对速度/后续保持","实际窗口26样本、50 ms","不构成八轴台架阈值来源。"),
 ("MD","75–84","position actuators","MuJoCo模型","八个位置伺服","每物理步","位置参考、力和命令范围；冻结非零参考仍可产生力。"),
 ("YC","18;31","alicia_controller","Noetic速度控制完成标准","停机样条时长、目标终止速度","0.5 s、0.03 rad/s","原控制器参数，未认证台架停稳和制动距离。"),
 ("YL","9–49","joint_limits","原MoveIt配置","六轴速度/加速度上限","配置、无时钟","原样条静态小试沿用此文件的六轴速度上限。"),
 ("S5","52–200","Supervisor.evaluate/_check_stop","历史离线重放","decision / reason","源时刻、交付与评估","日志监督；没有执行请求或物理制动证据。"),
 ("A4","1–35","experiment_manifest","ROBUST-04A离线恢复核验","模型、状态、路径身份","历史保存时刻","原146项状态恢复已完成；本次文件级引用。"),
 ("C4","1–9","state_readback/CTRL","ROBUST-04A离线恢复","八路历史伺服参考","源状态时刻","参考与实际位置独立。")]
    out=args.output/"owner_audit";out.mkdir(parents=True,exist_ok=True)
    identities={}
    entries={}
    for label,(version,rel) in src.items():
        file=b/version/rel
        if version not in entries:
            entries[version]={name:sha for sha,name in
                (l.split("  ",1) for l in (b/version/"SHA256SUMS").read_text().splitlines() if "  " in l)}
        sha=digest(file)
        if sha!=entries[version].get(rel):raise RuntimeError("original SHA mismatch "+str(file))
        live=args.live_worktree/rel[len(pre):] if version==reuse else None
        identities[label]=dict(path=str(file),sha256=sha,manifest=str(b/version/"SHA256SUMS"),
                               live_worktree_path=str(live) if live else None,
                               live_sha256=digest(live) if live is not None and live.is_file() else None)
    for row in csv.DictReader((b/old/src["A5"][1]).open()):
        path=b/row["file"]
        if digest(path)!=row["sha256"]:raise RuntimeError("ROBUST-05 audit no longer matches "+str(path))
    (out/"source_identities.json").write_text(json.dumps(identities,ensure_ascii=False,indent=2)+"\n")
    with (out/"interfaces.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow(("file","sha256","line_range","interface","caller","writer_or_output","clock","finding"))
        for label,*columns in rows:w.writerow((identities[label]["path"],identities[label]["sha256"],*columns))
    print("Verified",len(identities),"source files and",len(rows),"interfaces.")


if __name__=="__main__":main()
