"""Read only archived stop receipts and feedback. Run with the ROBUST-05 version root."""
import argparse
import csv
import hashlib
import json
from functools import lru_cache
from pathlib import Path
import numpy as np

def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()

def load(path):
    return json.loads(path.read_text())

def rows(path, data):
    with path.open("w", newline="", encoding="utf-8") as handle:
        fields = list(dict.fromkeys(key for row in data for key in row))
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(data)

@lru_cache(maxsize=24)
def manifest(root):
    pairs = [line.split(maxsplit=1) for line in (root/"SHA256SUMS").read_text().splitlines() if line.strip()]
    return {p.lstrip("*"): h for h,p in pairs}

def run(root):
    parent = root.parent
    out = root/"stop_response"
    tracked = []
    def archived(path):
        path = path.resolve()
        base = parent / path.relative_to(parent).parts[0]
        actual = digest(path)
        expected = manifest(base).get(path.relative_to(base).as_posix())
        if expected != actual:
            raise ValueError(f"Parent SHA mismatch: {path}, expected {expected}, actual {actual}")
        tracked.append(dict(kind="parent_manifest",path=str(path),sha256=actual))
        return path
    def project(name):
        dirs = list(parent.glob(name + "_*"))
        if len(dirs) != 1:
            raise ValueError(f"ambiguous version {name}")
        return dirs[0]
    def step(event):
        return int(event["source_step"] if "source_step" in event else event["step"])
    def la(event):
        return float(event.get("simulation_time_s",event.get("time_s")))
    def verification(event, key):
        if not event.get(key):
            raise ValueError(f"Missing receipt {key}")

    evt_rows, summary, per_axis, samples, missing = [], [], [], [], []
    for name in ("G1","G2","G3","G4","CONTACT_COOBS","M3_ONLINE","M3_INDEP","M3_REAPPEAR"):
        mpath = root/"raw_index"/f"{name}.json"
        meta = load(mpath)
        data_path = root/meta["raw_npz"]
        if digest(data_path) != meta["raw_sha256"]:
            raise ValueError(f"source extraction digest mismatch {name}")
        tracked.extend([dict(kind="local_extracted",path=str(p),sha256=digest(p)) for p in (mpath,data_path)])
        group = meta["group"]
        trial = meta["trial"]
        r27 = name in ("G1","G2","G3","G4")
        caller = parent/meta["version"]
        archive = caller/(f"runs/{name}/physics/research/grip_receipts.jsonl" if r27 else "raw/contact_attempt_001/decisions/stop_receipts.jsonl")
        summ_path = caller/(f"runs/{name}/physics/research/grip_summary.json" if r27 else "raw/contact_attempt_001/decisions/stop_summary.json")
        stop_summary = load(archived(summ_path))
        receipts = [json.loads(row) for row in archived(archive).read_text().splitlines() if row.strip()]
        by = {e["event"]:e for e in receipts}
        t1,t2,t3,t4,t5 = (by[k] for k in ("stop_sent","stop_received","hold_reference_written","physical_stop_confirmed","hold_window_ended" if r27 else "stopped_observation_terminal"))
        sym = stop_summary["stop_contract" if r27 else "exact_grip_stop_readback"]
        request = t1["request_id"]
        verification(by["stop_adjudicated"],"accepted")
        assert all(e["request_id"]==request for e in (t2,t3,by["stop_adjudicated"],by["hold_reference_selected"],by["hold_feedback_confirmed"]))
        assert len({e["run_id"] for e in receipts})==1 and all(by[k]['wall_ns']<=by[l]['wall_ns'] for k,l in (('stop_sent','stop_received'),('stop_received','hold_reference_written'),('hold_reference_written','physical_stop_confirmed')))
        stages = {"stop_sent":"T1","stop_received":"T2","hold_reference_written":"T3","physical_stop_confirmed":"T4","hold_window_ended":"T5","stopped_observation_terminal":"T5"}
        for e in receipts:
            evt_rows.append(dict(series=name,group=group,trial=trial,label=stages.get(e["event"],""),event=e["event"],source_step=step(e),simulation_s=la(e),process_monotonic_ns=e["wall_ns"],request_id_in_record=e.get("request_id"),run_id=e["run_id"],curve_id=e.get("curve_id"),source_file=str(archive.relative_to(parent))))
        with np.load(data_path) as b:
            z = {key:b[key] for key in ("source_step","sim_time_s","monotonic_ns","q_actual","ctrl","v_actual","opening_m","clearance_m","min_reported_robot_contact_dist_m","collision_pair")}
        ids=z["source_step"]
        def ix(e):
            i=np.flatnonzero(ids==step(e))
            assert i.size==1 and abs(z["sim_time_s"][i[0]]-la(e))<1e-8
            return int(i[0])
        i1,i2,i3,i4,i5=map(ix,(t1,t2,t3,t4,t5))
        assert i1<=i2<=i3<i4<i5
        assert np.all(np.diff(ids[i1:i5+1])==1)
        q,v,c=z["q_actual"],z["v_actual"],z["ctrl"]
        f=np.array(t3["reference"])
        assert np.array_equal(c[i3:i5+1],np.broadcast_to(f,c[i3:i5+1].shape))
        assert np.array_equal(q[i3+1],by["hold_feedback_confirmed"]["joint_qpos"]) and np.array_equal(v[i3+1],by["hold_feedback_confirmed"]["joint_qvel"])
        aperture=q[:,7]-q[:,6]
        finger_metric=np.max(np.column_stack((np.abs(v[:,6:]),np.abs(v[:,7]-v[:,6]))),axis=1)
        bound=0.0001
        dwell=25
        if r27:
            cfg=load(archived(caller/"configs/protocol.json"))["evaluation"]
            assert cfg["gap_speed_m_s"] == cfg["side_speed_m_s"] == bound and cfg["dwell_s"] == dwell*.002
        else:
            assert stop_summary["stop_speed_bound_m_s"]==bound and stop_summary["stop_dwell_s"]==dwell*.002
        low=finger_metric<=bound
        ienter = next(i for i in range(i3+1,i4+1) if low[i:i+dwell+1].all() and i+dwell<=i4)
        idecline=next((i for i in range(i3+1,i4+1) if finger_metric[i]<finger_metric[i-1]),None)
        assert int(ids[ienter])==t4.get("qualifying_start_source_step",t4.get("qualifying_start_step")) and ienter+dwell==i4
        assert sym["old_curve_resumed_count"]==0
        stop = slice(i1,i4+1)
        hold = slice(i4,i5+1)
        whole = slice(i1,i5+1)
        xm=z["min_reported_robot_contact_dist_m"][stop]
        position_range = np.max(np.abs(q[stop]-q[i1]),axis=0)
        hold_delta = np.max(np.abs(q[hold]-q[i4]),axis=0)
        for k in range(8):
            unit="rad" if k<6 else "m"
            delta=q[stop,k]-q[i1,k]
            per_axis.append(dict(series=name,source_group=group,axis=(f"Joint{k+1}" if k<6 else ("left_finger" if k==6 else "right_finger")),unit=unit,request_q=q[i1,k],request_velocity=v[i1,k],request_to_T4_signed_min=delta.min(),request_to_T4_signed_max=delta.max(),request_to_T4_max_abs=position_range[k],T4_to_T5_max_abs_drift=hold_delta[k],T4_to_T5_endpoint_delta=q[i5,k]-q[i4,k],T4_actual_velocity=v[i4,k],T4_reference=f[k],T4_q_minus_ctrl=q[i4,k]-f[k]))
        for i in range(i1-1,i5+1):
            samples.append(dict(series=name,source_step=int(ids[i]),sim_s=z["sim_time_s"][i],feedback_monotonic_ns=int(z["monotonic_ns"][i]),opening_joint_coordinates_m=aperture[i],cad_proxy_aperture_m=z["opening_m"][i],left_velocity_m_s=v[i,6],right_velocity_m_s=v[i,7],speed_criterion_m_s=finger_metric[i],max_arm_velocity_rad_s=np.abs(v[i,:6]).max(),max_arm_delta_since_request_rad=np.abs(q[i,:6]-q[i1,:6]).max(),extra_closing_since_request_m=aperture[i1]-aperture[i],phase=("before_request" if i<i1 else "request_to_confirmation" if i<i4 else "confirmation_to_terminal"),row_kind="historical_feedback"))
        # Physical clearance requires all prohibited pairs even on separated frames. Contact.dist is a signed, reported-pair diagnostic only.
        assert not np.isfinite(z["clearance_m"][whole]).any()
        close_through_term=max(0,aperture[i1]-aperture[whole].min())
        if not r27:
            assert abs(close_through_term-stop_summary["maximum_post_request_measured_closing_m"])<1e-11
        delta_ms=lambda a,b:(b["wall_ns"]-a["wall_ns"])/1e6
        drifts=q[hold]-q[i4]
        summary.append(dict(series=name,source_group=group,trial=trial,cause=t1["trigger_reason"],scope="r27_latched_close" if r27 else "carton_first_contact_close",
            request_id=request,T1_step=step(t1),T2_step=step(t2),T3_step=step(t3),first_affected_feedback_step=int(ids[i3+1]),first_speed_fall_step=int(ids[idecline]) if idecline is not None else None,T4_qualifying_start=int(ids[ienter]),T4_step=step(t4),T5_step=step(t5),
            T1_T2_sim_ms=(step(t2)-step(t1))*2,T2_T3_sim_ms=(step(t3)-step(t2))*2,T3_first_speed_fall_sim_ms=(idecline-i3)*2 if idecline is not None else None,T3_speed_entry_sim_ms=(ienter-i3)*2,T3_T4_sim_ms=(i4-i3)*2,T4_T5_observation_sim_ms=(i5-i4)*2,
            T1_T2_wall_ms=delta_ms(t1,t2),T2_T3_wall_ms=delta_ms(t2,t3),T3_T4_wall_ms=delta_ms(t3,t4),T4_T5_wall_ms=delta_ms(t4,t5),T1_T4_wall_ms=delta_ms(t1,t4),
            max_additional_arm_rad_T1_to_T4=float(position_range[:6].max()),signed_joint_opening_at_T1_m=aperture[i1],T1_to_T4_max_extra_joint_closure_mm=1000*max(0,aperture[i1]-aperture[stop].min()),T1_to_T5_max_extra_joint_closure_mm=1000*close_through_term,
            T1_to_T4_max_extra_CAD_aperture_closure_mm=1000*max(0,z["opening_m"][i1]-z["opening_m"][stop].min()),T4_to_T5_max_abs_joint_aperture_drift_um=1e6*abs(aperture[hold]-aperture[i4]).max(),
            T4_to_T5_max_abs_one_finger_drift_um=1e6*abs(drifts[:,6:]).max(),T4_to_T5_max_abs_one_arm_drift_rad=abs(drifts[:,:6]).max(),
            T3_vs_actual_max_abs_arm_error_rad=abs(q[i3,:6]-f[:6]).max(),T3_vs_actual_max_abs_finger_error_m=abs(q[i3,6:]-f[6:]).max(),
            command_advance_after_T3_count=int(np.any(c[i3:i5+1]!=f,axis=1).sum()),fixture_original_curve_resumed_count=sym["old_curve_resumed_count"],
            peak_abs_arm_velocity_at_T4_rad_s=abs(v[i4,:6]).max(),peak_abs_finger_velocity_at_T4_m_s=abs(v[i4,6:]).max(),stop_interval_robot_contact_rows=int(np.isfinite(xm).sum()),
            min_reported_robot_contact_dist_m_T1_T4=float(np.nanmin(xm)) if np.isfinite(xm).any() else None,
            all_prohibited_min_clearance_at_stop_m=None,max_prohibited_obstacle_approach_during_stop_m=None,moving_eight_axis_stop=None,complete_rest=None))
    rob=load(archived(project("SIM-VT-ROBUST-03")/"audit/zero_motion.json"))
    hand=load(archived(project("SIM-VT-CONTROL-HANDOFF-01")/"results/acceptance.json"))["acceptance"]
    diag=load(archived(project("SIM-VT-OBSPOSE-03-TRACK-DIAG-01")/"collision_analysis/distance_summary.json"))
    assert rob["counts"]["mj_step"]==0
    actual=diag["last_two"]
    missing.extend([dict(series="ROBUST03",role="zero-motion P1 admission",status="no stop trajectory",source=rob["source_query_provenance"],new_mj_steps=0,T1_to_T5="NA",reason="静态起点 FCL 及状态恢复，物理步进计数为零"),
        dict(series="OBSPOSE03 / TRACK-DIAG",role="unexpected contact guard; one underlying physical trajectory",status="terminal guard at source step 22963",source="collision_analysis/distance_summary.json",new_mj_steps=None,T1_to_T5="NA",reason=f"最后两点 Link8–carton 由 {actual[0][2]*1e6:.6f} µm 到 {actual[1][2]*1e6:.6f} µm，差 {1e6*(actual[0][2]-actual[1][2]):.6f} µm；截止终止步，无停止请求后继续积分段。"),
        dict(series="CONTROL_HANDOFF",role="initial stationary hold",status="same reference stationary 100 intervals",source="results/acceptance.json",new_mj_steps=None,T1_to_T5="NA",reason=f"已有 {hand['WHOLE_ROBOT_STATIONARITY']['samples']} 个静止诊断样本，未从运动发出 STOP。"),
        dict(series="G0",role="r27 shadow baseline",status="no dispatched stop",source="raw_index/G0.json",new_mj_steps=None,T1_to_T5="NA",reason="原闭合曲线完成，与同源G1–G4对照。")])
    rows(out/"stop_metrics.csv",summary)
    rows(out/"stop_receipt_timeline.csv",evt_rows)
    rows(out/"axis_displacement.csv",per_axis)
    rows(out/"historical_stop_samples.csv",samples)
    rows(out/"missing_and_scope.csv",missing)
    # Bind the original and research interfaces by hash and source ranges.
    native=project("SIM-REUSE-01")/"source_snapshot/.worktrees/protocol-v3-upgrade"
    current=project("SIM-VT-M3-ONLINE-01")
    impl=current/"source/worktree/simulation_validation"
    files=[
        (native/"simulation_validation/virtual_execution.py","54-90","StoppingCurve","六轴已期望位置、速度进入受限停机样条；持续时间取原配置；末端零期望速度。"),
        (native/"simulation_validation/virtual_execution.py","378-406,423-451,650-653","VirtualExecution._goal/_cancel/_stop/stop","动作身份、取消、arm stop 安装；终止 action 的事件先于物理速度验证。"),
        (native/"simulation_validation/virtual_execution.py","462-491,491-520,565-588","_joint_command/next_command/commit_written","夹指曲线独立保存和推进；六轴 STOP 未取消 gripper_curve。"),
        (native/"simulation_validation/virtual_execution.py","252-278,589-631","_feedback/observe_step","时间戳递增、accepted 反馈，臂轨迹完成检查六轴位置速度；公开 hand 消息只有一个开口通道。"),
        (native/"src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py","2346-2435,2550-2568","_hold_feedback_after_failed_execution/_hold_controller_command_after_failed_execution","网关根据失败及新鲜实际反馈选择保持分支；保持策略所属接口与普通 STOP 不同。"),
        (impl/"grip01_stop.py","134-177,182-224","request/command","当前 run、curve、step、时间和请求 ID；锁存 last actually written 八参考，要求固定六轴；拦截旧闭合曲线。"),
        (impl/"grip01_stop.py","227-273","written/feedback","检查原 owner 写回，再用下个实际步反馈确认第一次保持生效；不签发物理停止。"),
        (impl/"research_contact_tactile.py","291-325,397-445","request/feedback","纸盒局部停闭与低速驻留判据，终止观察在确认后 250 个物理步。"),
        (impl/"research_contact_coobs.py","745-812","formal physics owner","对照上一 CTRL、六轴固定、允许开口；实际写回、步进、独立速度反馈。此处只阅读。"),
        (current/"models/frozen_scene/model.xml","75-84","position actuators","原六轴与双指位置伺服，控制参考有力限幅，保持非零误差时仍可驱动物理响应。"),
        (project("SIM-E04-B-GRIP-01")/"scripts/eval_grip01.py","144-192","observe_stop","r27 双指侧速度及相对速度、连续 26 样本、后续 1 s 观察。")]
    sr=[]
    for p,r,s,finding in files:
        p=archived(p)
        sr.append(dict(file=str(p.relative_to(parent)),sha256=digest(p),lines=r,symbol=s,finding=finding))
    rows(root/"controller_audit"/"source_evidence.csv",sr)
    rows(out/"source_checksums.csv",list({x["path"]:x for x in tracked}.values()))
    return summary

if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("version_root",type=Path)
    args=parser.parse_args()
    data=run(args.version_root.resolve())
    print("Verified",len(data),"historical closure trials in",len({r["source_group"] for r in data}),"physical source groups")
