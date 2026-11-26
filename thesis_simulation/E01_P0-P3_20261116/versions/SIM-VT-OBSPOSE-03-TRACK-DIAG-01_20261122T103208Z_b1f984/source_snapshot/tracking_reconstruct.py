"""Hash and pair every formal feedback row with its applied native reference, no engine import."""
import hashlib,json
from pathlib import Path
import numpy as np

D=Path(__file__).resolve().parents[1]
P=D.parent/"SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228"
RUN="raw/physics/formal_001/"
NAMES=["Joint"+str(i) for i in range(1,7)]+["left_finger","right_finger"]
def h(p):
    v=hashlib.sha256()
    with p.open("rb") as f:
        for b in iter(lambda:f.read(1048576),b""):v.update(b)
    return v.hexdigest()
def save(p,data):
    with p.open("x",encoding="utf-8") as f:json.dump(data,f,ensure_ascii=False,allow_nan=False,indent=2);f.write("\n")
def main():
    plan=json.loads((D/"configs/tracking_protocol.json").read_bytes())
    idx={s.split("  ",1)[1]:s[:64] for s in (P/"SHA256SUMS").read_text().splitlines()}
    refs={}
    def checked(name):
        p=P/name;assert h(p)==idx[name],name;refs[str(p)]=idx[name];return p
    raw=P/(RUN+"physics_trace.jsonl")
    archive=np.load(checked("plans/native_formal_reference.npz"),allow_pickle=False)
    meta=json.loads(checked("plans/native_formal_reference.json").read_bytes())
    limits=json.loads(checked("configs/native_reference_policy.json").read_bytes())
    contract=json.loads(checked("plans/contract_formal_001.json").read_bytes())
    for name in ("source_snapshot/obspose_worker.py","source_snapshot/obspose_dispatch.py","source_snapshot/native_format_sections.py","source_snapshot/native_reference_packet.py","configs/formal_dynamics_scope.json",RUN+"trial_receipt.json","results/formal_stage_feedback.csv","results/final_two_feedback_rows.jsonl","results/formal_stop_geometry.json","plans/fcl_actual_references/reference_coverage.json","plans/native_reference_admission.json","raw/independent_settled/trajectory.jsonl","source_snapshot/obspose_physical_evidence.py"):checked(name)
    model=Path(contract["files"]["model"]["path"]);assert h(model)==contract["files"]["model"]["sha256"]
    refs[str(model)]=h(model)
    for k in ("applicable_original_guard","mechanical_config"):
        c=meta[k]; assert h(Path(c["path"]))==c["sha256"];refs[c["path"]]=c["sha256"]
    for k in ("original_source","original_protocol"):
        orig=Path(limits[k+"_path"]);assert h(orig)==limits[k+"_sha256"];refs[str(orig)]=limits[k+"_sha256"]
    refs[str(D/"configs/tracking_protocol.json")]=h(D/"configs/tracking_protocol.json")
    rr,pp=archive["refs"],archive["phase"].astype(str)
    fields=["q_native","qvel","ctrl","force","source_step","sim_time","monotonic_ns","target_xyz","target_quat","support","robot_target","writer_calls"]
    rows={k:[] for k in fields};dig=hashlib.sha256()
    with raw.open("rb") as stream:
        for i,line in enumerate(stream):
            dig.update(line);r=json.loads(line)
            assert r["step"]==i==r["applied_reference_index"]==r["applied_reference"]["step"] and r["phase"]==pp[i]
            q=np.asarray(r["robot_qpos"]);ctrl=np.asarray(r["ctrl"])
            assert np.array_equal(rr[i],ctrl) and np.array_equal(ctrl,r["actuator_position_reference"])
            assert np.array_equal(rr[i,:6],r["applied_reference"]["arm_position_rad"])
            assert np.array_equal(q,[r["robot_named_qpos"][n] for n in NAMES])
            assert np.array_equal(q-ctrl,[r["tracking_error"][n] for n in NAMES])
            assert np.array_equal(r["robot_qvel"],[r["robot_named_qvel"][n] for n in NAMES])
            assert np.array_equal(r["qpos"][:8],q) and np.array_equal(r["qvel"][:8],r["robot_qvel"])
            vals=(q,r["robot_qvel"],ctrl,r["actuator_force"],r["source_step"],r["simulation_time_s"],r["monotonic_ns"],r["target_pos_m"],r["target_quaternion_wxyz"],r["active_support"],r["actual_robot_target_contact"],r["ctrl_writer_calls"])
            for k,v in zip(fields,vals):rows[k].append(v)
    assert dig.hexdigest()==idx[RUN+"physics_trace.jsonl"];refs[str(raw)]=dig.hexdigest()
    end=r;N=len(rows["sim_time"]);dt=meta["dt_s"]
    result={k:np.asarray(v) for k,v in rows.items()};result.update(local_step=np.arange(N),phase=pp[:N],names=np.asarray(NAMES),error=result["q_native"]-result["ctrl"])
    assert end["step"]==end["ctrl_writer_calls"]==N-1==22835 and N-1==sum(np.diff(result["writer_calls"]))
    assert end["guard_failure"]=="PREGRASP_UNEXPECTED_PHYSICAL_CONTACT" and np.array_equal(result["source_step"],np.arange(N)+128)
    assert np.allclose(np.diff(result["sim_time"]),dt,rtol=0,atol=1e-12) and np.all(np.diff(result["monotonic_ns"])>0)
    def rate(a):return np.diff(a,axis=0,prepend=np.full((1,a.shape[1]),np.nan))/dt
    result["v_ref"]=rate(result["ctrl"]);result["a_ref"]=rate(result["v_ref"]);result["jerk_ref"]=rate(result["a_ref"]);result["a_actual"]=rate(result["qvel"])
    path=D/"tracking/joint_feedback.npz"
    with path.open("xb") as f:np.savez_compressed(f,**result)
    e=result["error"][1:];mx=np.abs(e).argmax(axis=0)
    save(D/"tracking/error_envelope.json",dict(source_group=end["source_group_id"],steps=len(e),exclude_boundary_0=True,units=["rad"]*6+["m"]*2,
        names=NAMES,signed_min=e.min(axis=0).tolist(),signed_max=e.max(axis=0).tolist(),max_abs=np.max(abs(e),axis=0).tolist(),peak_local_steps=(mx+1).tolist(),
        eight_axis_joint_errors_at_peaks=e[mx].tolist(),physical_sources=1,retained_fingers=True,componentwise_bounds_do_not_assume_joint_extrema_cooccur=True,npz_sha256=h(path)))
    save(D/"tracking/tracking_input_receipt.json",dict(sources=refs,full_bytes=raw.stat().st_size,source_group=end["source_group_id"],source_run=end["run_id"],used_steps=N-1,stored_rows=N,native_total_rows=len(rr),dt_s=dt,mj_step_calls_added=0))
    print("paired",N-1,result["error"][1:].min(axis=0),result["error"][1:].max(axis=0))
if __name__=="__main__":main()
