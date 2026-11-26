"""Pure read-side adapter integration test. No graph, machine/ROS node or writer."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check_archived(root, rel):
    rows = [r for r in (root/"SHA256SUMS").read_text().splitlines() if r.endswith("  "+rel)]
    path = root/rel
    if len(rows)!=1 or rows[0].split()[0]!=sha(path):
        raise ValueError("source file identity mismatch: "+str(path))
    return path


def main():
    p=argparse.ArgumentParser();p.add_argument("--output",required=True,type=Path)
    p.add_argument("--versions",required=True,type=Path);args=p.parse_args()
    root=Path(__file__).resolve().parents[1]
    reuse=args.versions/"SIM-REUSE-01_20261119T012026Z_3b8ebc"
    src="source_snapshot/.worktrees/protocol-v3-upgrade/"
    folder=reuse/src
    files={
        "arm":check_archived(reuse,src+"simulation_validation/trajectory_component.py"),
        "gap":check_archived(reuse,src+"simulation_validation/virtual_execution.py"),
        "math":check_archived(reuse,src+"src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/observation_path_guard.py"),
        "bounded_arm":check_archived(reuse,src+"src/real-arm/alicia_d_moveit/config/joint_limits.yaml"),
        "04A":check_archived(args.versions/"SIM-VT-ROBUST-04A_20261123T070016Z_173aff","experiment_manifest.json"),
        "B":check_archived(args.versions/"SIM-VT-ROBUST-02_20261123T031125Z_069836","candidate_paths/B/trajectory.npz")}
    sys.path[:0]=[str(root/"source"),str(folder),str(folder/"src/alicia_flexible_grasp_supervisor/src"),
                  "/opt/ros/noetic/lib/python3/dist-packages"]
    from stop_owner import Clock,EightAxisOwner
    from stop_owner_adapter import ReferenceSchedule,from_original_spline_and_gap
    from simulation_validation import trajectory_component as tc
    from alicia_flexible_grasp.robot import observation_path_guard as guard
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    import genpy
    import yaml
    assert Path(tc.__file__).resolve()==files["arm"].resolve()
    assert Path(guard.__file__).resolve()==files["math"].resolve()
    ids04=json.loads(files["04A"].read_text())
    schedule=ReferenceSchedule.from_frozen_path(files["B"],ids04["trajectory_sha256"])
    assert len(schedule)==37617
    bench=root/"models/stop_bench"
    timeline=[]
    def exercise(schedule,ids,count):
        def ck(i):return Clock(i,i*2000000,time.monotonic_ns())
        owner=EightAxisOwner(ids,schedule,ck(0),policy=None,
            authorization=dict(scope="software_dry_run",trial_id=ids["trial_id"],path_hash=ids["path_hash"]))
        token=owner.lease()
        for i in range(1,count+1):
            row=owner.advance(token,ck(i),ids)
            assert row["event"]=="advance" and row["q_reference8"]==schedule.at(i)
        req=owner.request_stop("s1","all",ck(count),ids)
        frozen=owner.accept_stop("s1",ck(count),ids)
        old_arm=owner.advance(token,ck(count+1),ids,producer="arm")
        old_hand=owner.advance(token,ck(count+1),ids,producer="finger_curve")
        assert old_arm["event"]==old_hand["event"]=="stale_reference"
        assert all(e["reference_index"]==count and e["q_reference8"]==schedule.at(count) for e in (req,frozen,old_arm,old_hand))
        timeline.extend(owner.events)
        return dict(reference_ticks=count,source_rows=len(schedule),arm_index=count,finger_index=count,
                    freeze=q_list(frozen),old_proposals_rejected=2,last_state=old_hand["state"],
                    physical_observations=0,settlement=None)
    def q_list(evt):return list(evt["q_reference8"])
    ids=dict(model_hash=ids04["model_sha256"],scene_hash=ids04["scene_sha256"],
             path_hash=schedule.path_hash,source_state_hash=ids04["source_state_sha256"],trial_id="frozen-B-reference-rows-read-only")
    # Include the first actual variation in frozen arm references.
    first_change=next(i for i in range(1,len(schedule)) if schedule.at(i)[:6]!=schedule.at(0)[:6])
    a=exercise(schedule,ids,first_change+2)
    a["first_changed_arm_row"]=first_change
    a["source_kind"]="unchanged Method B file, input identity only, carton scene; no plant or path execution"
    # Exercise the actual source spline constructor/velocity proof and same gap evaluator.
    # Start at the source arm reference and use tiny software-only perturbation and gap change.
    base=list(schedule.at(0)[:6]);finish=[v+(1 if i%2==0 else -1)*.00001 for i,v in enumerate(base)]
    duration=.04
    def waypoint(q,t):
        return JointTrajectoryPoint(positions=q,velocities=[0.]*len(q),accelerations=[0.]*len(q),
                                    time_from_start=genpy.Duration.from_sec(t))
    original=RobotTrajectory();original.joint_trajectory.joint_names=list(tc.ARM)
    original.joint_trajectory.points=[waypoint(base,0),waypoint(finish,duration)]
    limits=yaml.safe_load(files["bounded_arm"].read_text())["joint_limits"]
    arm=tc.SourceSpline(original,waypoint(base,0),{k:limits[k]["max_velocity"] for k in tc.ARM})
    gap=guard.segment_coefficients(waypoint([.04],0),waypoint([.03999],duration),duration,1)
    sample=from_original_spline_and_gap(arm,gap,duration,[i*.002 for i in range(21)])
    assert sample.at(2)[:6]!=sample.at(0)[:6] and sample.at(2)[6:]!=sample.at(0)[6:]
    ids=dict(model_hash=sha(bench/"model.xml"),scene_hash=sha(bench/"scene_contract.json"),
             path_hash=sample.path_hash,source_state_hash=hashlib.sha256(json.dumps(sample.at(0)).encode()).hexdigest(),
             trial_id="source-spline-and-gap-software-fixture")
    b=exercise(sample,ids,6)
    b.update(source_kind="software fixture; original SourceSpline and gripper gap evaluator, independent bench identity",
             arm_velocity_check=arm.velocity_audit,scope="software proposal sampling only")
    out=args.output/"owner_audit";out.mkdir(parents=True,exist_ok=True)
    (out/"original_sources.json").write_text(json.dumps(dict(
        checked_files={k:dict(path=str(f),sha256=sha(f)) for k,f in files.items()},
        frozen_path=a,original_arm_finger_providers=b,wall_clock="process.monotonic_ns",
        zero_physics_steps=0,hardware_commands=0,ros_nodes=0,external_control_targets=0),indent=2)+"\n")
    with (out/"source_dryrun.jsonl").open("w") as f:
        for row in timeline:f.write(json.dumps(row)+"\n")
    print("Frozen rows",len(schedule),"first varying row",first_change,"sealed original provider fixture",b["reference_ticks"])


if __name__=="__main__":main()
