"""Causal replay of sealed held-out estimates and public observations into a shadow adviser."""
import argparse
import hashlib
import json
import math
from pathlib import Path
from collections import Counter
from itertools import islice
import xml.etree.ElementTree as ET

import numpy as np


ESTIMATORS=("R0_quality","M0_prototype","M1_prototype")
CONDS=("nominal","delay30","drop_burst")
CLASSES=("no_contact","left_only_contact","right_only_contact","bilateral_contact")
E03_NAME="SIM-E03-A_20261118T094311Z_fcba0b"
E02B_NAME="SIM-E02-B_20261118T082354Z_1ba6ab"
E01_NAME="SIM-E01-01_20261118T043732Z_87707d"
E03_DIR=Path("datasets/derived")
E02B_DIR=Path("datasets/SIM_E02_B/sensor_observation/nominal")
TARGET=Path("datasets/SIM_E04_A/replay")
RESULT=Path("results/SIM_E04_A")
PROTOCOL=Path("configs/control_decision_protocol.json")
SOURCE_MAP=Path("audit/p0_replay_source_manifest.json")
BOARD=Path("audit/replay_repeat_validation.json")
MODE="SHADOW_EVALUATE"
TOL=1e-8

E03_ESTIMATE=(
    "raw_state","raw_state_scope","contact_state","contact_state_id","scores","score_calibrated",
    "decision_valid","reject_reason","left_input_valid","right_input_valid","input_age_s",
    "decision_time_s","model_version","config_version","slip","stability",
)
CONTACT_PACKET=(
    "contact_state","scores","score_calibrated","decision_valid","reject_reason",
    "left_input_valid","right_input_valid","input_age_s",
)
PUBLIC_ROBOT=("robot_joint_state","robot_ee_pose","gripper_opening","gripper_command")
PUBLIC_VISUAL=(
    "rgb","depth","support","yolo_mask","camera_intrinsics","rgbd_available","image_age_s",
    "yolo_status","predicted_bbox","confidence","target_available","track_status","tracking_age_s",
    "tracking_confidence","depth_valid_ratio","surface_centroid_m",
)
SLOT_KEYS=(
    "slot","run_id","trial_id","frame_id","physics_step","timestamp_sim","regular_sample",
    "visual_source_step","visual_delivery_step",
)
CLOCK_KEYS=(
    "source_time_s","delivery_time_s","source_tick","source_step","delivery_step","decision_step",
    "decision_time_s","robot_source_time_s",
)


def require(ok,message):
    if not ok:
        raise RuntimeError(message)


def finite(v):
    return type(v) in (int,float) and math.isfinite(v)


def scalar_or_none(value):
    return float(value) if math.isfinite(value) else None


def exact(v, keys, what):
    require(type(v) is dict and set(v)==set(keys),"Invalid or forbidden fields at "+what)


def sha(path):
    h=hashlib.sha256()
    with path.open("rb") as f:
        for b in iter(lambda:f.read(1024*1024),b""):
            h.update(b)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write(path,data):
    path.parent.mkdir(exist_ok=True,parents=True)
    with path.open("x",encoding="utf-8") as f:
        json.dump(data,f,ensure_ascii=False,allow_nan=False,indent=2)
        f.write("\n")


def lines(path):
    with path.open(encoding="utf-8") as f:
        for line in f:
            require(bool(line.strip()),"Unexpected gap in frozen JSONL "+str(path))
            yield json.loads(line)


def expect_resume(root):
    require(root.name.startswith("SIM-E04-A_"),"Expected distinct research version")
    require(root.parent.name=="versions","Version is outside research family")


class FrozenSources:
    def __init__(self,versions):
        self.roots={name:versions/name for name in (E03_NAME,E02B_NAME,E01_NAME)}
        self.hashes={}
        self.files={}
        for name,root in self.roots.items():
            manifest=root/"SHA256SUMS"
            self.hashes[name]={path:h for h,path in [
                x.split("  ",1) for x in manifest.read_text(encoding="utf-8").splitlines() if x.strip()]}
            self.files[str(manifest)]=dict(path=str(manifest),sha256=sha(manifest),source_release=name,role="sealed inventory")

    def file(self,name,relative,role,needed_digest=None):
        base=self.roots[name]
        path=(base/relative).resolve(strict=True)
        require(base in path.parents,"Unsafe relative source path")
        expected=self.hashes[name].get(str(path.relative_to(base)))
        require(expected is not None and (needed_digest is None or expected==needed_digest),"Digest absent or mismatched: "+str(path))
        old=self.files.get(str(path))
        if old is None:
            require(sha(path)==expected,"Frozen source hash mismatch: "+str(path))
            self.files[str(path)]=dict(path=str(path),sha256=expected,source_release=name,role=role)
        require(self.files[str(path)]["sha256"]==expected,"Digest mismatch")
        return path


def model_limits(model_path,config):
    root=ET.parse(model_path).getroot()
    named={el.attrib["name"]:[float(x) for x in el.attrib["range"].split()]
           for el in root.findall(".//worldbody//joint")
           if "name" in el.attrib and "range" in el.attrib}
    names=tuple("Joint"+str(x) for x in range(1,7))+("left_finger","right_finger")
    limits={key:named[key] for key in names}
    require(all(len(v)==2 and v[0]<v[1] for v in limits.values()),"Malformed frozen kinematic bounds")
    actuator={}
    for node in root.findall("./actuator/position"):
        j=node.attrib["joint"]
        if j in ("left_finger","right_finger"):
            require(node.attrib["ctrllimited"]=="true","Frozen finger actuator is not bounded")
            actuator[j]=[float(v) for v in node.attrib["ctrlrange"].split()]
    require(len(actuator)==2,"Unresolved finger actuator bounds")
    guard=config["engineering_guards"]
    return dict(joint_numeric_bounds=limits,finger_actuator_command_bounds_m=actuator,
        joint_limit_numeric_tolerance=guard["joint_limit_numeric_tolerance"],
        recorded_opening_upper_bound_m=guard["opening_max_m"],
        role="frozen numeric limits only; no archived simulation guard result is interpreted as online motion authority")


def hash_audit(root):
    f=FrozenSources(root.parent)
    e03=lambda rel,role: f.file(E03_NAME,rel,role)
    e02=lambda rel,role: f.file(E02B_NAME,rel,role)
    for part in ("sim_e03a_experiment_manifest.json","results/acceptance.json","audit/model_causality.json",
                 "audit/training_receipt_validation.json","audit/p0_p1_data_audit.json","audit/p0_source_manifest.json",
                 "audit/design_freeze.json","results/event_results.csv","results/reject_intervals.csv",
                 "results/evaluation_summary.json","scripts/prepare_e03a_data.py","scripts/train_replay.py",
                 "configs/feature_schema.json","configs/label_schema.json",
                 "reports/SIM-E03-A_因果接触状态估计原型验收报告.md",
                 "reports/SIM-E03-A_误判与事件延迟分析.md"):
        e03(part,"E03A acceptance, estimator loader or post-hoc audit reference")
    for part in ("sim_e02b_experiment_manifest.json","scripts/multimodal_b.py",
                 "results/SIM_E02_B/vision/vision_overview.json","results/SIM_E02_B/multimodal_validation.json"):
        e02(part,"E02B white-list and archived observation provenance")
    split=read(e03("configs/split_manifest.json","complete held-out source group split"))
    pred=read(e03("results/prediction_manifest.json","archived estimator prediction receipt"))
    training=read(e03("results/training_manifest.json","read-only checkpoint receipt"))
    training_proto=read(e03("configs/training_protocol.json","sealed estimator timing and contact quality"))
    require(pred["class_order"]==list(CLASSES) and not pred["score_calibrated"] and
            pred["decisions"]==21000,"Unexpected archived estimator scope")
    require(read(e03("results/acceptance.json","prior acceptance"))["status"]=="PASS" and
            read(e03("audit/model_causality.json","prior prefix and reset verification"))["status"]=="PASS",
            "Prior estimator validation incomplete")
    checks={}
    for fold in training["folds"]:
        k=fold["fold_id"]
        checks[k]={}
        model_files=fold["model_artifacts"]
        for name in ("R0.json","M0_prototype.pt","M1_prototype.pt","normalization.json","selection.json"):
            p=f.file(E03_NAME,Path("models")/k/name,"targeted checkpoint source; never loaded for replay",model_files.get(name))
            checks[k][name]=dict(path=str(p),sha256=sha(p))
    model=f.file(E01_NAME,"models/SIM_E01/carton_nominal/model.xml","frozen robot mechanical numeric limits")
    physical=f.file(E01_NAME,"models/SIM_E01/carton_nominal/physics_config.json","frozen numeric guard tolerances only")
    historical_limits=model_limits(model,read(physical))
    run_model=e02("models/SIM_E02_B/carton_proxy/model.xml","formal trial fixture numerical joint and command limits")
    run_physics=e02("models/SIM_E02_B/carton_proxy/physics_config.json","formal trial numeric tolerances, no permission state")
    limits=model_limits(run_model,read(run_physics))
    require(limits==historical_limits,"Frozen numeric mechanical constraints differ between E01 and E02B")
    target_map={}
    for fold in split["folds"]:
        role=[set(fold[r]) for r in ("train","validation","test")]
        require(not any(x&y for j,x in enumerate(role) for y in role[j+1:]),"Original split intersects")
        for trial in fold["test"]:
            require(trial not in target_map,"Duplicate outer held-out group")
            target_map[trial]=fold["fold_id"]
    require(len(target_map)==len(set(split["trial_to_source_group"].values()))==11,"Unexpected source-group ownership")
    trial_roots={}
    for trial in sorted(target_map):
        base=E02B_DIR/trial
        oracle=e02(base/"camera_model_input.jsonl","strict public robot and archived visual observations")
        slot=e02(base/"regular_slot_index.jsonl","regular frame identity and simulation recording clock")
        trial_roots[trial]=dict(camera_model_input=str(oracle),regular_slot_index=str(slot),
                               source_group_id=split["trial_to_source_group"][trial],fold_id=target_map[trial])
    streams=[]
    for item in pred["predictions"]:
        trial,condition,fold=(item[k] for k in ("trial_id","condition","fold_id"))
        require(trial in target_map and target_map[trial]==fold and condition in CONDS and
                item["source_group_id"]==split["trial_to_source_group"][trial],"Out-of-role prediction path")
        expected=Path("predictions")/fold/condition/(trial+".jsonl")
        require(str(expected)==item["path"],"Incorrect prediction provenance path")
        estimate=f.file(E03_NAME,expected,"held-out immutable estimator output",item["sha256"])
        audit=f.file(E03_NAME,E03_DIR/"audit"/condition/(trial+".npz"),"tactile delivery clock and public observation clock",
                     item["decision_clock_sha256"])
        obs=f.file(E03_NAME,E03_DIR/"observations"/condition/(trial+".npz"),"white-listed tactile quality checks",
                    item["observation_sha256"])
        streams.append(dict(fold_id=fold,condition=condition,trial_id=trial,source_group_id=item["source_group_id"],
            rows=item["rows"],prediction_path=str(estimate),prediction_sha256=item["sha256"],
            clock_path=str(audit),clock_sha256=item["decision_clock_sha256"],observation_path=str(obs),
            observation_sha256=item["observation_sha256"]))
    require(len(streams)==33 and len({(r["trial_id"],r["condition"]) for r in streams})==33 and
            sum(r["rows"] for r in streams)==21000,"Unexpected replay set")
    tissue=dict(schema_version=1,status="VERIFIED_TARGETED_READ_ONLY",trial_count=11,streams=streams,
        trials=trial_roots,input_sources=f.files,limits=limits,checkpoints=checks,estimator_config_tag=sha(
        f.roots[E03_NAME]/"configs/training_protocol.json")[:16],
        source_scope=dict(ground_truth_or_labels_opened_by_replay=False,checkpoints_deserialized=False,
            source_estimator_ages_are_frozen=True,retrain=False,estimator_inference_executed=False,
            archived_visual_online_delivery_verified=False,plan_pose_or_clearance_record_available=False,
            visual_source_scope="archive audit and no current target-motion authority",
            robot_source_scope="as-of public simulated capture clock, numeric state and bounds only"),
        tactile_age_upper_s=training_proto["quality"]["tactile_max_age_s"])
    write(root/SOURCE_MAP,tissue)
    return tissue


def current_source_audit(root):
    r=read(root/SOURCE_MAP)
    require(r["status"]=="VERIFIED_TARGETED_READ_ONLY" and r["trial_count"]==11,"Missing source readiness")
    for path,meta in r["input_sources"].items():
        p=Path(path)
        require(str(p)==meta["path"] and p.is_file() and sha(p)==meta["sha256"],"Predecessor source changed: "+path)
    return r


def values(d,keys,scope):
    exact(d,keys,scope)
    return [d[k] for k in keys]


def bounds(v,lim,tol):
    return lim[0]-tol<=v<=lim[1]+tol


def public_frames(trial,entry,limits):
    slots=list(lines(Path(entry["regular_slot_index"])))
    frames=list(lines(Path(entry["camera_model_input"])))
    require(len(slots)==len(frames)>0,"Wrong public timeline")
    out=[]
    prior_t=-1.
    prior_step=-1
    joints=limits["joint_numeric_bounds"]
    allowed=limits["finger_actuator_command_bounds_m"]
    tol=limits["joint_limit_numeric_tolerance"]
    for i,(slot,frame) in enumerate(zip(slots,frames)):
        values(slot,SLOT_KEYS,"E02B regular public clock")
        exact(frame,("slot","robot_state","sensor_observation"),"E02B public slot")
        step,t=slot["physics_step"],slot["timestamp_sim"]
        require(slot["slot"]==frame["slot"]==i and slot["trial_id"]==trial and slot["regular_sample"] is True and
                type(step) is int and step>prior_step and finite(t) and t>prior_t and
                abs(t-step*.002)<TOL,"Invalid E02B public timing")
        require(slot["visual_source_step"]==slot["visual_delivery_step"]==step,"Unexpected archived nominal visual clock")
        if not i:
            require(step==0 and t==0,"Missing public initial frame")
        prior_t=t
        prior_step=step
        rob=frame["robot_state"]
        exact(rob,PUBLIC_ROBOT,"E02B public robot frame")
        exact(rob["robot_joint_state"],joints,"E02B joint feedback")
        exact(rob["robot_ee_pose"],("position_m","quaternion_wxyz","frame"),"E02B public pose (unused)")
        pos=rob["robot_joint_state"]
        opening=rob["gripper_opening"]
        cmd=rob["gripper_command"]
        require(all(finite(v) for v in pos.values()) and finite(opening) and type(cmd) is list and len(cmd)==2 and
                all(finite(x) for x in cmd),"Invalid recorded public feedback")
        require(abs(opening-(pos["right_finger"]-pos["left_finger"]))<TOL,"Public opening disagrees with joint state")
        cmd_ok=all(bounds(x,allowed[n],tol) for x,n in zip(cmd,("left_finger","right_finger")))
        joint_ok=all(bounds(pos[k],v,tol) for k,v in joints.items())
        robot=dict(valid=bool(cmd_ok),joint_limits_ok=bool(joint_ok),opening_m=opening,commanded_gap_m=cmd[1]-cmd[0],
                   source_time_s=t,delivery_time_s=t)
        sensors=frame["sensor_observation"]
        exact(sensors,("visual_observation","tactile_observation"),"public observations")
        visual=sensors["visual_observation"]
        exact(visual,PUBLIC_VISUAL,"archived visual observation")
        require(type(visual["rgbd_available"]) is bool and type(visual["target_available"]) is bool and
                visual["yolo_status"] in ("detected","no_detection","not_scheduled","inference_error","image_unavailable") and
                visual["track_status"] in ("observed","coasting","lost","unavailable"),"Unresolved archival visual status")
        record=dict(source_time_s=t,slot=i,frame_id=slot["frame_id"],visual_source_step=slot["visual_source_step"],
                    archival_available=visual["rgbd_available"],recorded_target_available=visual["target_available"],
                    yolo_status=visual["yolo_status"],track_status=visual["track_status"],
                    tracking_age_s=visual["tracking_age_s"],depth_valid_ratio=visual["depth_valid_ratio"],
                    online_delivery_verified=False,target_motion_grade_localization_available=False)
        out.append((step,t,robot,record))
    return out


def arrays(path,keys):
    with np.load(path,allow_pickle=False) as z:
        require(set(z.files)==set(keys),"Wrong array boundary: "+str(path))
        return {k:z[k] for k in keys}


def estimate_for_packet(value,estimator,fold,tactile,t,age,config_tag,checkpoint):
    exact(value,E03_ESTIMATE,"archived "+estimator)
    stance=value["contact_state"]
    valid=value["decision_valid"]
    require(type(valid) is bool and type(value["left_input_valid"]) is bool and
            type(value["right_input_valid"]) is bool and not value["score_calibrated"] and
            finite(value["decision_time_s"]) and abs(value["decision_time_s"]-t)<TOL,"Unexpected estimator decision data")
    require(value["left_input_valid"]==bool(tactile[2]) and value["right_input_valid"]==bool(tactile[3]),
            "Estimator validity disagrees with frozen acquisition")
    require(value["slip"]==value["stability"]=={"value":None,"valid":False},"Unverified auxiliary state")
    require(value["config_version"]==config_tag and value["model_version"]==
            f"{fold}/{estimator}/{checkpoint[:16]}","Incorrect checkpoint/model stamp")
    if valid:
        require(stance in CLASSES and value["contact_state_id"]==CLASSES.index(stance) and
                value["reject_reason"] is None and tactile[2]==tactile[3]==1.,"Inconsistent valid state")
    else:
        require(stance is None and value["contact_state_id"] is None and value["reject_reason"] in
                ("missing_tactile","expired_tactile"),"Invalid estimator exposes state or unknown reason")
    model_age=value["input_age_s"]
    if age is None:
        require(model_age is None,"Estimator age lacks acquisition source")
    else:
        require(finite(model_age) and abs(age-model_age)<TOL,"Estimator age disagrees with true acquisition clock")
    return {k:value[k] for k in CONTACT_PACKET}


def counter_add(totals,row):
    for name,methods in row["methods"].items():
        adv=methods["advisory"]
        totals[name][str(adv["proposed_action"])]+=1


def one_stream(entry,source,config,cfgsha,camera,prefix=None):
    from shadow_controller import ShadowController
    models={estimator:ShadowController(config,cfgsha) for estimator in ESTIMATORS}
    f=arrays(Path(entry["clock_path"]),CLOCK_KEYS)
    x=arrays(Path(entry["observation_path"]),("X",))["X"]
    pred=list(lines(Path(entry["prediction_path"])))
    n=entry["rows"]
    require(len(pred)==len(x)==n and x.shape==(n,7) and np.all(np.isfinite(x)) and
            all(v.shape==(n,) for v in f.values()),"Frozen sequence shape mismatch")
    if prefix is not None:
        require(1<=prefix<=n,"Unsupported replay prefix")
        f={key:v[:prefix] for key,v in f.items()}
        x=x[:prefix]
        pred=pred[:prefix]
        n=prefix
        camera=[c for c in camera if c[0]<=f["decision_step"][-1]]
    times=f["decision_time_s"]
    steps=f["decision_step"]
    require(np.array_equal(steps,np.arange(n)*5) and np.allclose(times,steps*.002,rtol=0,atol=TOL),
            "Unexpected 100 Hz decision index")
    require(np.all(np.isin(x[:,2:6],(0,1))) and np.all(x[:,2]==x[:,3]) and np.all(x[:,5]<=x[:,4]),
            "Bad masks in sealed observation")
    require(np.all((x[:,2]==1)==(x[:,4]==0)) and np.all((x[:,0]>=0)&(x[:,1]>=0)&(x[:,0]<1)&(x[:,1]<1)),
            "Inconsistent packet/mask observations")
    cam_idx=0
    nil_vision=dict(observation_valid=False,target_localization_valid=False,source_time_s=None,delivery_time_s=None)
    trial,fold=entry["trial_id"],entry["fold_id"]
    stamps=source["checkpoints"][fold]
    for i,p in enumerate(pred):
        exact(p,("decision_time_s","methods"),"archived estimator row")
        t,step=float(times[i]),int(steps[i])
        require(abs(p["decision_time_s"]-t)<TOL and set(ESTIMATORS).issubset(p["methods"]),"Estimator time or method mismatch")
        st,dt=map(scalar_or_none,(f["source_time_s"][i],f["delivery_time_s"][i]))
        source_step,delivery_step,source_tick=map(int,(f["source_step"][i],f["delivery_step"][i],f["source_tick"][i]))
        row=x[i]
        age=None if st is None else t-st
        if st is None:
            require(dt is None and source_step==delivery_step==source_tick==-1 and row[4]==1 and row[2]==0,"Missing-clock mask mismatch")
        else:
            require(dt is not None and st<=dt<=t+TOL and source_step<=delivery_step<=step and
                    source_tick*5==source_step and abs(st-source_step*.002)<TOL and abs(dt-delivery_step*.002)<TOL,
                    "Future, mismatched or reversed tactile packet clock")
            require((row[5]==1)==(age>source["tactile_age_upper_s"]+TOL) and abs(row[6]-age)<TOL,
                    "Frozen age and expiry disagree")
        while cam_idx+1<len(camera) and camera[cam_idx+1][0]<=step:
            cam_idx+=1
        robot_frame,robot_time,robot,vis=camera[cam_idx]
        require(robot_frame<=step and robot_time<=t+TOL and
                abs(robot_time-f["robot_source_time_s"][i])<TOL and
                (cam_idx+1==len(camera) or camera[cam_idx+1][0]>step),"Causal as-of public robot projection disagrees with original")
        methods={}
        for estimator in ESTIMATORS:
            checkpoint=stamps["R0.json" if estimator=="R0_quality" else estimator+".pt"]["sha256"]
            estimate=p["methods"][estimator]
            selected=estimate_for_packet(estimate,estimator,fold,row,t,age,source["estimator_config_tag"],checkpoint)
            contact=dict(**selected,source_time_s=st,delivery_time_s=dt)
            packet=dict(timestamp_sim=t,source_group_id=entry["source_group_id"],estimator_id=estimator,
                       controller_mode=MODE,contact=contact,visual=nil_vision,robot=robot,planning=None)
            action=models[estimator].step(packet)
            require(action["motion_permitted"] is False and action["slip_state_valid"] is False and
                    action["stability_state_valid"] is False,"Shadow replay unexpectedly permitted action execution")
            methods[estimator]={"estimate":estimate,"advisory":action}
        clock=dict(source_time_s=st,delivery_time_s=dt,source_step=source_step if st is not None else None,
                   delivery_step=delivery_step if st is not None else None,source_tick=source_tick if st is not None else None)
        yield dict(timestamp_sim=t,decision_step=step,
                   fold_id=fold,condition=entry["condition"],trial_id=trial,source_group_id=entry["source_group_id"],
                   contact_clock=clock,robot_observation=robot,archived_visual=vis,methods=methods)


def csv_safe_line(r):
    return (json.dumps(r,ensure_ascii=False,allow_nan=False,separators=(",",":"),sort_keys=True)+"\n").encode("utf-8")


def replay(root):
    source=current_source_audit(root)
    config_path=root/PROTOCOL
    config=read(config_path)
    cfgsha=sha(config_path)
    freeze=read(root/"audit/design_freeze.json")
    own=str(Path(__file__).resolve().relative_to(root))
    for rel in (str(PROTOCOL),str(SOURCE_MAP),"scripts/shadow_controller.py",own):
        require(freeze["files"].get(rel)==sha(root/rel),"Modified or unfrozen replay dependency "+rel)
    require(not (root/TARGET).exists(),"Replay directory exists already")
    frames={trial:public_frames(trial,v,source["limits"]) for trial,v in source["trials"].items()}
    entries=[]
    comparisons=[]
    actions={name:Counter() for name in ESTIMATORS}
    target_observation_counts=sum(v[3]["recorded_target_available"] for w in frames.values() for v in w)
    identical=0
    for entry in source["streams"]:
        trial,condition,fold=(entry[a] for a in ("trial_id","condition","fold_id"))
        rel=TARGET/fold/condition/(trial+".jsonl")
        path=root/rel
        path.parent.mkdir(parents=True,exist_ok=True)
        for_repeat=frames[trial]
        last=-1
        count=0
        with path.open("xb") as stream:
            for row in one_stream(entry,source,config,cfgsha,for_repeat):
                stream.write(csv_safe_line(row))
                require(row["timestamp_sim"]>last,"Clock is not monotonic")
                last=row["timestamp_sim"]
                count+=1
                counter_add(actions,row)
        expected=sha(path)
        h=hashlib.sha256()
        for row in one_stream(entry,source,config,cfgsha,for_repeat):
            h.update(csv_safe_line(row))
        require(h.hexdigest()==expected and entry["rows"]==count,"Byte-exact replay repeat differs")
        for cut in sorted({1,count//2,count-1}):
            if cut<1:
                continue
            # A fresh controller receives only truncated estimator, clock and public frame streams.
            with path.open("rb") as old:
                for got,want in zip(one_stream(entry,source,config,cfgsha,for_repeat,prefix=cut),islice(old,cut)):
                    require(csv_safe_line(got)==want,"Restored controller prefix differs")
            identical+=1
        comparisons.append(dict(path=str(rel),sha256=expected,verified_second_pass_sha256=h.hexdigest(),rows=count))
        entries.append(dict(path=str(rel),sha256=expected,rows=count,fold_id=fold,condition=condition,
                      trial_id=trial,source_group_id=entry["source_group_id"],source_prediction_path=entry["prediction_path"],
                      source_prediction_sha256=entry["prediction_sha256"]))
    r=dict(status="PASS",full_byte_identical_streams=len(comparisons),prefix_checks=identical,
           policies_reinitialized_for_each_trial_and_estimator=True,stream_comparisons=comparisons,
           artifact_contract="absolute source/delivery stamps are audit metadata; controller receives separately checked packet")
    write(root/BOARD,r)
    write(root/RESULT/"replay_manifest.json",dict(status="REPLAYED",schema_version=1,
          condition_names=list(CONDS),estimator_ids=list(ESTIMATORS),decisions=21000,method_decisions=63000,
          estimator_inference_executed=False,training_executed=False,closed_loop_executed=False,
          current_target_pose_or_valid_motion_clearance_available=False,
          current_motion_permits=0,online_vision_available=0,archive_native_target_detected_camera_frames=target_observation_counts,
          action_counts={k:dict(v) for k,v in actions.items()},controller_mode=MODE,
          same_protocol_for_all_estimates=True,config_sha256=cfgsha,
          source_map_sha256=sha(root/SOURCE_MAP),repeat_validation_sha256=sha(root/BOARD),outputs=entries))
    print(f"REPLAYED 33 frozen streams, 21000 decision clocks, 63000 method decisions and {identical} prefix checks.",flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--mode",choices=("audit","replay"),required=True)
    args=p.parse_args()
    root=args.root.resolve(strict=True)
    expect_resume(root)
    if args.mode=="audit":
        x=hash_audit(root)
        print(f"P0 verified {len(x['input_sources'])} targeted sources, 11 groups and 33 held-out streams.",flush=True)
    else:
        replay(root)


if __name__=="__main__":
    main()
