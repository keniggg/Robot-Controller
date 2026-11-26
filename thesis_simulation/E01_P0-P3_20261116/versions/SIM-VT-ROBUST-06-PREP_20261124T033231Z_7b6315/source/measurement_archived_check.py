"""Two bounded FK-only checks. Recompute geometry on archived q, never start a worker."""
import csv
import hashlib
import json
import os
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
PRE=ROOT.parent/"SIM-VT-ROBUST-05_20261123T073404Z_744712"
HIST=ROOT.parent/"SIM-VT-M3-INDEP-01_20261122T042025Z_e2d526"
inputs={}

def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()

def verified(root,rel):
    p=root/rel
    idx=dict((n,h) for h,n in (line.split("  ",1) for line in (root/"SHA256SUMS").read_text().splitlines()))
    h=sha(p)
    if idx[rel]!=h: raise ValueError("archive digest mismatch "+rel)
    inputs[str(p)]=h
    return p

def csvrows(p):
    with p.open() as s: return list(csv.DictReader(s))

def ensure_zero(d,ctrl):
    if d.time!=0 or not np.array_equal(ctrl,d.ctrl) or np.any(ctrl): raise ValueError("probe control/time mutation")

def run():
    bench=ROOT/"models/stop_bench/model.xml"
    contract=ROOT/"models/stop_bench/scene_contract.json"
    bc=json.loads(contract.read_bytes())
    assert sha(bench)==bc["model_sha256"]
    for name,h in bc["asset_sha256"].items(): assert sha(bench.parent/"assets"/name)==h
    bmodel=mj.MjModel.from_xml_path(str(bench))
    bdata=mj.MjData(bmodel)
    bctrl=bdata.ctrl.copy()
    box=ModelGeometry(mj,bmodel,sha(bench),sha(contract))
    bdata.qpos[box.qadr]=bc["bench_static_inspection_q8"]
    mj.mj_kinematics(bmodel,bdata)
    bb=box.read(bdata,0)
    ensure_zero(bdata,bctrl)
    xml=verified(HIST,"models/frozen_scene/model.xml")
    for asset in ET.parse(xml).getroot().findall("asset/*"):
        if asset.get("file"):
            rel=("models/frozen_scene/assets/" if asset.tag=="mesh" else "models/frozen_scene/")+asset.get("file")
            verified(HIST,rel)
    hc=verified(HIST,"configs/independent_init_scene.json")
    initial=verified(HIST,"raw/independent_settled/physically_settled_initial_state.json")
    trace=verified(PRE,"raw_index/M3_INDEP.npz")
    raw=verified(PRE,"stop_response/stop_metrics.csv")
    axis=verified(PRE,"stop_response/axis_displacement.csv")
    event=verified(PRE,"stop_response/stop_receipt_timeline.csv")
    t=next(i for i in csvrows(raw) if i["series"]=="M3_INDEP")
    events=[i for i in csvrows(event) if i['series']=='M3_INDEP' and i['label'] in ('T1','T2','T3','T4','T5')]
    assert len(events)==5 and sorted(e['label'] for e in events)==['T1','T2','T3','T4','T5']
    model=mj.MjModel.from_xml_path(str(xml))
    data=mj.MjData(model)
    ctrl=data.ctrl.copy()
    reader=ModelGeometry(mj,model,sha(xml),sha(hc))
    start,cut,end=map(int,[t["T1_step"],t["T4_step"],t["T5_step"]])
    with np.load(trace,allow_pickle=False) as h:
        ids=dict(model_hash=sha(xml),scene_hash=sha(hc),source_state_hash=sha(initial),
                 path_hash=hashlib.sha256(h["ctrl"].astype("<f8").tobytes()).hexdigest(),
                 trial_id=h["trial_id"].item())
        r=Recorder(ids,"M3_INDEP:MuJoCo","M3_INDEP:archived_worker_monotonic",surface=reader.surface,
                   evidence_kind="archived_carton_closure_fk")
        # Load once; npz accesses decompress an array each time.
        names=("q_actual","v_actual","ctrl","v_ref","source_step","sim_time_s","monotonic_ns","reference_index")
        v={k:h[k] for k in names}
        indices=np.where((v["source_step"]>=start)&(v["source_step"]<=end))[0]
        for i in indices:
            step=int(v["source_step"][i])
            data.qpos[reader.qadr]=v["q_actual"][i]
            mj.mj_kinematics(model,data)
            sim=int(round(float(v["sim_time_s"][i])*1e9))
            r.append(step,sim,int(v["monotonic_ns"][i]),int(v["reference_index"][i]),v["ctrl"][i],
                     v["q_actual"][i],v["v_ref"][i],v["v_actual"][i],"archived_worker_closure_only",
                     None,geometry=reader.read(data,step))
    ensure_zero(data,ctrl)
    travel=r.measure_feedback_window(start,cut)
    drift=r.measure_feedback_window(cut,end)
    rows=[i for i in csvrows(axis) if i["series"]=="M3_INDEP"]
    maxima=[float(next(i for i in rows if i["axis"]=="Joint"+str(j))["request_to_T4_max_abs"]) for j in range(1,7)]
    drift_ref=[float(next(i for i in rows if i["axis"]=="Joint"+str(j))["T4_to_T5_max_abs_drift"]) for j in range(1,7)]
    assert np.array_equal(maxima,travel["arm_max_abs_rad"])
    assert np.array_equal(drift_ref,drift["arm_max_abs_rad"])
    out=dict(status="PASS",evidence="Historical carton closure only, post hoc FK. No new stop trial.",
         original_scope=t["scope"],historical_state_count=len(indices),
         pose_step_first=start,pose_step_qualified=cut,pose_step_last=end,
         source_inputs_sha256=inputs,source_ids=ids,source_path_hash_definition="all historical applied reference rows in ordered C <f8 bytes",
         historical_t1_t5=[{k:e[k] for k in ("label","event","source_step","process_monotonic_ns")} for e in events],
         request_to_historical_t4=travel,historical_t4_to_t5=drift,
         maximum_absolute_difference_against_sealed_six_axis_displacement_rad=0.0,
         maximum_absolute_difference_against_sealed_six_axis_drift_rad=0.0,
         historical_surface_vertices=len(reader.surface.vertices),original_vertex_ids=reader.vertex_ids.tolist(),
         bench_model=sha(bench),bench_scene=sha(contract),bench_static_fk=bb,bench_vertices=len(box.surface.vertices),
         bench_vertex_indices=box.vertex_ids.tolist(),runtime=mj.__version__,physics_steps=0,ctrl_writes=0,dispatches=0,
         historical_latch_state="unknown; not used for historical evaluation",simulation_time_advanced_s=0)
    dest=ROOT/"measurement/archive_fk.json"
    if dest.exists():
        assert json.loads(dest.read_bytes())==out, "sealed recomputation mismatch"
    else:
        with dest.open("x") as f:json.dump(out,f,indent=2)
    print("Archived poses",len(indices),"bench vertices",len(box.surface.vertices),
          "max Link8 displacement (m)",travel["link8_surface_max_from_start_m"])


if __name__=="__main__":
    cfg=json.loads(verified(HIST,"configs/observation_vision.json").read_bytes())
    os.environ["MUJOCO_GL"]="disable"
    sys.path[:0]=[cfg["mujoco_path"],cfg["python_user_site"]]
    import numpy as np
    import mujoco as mj
    from measurement import Recorder
    from measurement_geometry import ModelGeometry
    assert mj.__version__=="3.2.3"
    assert all(getattr(mj,"get_mjcb_"+k)() is None for k in ("control","passive","act_dyn","act_gain","act_bias","sensor","contactfilter","time"))
    def deny(*a,**kw): raise RuntimeError("disallowed dynamics call")
    for name in ("mj_step","mj_step1","mj_step2","mj_forward","mj_setState","mj_Euler","mj_RungeKutta","mj_implicit"):
        if hasattr(mj,name): setattr(mj,name,deny)
    run()
