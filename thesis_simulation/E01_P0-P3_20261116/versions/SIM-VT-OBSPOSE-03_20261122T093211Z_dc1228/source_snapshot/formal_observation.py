"""One synchronous, observation-only detector/estimator in the original isolated worker."""
from collections import deque
import hashlib
import importlib
import importlib.util
import json
import os
from pathlib import Path
import sys
import time
import types

PARENT="SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877"
BATCH="SIM-VT-OBSPOSE-01_20261122T082246Z_bcd240"
DIAG="SIM-VT-DETECTOR-DIAG-01_20261122T073507Z_f57910"

def check(ok,message):
    if not ok: raise RuntimeError(message)

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def write(p,value):
    with p.open("x",encoding="utf8") as f:
        json.dump(value,f,indent=2,ensure_ascii=False,allow_nan=False)
        f.write("\n")

def pinned(path,expected):
    check(sha(path)==expected,"frozen reference changed "+str(path))
    return path

def load_script(name,p):
    spec=importlib.util.spec_from_file_location(name,str(p))
    mod=importlib.util.module_from_spec(spec);sys.modules[name]=mod
    spec.loader.exec_module(mod)
    return mod

class FormalObservation:
    def __init__(self,parent_version_path,worker_output,run_id):
        self.run_id=str(run_id)
        parent=Path(parent_version_path).resolve(strict=True)
        check(parent.name==PARENT and os.environ.get("INTEGRATED_SANDBOX")=="1","formal model owner")
        output=Path(worker_output).resolve()
        sandbox=Path(os.environ["SIMULATION_VALIDATION_OUTPUT"]).resolve(strict=True)
        check(output==sandbox or sandbox in output.parents,"formal prediction output outside isolation")
        self.out=output/"predictions"
        self.out.mkdir()
        self.rows=[];self.seen=set();self.calls=[];self.bus=deque();self.closed=False
        self.journal=(self.out/"calls.jsonl").open("x",encoding="utf-8")
        old=parent.parent/BATCH/"source_snapshot/detector_formal_batch.py"
        self.batch=load_script("obspose03_batch",pinned(old,"9b99e8b09111687aeaac9108e2df97c61395bbde01fc76fd9a9c9b1b13bd7c9c"))
        diag=parent.parent/DIAG/"source_snapshot"
        pinned(diag/"detector_frozen_roi_trace.py","61c5a66b3b20f78130327bac55e1b4318db7ddb047190c3f3d9a710851a0ee86")
        sys.path.insert(0,str(diag))
        self.api=load_script("obspose03_raw_hooks",pinned(diag/"detector_diagnostic.py","6165a12b2094aee22ba95c758ba291286aad1d318f2d7dfffe3f55c895982fc9"))
        source=parent/"source/worktree/simulation_validation"
        pinned(source/"m3_online_vision.py","c60343efafd22f7931c353cc86ff555b35022f57abffdd2bb303143640b3a6e0")
        pinned(source/"observation_pilot_vision.py","3bc5ac63bd9e6efd63e06430d986abd2e1c6a0b7ca168006a4a15bd43b7d3ad5")
        package=types.ModuleType("obspose03_vision_parent");package.__path__=[str(source)]
        sys.modules[package.__name__]=package
        self.vision=importlib.import_module(package.__name__+".observation_pilot_vision")
        cfg=self.vision.prepare_vision_runtime(pinned(parent/"configs/observation_vision.json","0fd4d5cb46756887a16a7221d19d90e9ed8b0538e4b58c72ec56c270bea120dd"))
        self.vision.use_local_caches(Path(os.environ["OBS_VISION_CACHE_ROOT"]).parent if os.environ.get("OBS_VISION_CACHE_ROOT") else self.out)
        self.c=self.vision.InferenceConsumer(cfg,parent,parent,cfg["m3_online_dependencies"])
        self.tracer=self.api.trace_type()
        from ultralytics.nn.tasks import BaseModel
        from unittest.mock import patch
        self.forwards=[]
        original=BaseModel.forward
        def measured(*args,**kwargs):
            t=time.monotonic_ns()
            try: return original(*args,**kwargs)
            finally:self.forwards.append((t,time.monotonic_ns()))
        self.tap=patch.object(BaseModel,"forward",measured)
        self.tap.start()
        try:
            w=self.batch.historical_warmup(parent)
            self.log(dict(kind="archived_warmup_start",frame_id=411,at_ns=time.monotonic_ns()))
            warm=self.batch.one_call(self.c,self.api,self.tracer,w,self.out,"warmup_f411")
            write(self.out/"warmup.json",dict(phase="archived f411 excluded from formal exposures",result=warm,model_load_ns=self.c.model_load_ns,
                dependency_import_ns=self.c.detector_dependency_import_ns,provenance=self.c.detector.provenance,model_forward_count=len(self.forwards)))
            self.warm_forward_count=len(self.forwards)
            # Warm-up does not pass the packet to the tracker/appearance models.
            check(self.c.m3.anchor is None and self.c.tracker.last_detector is None,"warm-up may not seed the formal run")
            self.log(dict(kind="archived_warmup_end",model_forwards=len(self.forwards),at_ns=time.monotonic_ns()))
        except BaseException:
            self.tap.stop();self.journal.close()
            raise

    def log(self,row):
        self.journal.write(json.dumps(row,ensure_ascii=False,allow_nan=False)+"\n")
        self.journal.flush()

    def receive(self,frame_row,vision_dir):
        f=dict(frame_row)
        fid=f["frame_id"];ordinal=len(self.calls);name=f"exposure_{ordinal:02d}"
        check(not self.closed and f["run_id"]==self.run_id and f["frame_uid"] not in self.seen and ordinal<10,"duplicate/formal identity")
        check(f["pose"]==("A" if ordinal<5 else "B"),"frozen per-pose exposure schedule")
        check(f["regular_sample"] and f["formal_run_exposure"] and f["rgbd_persisted_ns"]>=f["capture_complete_ns"]>=f["capture_started_ns"],"formal raw exposure")
        if ordinal==0:self.c.reset_sequence(fid)
        check(fid==self.c.last_received_frame+1,"nonconsecutive native frame ID")
        self.seen.add(f["frame_uid"]);self.calls.append(fid)
        fr=dict(f);base=Path(vision_dir).resolve()
        for k in ("rgb","depth","support"):
            p=(base/f[k+"_path"]).resolve(strict=True)
            check(base in p.parents and sha(p)==f[k+"_sha256"],"raw frame integrity "+k)
            fr[k+"_resolved"]=p
        self.log(dict(kind="formal_exposure_call",ordinal=ordinal,frame_uid=f["frame_uid"],source_step=f["source_step"],at_ns=time.monotonic_ns()))
        before=len(self.forwards)
        rec=self.batch.one_call(self.c,self.api,self.tracer,fr,self.out,name)
        check(len(self.forwards)-before==1 and not rec["timing"]["internal_warmup_calls"],"expected one warmed formal forward")
        t=rec["timing"]
        trace=json.loads((self.out/(name+"_trace.json")).read_bytes())
        det=trace["native_receiver"]
        frame={k:f[k] for k in ("run_id","frame_id","regular_sample","source_step","source_time_s","camera_id","camera_numeric_id","camera_intrinsics","camera_pose")}
        frame.update(delivery_step=f["source_step"],delivery_time_s=f["source_time_s"],detection_scheduled=True,
                     accepted_detector_anchor=rec["legal_anchor"],prediction_valid=rec["legal_anchor"])
        np=self.c.np
        rgb=self.c.cv2.imread(str(fr["rgb_resolved"]),self.c.cv2.IMREAD_COLOR)
        depth=np.load(fr["depth_resolved"],allow_pickle=False);sup=np.load(fr["support_resolved"],allow_pickle=False)
        mask=np.load(self.out/rec["mask_file"],allow_pickle=False) if rec["legal_anchor"] else None
        packet=dict(frame=frame,prediction_status=rec["status"] if "status" in rec else det["status"],rgb_bgr=rgb,depth_m=depth,depth_support=sup,accepted_detector_mask=mask)
        published=time.monotonic_ns();self.bus.append(packet)
        packet=self.bus.popleft();received=time.monotonic_ns()
        used=time.monotonic_ns();outputs=self.c.consume(packet);completed=time.monotonic_ns()
        check(f["rgbd_persisted_ns"]<=t["call_start_monotonic_ns"]<=t["call_end_monotonic_ns"]<=published<=received<=used<=completed,"noncausal clock")
        records={}
        for method,(verdict,m3,rejected,outside,m0,layers) in outputs.items():
            rasters={k:v for k,v in dict(M0=m0,M3=m3,rejected=rejected,outside=outside,**layers).items() if v is not None}
            masks_path=self.out/(name+"_"+method+"_layers.npz")
            np.savez_compressed(masks_path,**rasters)
            records[method]=dict(verdict=verdict,mask_file=masks_path.name,mask_file_sha256=sha(masks_path),
                M0_pixels=int(m0.sum()) if m0 is not None else 0,M3_pixels=int(m3.sum()) if m3 is not None else 0,
                M0_Q1=verdict["m0_shadow"]["q1_state"],M0_Q2=verdict["m0_shadow"]["q2_state"],
                M3_Q1=verdict["q1_state"],M3_Q2=verdict["q2_state"],available=verdict["available_for_use"],new_anchor=rec["legal_anchor"])
        row=dict(**rec,run_id=self.run_id,frame_uid=f["frame_uid"],pose=f["pose"],ordinal=ordinal,status=det["status"],
            rgb_path=f["rgb_path"],depth_path=f["depth_path"],depth_sha256=f["depth_sha256"],tracker=records,tracker_clocks=self.c.m3.times,
            raw_capture_started_ns=f["capture_started_ns"],raw_capture_complete_ns=f["capture_complete_ns"],rgbd_persisted_ns=f["rgbd_persisted_ns"],
            detector_published_ns=published,estimator_received_ns=received,estimator_used_ns=used,estimator_complete_ns=completed,
            actual_delivery_scope="in-process lockstep diagnostic; trace materialization included; no action dispatch",no_feedback_motion=True)
        write(self.out/(name+"_estimator.json"),row);self.rows.append(row)
        self.log(dict(kind="formal_consume_complete",frame_uid=f["frame_uid"],source_step=f["source_step"],at_ns=completed))
        return row

    def close(self,stop_reason):
        if self.closed:return
        self.closed=True;self.tap.stop();self.journal.close()
        write(self.out/"stage_output.json",self.rows)
        refs={p.name:sha(p) for p in self.out.iterdir() if p.is_file()}
        write(self.out/"seal.json",dict(status="SEALED_BEFORE_SUPERVISION",source_group=self.run_id,stop_reason=str(stop_reason),
            warmup_calls=1,warmup_model_forwards=self.warm_forward_count,formal_calls_started=len(self.calls),
            formal_completed=len(self.rows),formal_model_forwards=len(self.forwards)-self.warm_forward_count,
            formal_A=sum(r["pose"]=="A" for r in self.rows),formal_B=sum(r["pose"]=="B" for r in self.rows),
            hardware_connected=False,predictions_command_actuators=False,supervision_read=False,files=refs))
