"""Read-only wrist observation in the native isolated worker. Owns a separate render model and MjData."""
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sys
import time

PINNED = {
    "configs/observation_vision.json":"0fd4d5cb46756887a16a7221d19d90e9ed8b0538e4b58c72ec56c270bea120dd",
    "configs/appearances/D.json":"149dc951c059921aec66a1fc1410a800fc3aefb7bdae0f325200902b2f9ebe25",
    "source/worktree/simulation_validation/observation_pilot_vision.py":"3bc5ac63bd9e6efd63e06430d986abd2e1c6a0b7ca168006a4a15bd43b7d3ad5",
    "source/worktree/simulation_validation/appearance_support.py":"b9ca3e4fef767abf2ceb6eac76e5596a931d80fdd88d61eda7c6e7e3c7f83076",
}

def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def check(condition, reason):
    if not condition:
        raise RuntimeError(reason)

def source(parent,key):
    path=Path(parent)/key
    check(sha(path)==PINNED[key],"wrist source identity: "+key)
    return path

def module(parent,name):
    key="source/worktree/simulation_validation/"+name+".py"
    path=source(parent,key)
    ident="obspose_wrist_"+name
    if ident in sys.modules:
        loaded=sys.modules[ident]
        check(Path(loaded.__file__).resolve()==path.resolve(),"wrist module origin")
        return loaded
    spec=importlib.util.spec_from_file_location(ident,str(path))
    loaded=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(loaded)
    sys.modules[ident]=loaded
    return loaded

def prepare_capture_runtime(parent_version_path):
    """Must precede the worker's first NumPy/MuJoCo/GL import, like the archived platform entry."""
    parent=Path(parent_version_path).resolve(strict=True)
    pilot=module(parent,"observation_pilot_vision")
    return pilot.prepare_vision_runtime(source(parent,"configs/observation_vision.json"))

class WristCapture:
    def __init__(self,parent_version_path,output,run_id,model_path,mj,np):
        parent=Path(parent_version_path).resolve(strict=True)
        self.out=Path(output).resolve()
        sandbox=Path(os.environ["SIMULATION_VALIDATION_OUTPUT"]).resolve(strict=True)
        check(self.out==sandbox or sandbox in self.out.parents,"capture output outside worker ownership")
        self.run_id=run_id
        self.pilot=module(parent,"observation_pilot_vision")
        cfg=prepare_capture_runtime(parent)
        import cv2
        from OpenGL import GL
        for obj,key in [(np,"numpy_init"),(cv2,"opencv_init")]:
            expected=cfg["dependencies"][key]
            check(Path(obj.__file__).resolve()==Path(expected["path"]).resolve() and sha(obj.__file__)==expected["sha256"],"wrist runtime "+key)
        model_path=Path(model_path).resolve(strict=True)
        self.model_hash=sha(model_path)
        check(mj.__version__==cfg["mujoco_version"] and self.model_hash==cfg["model_sha256"],"wrist model identity")
        self.cam_name=cfg["camera_name"]
        self.cfg_hash=PINNED["configs/observation_vision.json"]
        self.appearance_hash=PINNED["configs/appearances/D.json"]
        # Only allocate the camera portion. The native combined constructor would also instantiate a detector.
        b=object.__new__(self.pilot.ObservationVision)
        self.b=b
        b.np,b.cv2,b.mj=np,cv2,mj
        b.renderer_method=self.pilot.load_frozen("obspose_frozen_wrist_renderer",cfg["dependencies"]["renderer"])
        b.model=mj.MjModel.from_xml_path(str(model_path))
        b.d=mj.MjData(b.model)
        b.state_spec=mj.mjtState.mjSTATE_INTEGRATION
        b.full_size=mj.mj_stateSize(b.model,b.state_spec)
        b.cam_name=self.cam_name
        b.w,b.h=cfg["resolution_wh"]
        b.support=np.ones((b.h,b.w),dtype=bool)
        b.support.setflags(write=False)
        b.camera=b.renderer_method.Capture(mj,b.model,b.d,cv2)
        self.index=None
        self.closed=False
        try:
            b.appearance=module(parent,"appearance_support").WorktopAppearance(
                b.camera,source(parent,"configs/appearances/D.json"),model_path,cfg["dependencies"]["renderer"]["path"])
            b.last_appearance=None
            check(b.model.camera(b.camera.cam_id).name==b.cam_name,"wrist sensor identity")
            self.gl_renderer=(GL.glGetString(GL.GL_RENDERER) or b"").decode("ascii")
            check(any(k in self.gl_renderer.lower() for k in ("llvmpipe","softpipe","swrast","software")),"wrist software rendering required")
            self.out.mkdir(exist_ok=True,parents=True)
            for name in ("raw_rgb","raw_depth","capture_states"):
                (self.out/name).mkdir()
            self.support=self.out/"depth_support.npy"
            b.put_array(self.support,b.support)
            self.support_sha=sha(self.support)
            self.index=(self.out/"frames.jsonl").open("x",encoding="utf-8")
            self.last_step=None
            self.seen=set()
        except BaseException:
            self.close()
            raise

    def capture(self,state_vec,sim_time,source_step,pose,frame_id):
        check(not self.closed and pose in ("A","B") and frame_id not in self.seen,"closed, duplicate or invalid formal wrist exposure")
        check(self.last_step is None or source_step>self.last_step,"wrist exposures require different increasing steps")
        ordinal=len(self.seen)
        basename=f"{ordinal:06d}"
        rgb_path=self.out/"raw_rgb"/(basename+".png")
        depth_path=self.out/"raw_depth"/(basename+".npy")
        state_path=self.out/"capture_states"/(basename+".npy")
        started=time.monotonic_ns()
        rgb,depth,full,k,extr,complete=self.b._sample(state_vec,float(sim_time))
        self.b._persist_sample(rgb,depth,full,rgb_path,depth_path,state_path)
        persisted=time.monotonic_ns()
        row=dict(run_id=self.run_id,frame_id=frame_id,frame_uid=f"{self.run_id}:RUN:{frame_id}",pose=pose,
            formal_run_exposure=True,regular_sample=True,source_step=int(source_step),source_time_s=float(sim_time),
            camera_id=self.cam_name,camera_numeric_id=int(self.b.camera.cam_id),camera_pose=extr,camera_intrinsics=k,
            capture_model_sha256=self.model_hash,vision_cfg_sha256=self.cfg_hash,appearance=self.b.last_appearance,
            gl_renderer=self.gl_renderer,clock_domain=self.pilot.CLOCK,synchronization="LOCKSTEP_PHYSICS_WAIT",
            capture_started_ns=started,capture_complete_ns=complete,rgbd_persisted_ns=persisted,
            rgb_path=str(rgb_path.relative_to(self.out)),rgb_sha256=sha(rgb_path),
            depth_path=str(depth_path.relative_to(self.out)),depth_sha256=sha(depth_path),
            capture_state_path=str(state_path.relative_to(self.out)),capture_state_sha256=sha(state_path),
            support_path=str(self.support.relative_to(self.out)),support_sha256=self.support_sha,
            sensing_scope="original measured wrist RGB-D on an integration-state copy",detector_dispatch_at_capture=False,downstream_observer='predictions/calls.jsonl')
        self.pilot.append(self.index,row)
        self.last_step=source_step
        self.seen.add(frame_id)
        return row

    def close(self):
        if not self.closed:
            self.closed=True
            try:
                if self.index is not None:
                    self.index.close()
            finally:
                self.b.camera.close()
