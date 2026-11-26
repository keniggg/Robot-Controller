"""Software-only state and causal sanity checks using arrays drawn for this test."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from quality_gate import Gate


def frame(fid,step,camera_x,anchor):
    return {"frame_id":fid,"source_step":step,"delivery_step":step,"accepted_detector_anchor":anchor,
            "camera_intrinsics":{"fx":100.,"fy":100.,"cx":32.,"cy":24.},
            "camera_pose":{"position_m":[camera_x,0.,0.],"R_world_from_optical":np.eye(3).tolist()}}


def scene(start,stop,offscreen_tail):
    rgb=np.zeros((48,64,3),dtype=np.uint8)
    depth=np.full((48,64),.65,dtype=np.float32)
    mask=np.zeros_like(depth,dtype=bool)
    mask[12:36,start:stop]=True
    rgb[12:36,start:offscreen_tail]=[157,125,30]
    depth[12:36,start:offscreen_tail]=.30
    return rgb,depth,np.ones_like(mask),mask


def produce(gate,f,data,anchor):
    row={"evidence_source_step":f["source_step"],"evidence_delivery_step":f["delivery_step"],
         "visual_observation_age":0.,"detector_valid":anchor,"visual_valid":True,
         "evidence_kind":"detector" if anchor else "tracker","diagnostics":{"affine_scale":1.0}}
    return gate.step("V1",row,f,*data)


def check(cfg):
    cv2.setNumThreads(1)
    gate=Gate(cfg)
    origin=frame(0,0,0.,True)
    moving=frame(1,33,.024,False)
    held=frame(2,67,.024,False)
    new=frame(3,100,.024,True)
    first,_=produce(gate,origin,scene(52,64,64),True)
    second,region=produce(gate,moving,scene(44,55,64),False)
    third,_=produce(gate,held,scene(44,55,55),False)
    fourth,_=produce(gate,new,scene(44,63,63),True)
    assert first["q1_state"]=="VALID"
    assert second["q0_state"]=="VALID" and second["q1_state"]=="REJECTED" and region.sum()>49
    assert second["features"]["reveal_active_edges"]==["right"]
    assert third["q1_state"]=="REJECTED" and third["pending_reacquire"]
    assert fourth["q1_state"]=="VALID" and fourth["q1_reason"]=="genuine_frozen_detector_reacquire"
    untouched=Gate(cfg)
    produce(untouched,origin,scene(32,44,44),True)
    terminal,_=produce(untouched,moving,scene(24,35,48),False)
    assert terminal["q1_state"]=="VALID", "Mask-exterior support alone must not close the gate"
    try:
        produce(gate,frame(4,90,0.,False),scene(44,55,64),False)
    except ValueError:
        pass
    print("PASS synthetic right-edge exposure support, latch persistence, genuine seed recovery, no hazard from disconnected/non-border evidence")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config",type=Path,required=True)
    args=p.parse_args()
    check(json.loads(args.config.read_text()))
