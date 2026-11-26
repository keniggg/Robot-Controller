"""Bounded appearance screen with fixed camera and identical stored physical pilot states."""
import argparse
from pathlib import Path
import os
import sys

import numpy as np
import vision_e02b as vision

CASES = (
    ("original", None, None, None),
    ("matte_black", [.0,.0,.0,1.], None, None),
    ("matte_charcoal", [.035,.035,.035,1.], None, None),
    ("black_side_neutral", [.0,.0,.0,1.], [.14,.14,.14,1.], None),
    ("black_ambient", [.0,.0,.0,1.], None, [.3,.3,.3]),
)
SAMPLE_IDS = (0, 12, 28, 46)
SUPPORT = "detected_support_plane"
SIDE = "carton_side_proxy"


def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument("--root", type=Path, required=True)
    args=a.parse_args()
    root=args.root.resolve(strict=True)
    vision.check_root(root)
    vision.configure_runtime(root,"pilot_appearance")
    p, _ = vision.source_perception(root)
    detector=p.FrozenDetector(root)
    result=root/"results/SIM_E02_B/vision/pilot_appearance"
    result.mkdir()
    os.environ.update(MUJOCO_GL="egl",PYOPENGL_PLATFORM="egl",LIBGL_ALWAYS_SOFTWARE="1",LP_NUM_THREADS="1")
    vendor=root.parent.parent/"project/vendor"
    sys.path[:0]=[str(vendor/"pyopengl_3_1_7"),str(vendor/"mujoco-3.2.3")]
    import mujoco as mj
    import render_scene_b as legacy
    config={
        "objective":"prespecified visual-only support/appearance retest of guarded A-style pilot",
        "physical_states_changed":False,"fixed_camera_mount_changed":False,"rgb_pixels_edited_after_render":False,
        "pilot_trial":"p_view_a","candidate_rgba_fields":["geom_rgba_support","geom_rgba_side","light_ambient"],
        "planned_frames":list(SAMPLE_IDS), "candidates":[list(c) for c in CASES],
    }
    p.write_json(result/"configuration_frozen_before_render.json",config)
    model_path=root/"models/SIM_E02_B/carton_proxy/model.xml"
    bank_path=root/"results/SIM_E02_B/physics_pilot/p_view_a/sample_states.npz"
    index_path=bank_path.parent/"sampled_steps.jsonl"
    index=p.read_jsonl(index_path)
    out=[]
    with np.load(bank_path,allow_pickle=False) as bank:
        for name,support,side,light in CASES:
            model=mj.MjModel.from_xml_path(str(model_path))
            d=mj.MjData(model)
            if support is not None:
                model.geom_rgba[model.geom(SUPPORT).id]=support
            if side is not None:
                model.geom_rgba[model.geom(SIDE).id]=side
            if light is not None:
                model.light_ambient[:]=light
            patch=legacy.Capture(mj,model,d,detector.cv2)
            try:
                for i in SAMPLE_IDS:
                    legacy.restore(mj,model,d,bank,i)
                    rgb,depth,scene,pr,vis,meta=patch.capture()
                    rgb_path=result/f"{name}_{i:06d}.png"
                    legacy.write_rgb(rgb_path,rgb,detector.cv2)
                    prediction,mask=detector.predict(rgb_path,(489,653))
                    iou=np.count_nonzero(mask&vis)/np.count_nonzero(mask|vis) if mask is not None else None
                    out.append({
                        "camera_original_extrinsics_retained":True,"from_guarded_physical_step":index[i]["step"],
                        "frame_id":i,"timestamp_sim":float(d.time),"name":name,"rgb_path":str(rgb_path.relative_to(root)),
                        "rgb_sha256":p.file_sha256(rgb_path),"actual_prediction":bool(prediction),
                        "confidence":float(prediction["confidence"]) if prediction else None,
                        "gt_iou_evaluation_only":iou, "model_output_counts":detector.result_counts,
                        "printed_top_visible_pixels":int(meta["printed_top_visible_pixels"]),
                    })
                    print(name,i,bool(prediction),iou,flush=True)
            finally:
                patch.close()
    p.write_json(result/"pilot_appearance_screen.json",{"source_model":str(model_path.relative_to(root)),
        "model_sha256":p.file_sha256(model_path),"prior_physics_states":str(bank_path.relative_to(root)),
        "physical_states_sha256":p.file_sha256(bank_path),"rows":out,"predicted_by":detector.provenance})


if __name__=="__main__":
    main()
