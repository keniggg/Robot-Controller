"""Render new SIM-E02-B true source samples with the frozen wrist-camera renderer."""
import argparse
import os
from pathlib import Path
import re
import sys

from run_physics_b import BASE, DATA, MODEL, check_root, require, load_model


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,required=True)
    parser.add_argument("--trial",required=True)
    parser.add_argument("--pilot",action="store_true")
    args=parser.parse_args()
    root=args.root.resolve(strict=True)
    check_root(root)
    require(re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{0,60}",args.trial) is not None,"Invalid render trial ID")
    os.environ.update(MUJOCO_GL="egl",PYOPENGL_PLATFORM="egl",LIBGL_ALWAYS_SOFTWARE="1")
    os.environ.setdefault("LP_NUM_THREADS","1")
    v=BASE/"project/vendor"
    sys.path[:0] = [str(v/"pyopengl_3_1_7"),str(v/"mujoco-3.2.3")]
    import cv2
    import mujoco as mj
    import render_scene_b
    require(mj.__version__=="3.2.3","Frozen MuJoCo 3.2.3 required")
    cv2.setNumThreads(1)
    load_model(root,mj)
    require(render_scene_b.PHYSICS==DATA/"physics_truth","Wrong renderer data root")
    if args.pilot:
        output = Path("results/SIM_E02_B/physics_pilot_render")
        source = Path("results/SIM_E02_B/physics_pilot")
        render_scene_b.render_all(root,root/MODEL/"model.xml",args.trial,mj,cv2,
                                  data_root=output,result_root=output,source_root=source)
    else:
        render_scene_b.render_all(root,root/MODEL/"model.xml",args.trial,mj,cv2)


if __name__=="__main__":
    main()
