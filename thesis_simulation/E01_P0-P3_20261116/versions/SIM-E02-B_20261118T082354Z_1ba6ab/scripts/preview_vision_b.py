"""Three-view video proof of observation and contact within the same frozen trial."""
import argparse
import csv
from pathlib import Path
import subprocess

import cv2
import numpy as np
import vision_e02b as vision

T = "view_contact_01"
DATA = Path("datasets/SIM_E02_B")
RES = Path("results/SIM_E02_B/vision")
OUT = Path("videos/SIM_E02_B")
WIDTH, HEIGHT = 1320, 462
DISPLAY_FPS = 15


def put(canvas, text, origin, scale=.56, color=(226,232,239)):
    cv2.putText(canvas, text, origin, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def asset(path):
    x=cv2.imread(str(path),cv2.IMREAD_COLOR)
    if x is None:
        raise FileNotFoundError(path)
    return x


def render(root, cw):
    vision.check_root(root)
    p, _ = vision.source_perception(root)
    cv2.setNumThreads(1)
    source = root/RES/f"{T}_frames.jsonl"
    annotation = root/DATA/"annotations"/T/"frames.jsonl"
    originals = {x["frame_id"]:x for x in p.read_jsonl(annotation)}
    rows = [x for x in p.read_jsonl(source) if x["regular_sample"]]
    if not rows:
        raise ValueError("No completed vision source rows")
    ny,nx = 318,424
    screens=((8,8+nx),(448,448+nx),(888,888+nx))
    destination=root/OUT/f"{T}_frozen_vision_preview.mp4"
    destination.parent.mkdir(parents=True,exist_ok=True)
    sidecar=root/OUT/f"{T}_preview_timestamps.csv"
    log=cw/"ffmpeg.log"
    args=["ffmpeg","-nostdin","-hide_banner","-loglevel","error","-n","-f","rawvideo",
          "-pix_fmt","bgr24","-video_size",f"{WIDTH}x{HEIGHT}","-framerate",str(DISPLAY_FPS),"-i","pipe:0",
          "-c:v","libx264","-pix_fmt","yuv420p","-threads","2","-crf","20","-preset","fast","-movflags","+faststart",
          str(destination)]
    audit=[]
    with log.open("x",encoding="utf-8") as errors:
        proc=subprocess.Popen(args,cwd=str(cw),stdin=subprocess.PIPE,stdout=errors,stderr=errors)
        try:
            for i,row in enumerate(rows):
                index=originals[row["frame_id"]]
                if float(index["timestamp_sim"]) != row["time_s"]:
                    raise ValueError("Video input clocks differ")
                rgb=asset(row["rgb_path"])
                gs=asset(root/index["scene_path"])
                depth=np.load(row["depth_path"],allow_pickle=False)
                dp=np.clip((np.nan_to_num(depth,nan=.6)-.03)/.57,0,1)
                dep=cv2.applyColorMap((255*(1-dp)).astype(np.uint8),cv2.COLORMAP_TURBO)
                if row["prediction_mask_path"]:
                    m=np.load(row["prediction_mask_path"],allow_pickle=False).astype(bool)
                    rgb[m]=(rgb[m].astype(float)*.6+np.array((62,244,100))*.4).astype(np.uint8)
                canvas=np.full((HEIGHT,WIDTH,3),(22,25,29),dtype=np.uint8)
                put(canvas,f"{T} | t={row['time_s']:06.3f} s | fixed wrist camera | guarded MuJoCo states",(8,23),.68)
                for (l,r), im, title in zip(screens,(rgb,dep,gs),
                    ("Wrist RGB + actual frozen YOLO mask","Ideal axial depth (display 0.03-0.60 m)","Simulation scene view")):
                    canvas[62:62+ny,l:r]=cv2.resize(im,(nx,ny),interpolation=cv2.INTER_AREA)
                    put(canvas,title,(l,51),.50)
                observation=row["detection_status"]
                td=row["tracking_status"]
                obs_col=(75,211,118) if observation=="detected" else (205,210,212)
                fc=row["fov_coverage"]
                cov=f"{fc:.2%}" if fc is not None else "unresolved"
                put(canvas,f"YOLO: {observation} | association: {td}",(9,408),.57,obs_col)
                put(canvas,f"Geometric view: cropped={row['fov_truncated']} | in-frame fraction={cov}",(477,408),.54)
                put(canvas,f"Offline contact: {row['contact_state_gt_offline_only']} | Numeric normal F left "
                           f"{row['left_force_gt_offline_only_N']:.3f} N right {row['right_force_gt_offline_only_N']:.3f} N",
                           (9,437),.55)
                put(canvas,"Cropped or unavailable prediction is separate from physical contact.",(790,437),.45)
                proc.stdin.write(canvas.tobytes())
                audit.append({
                    "encoded_index":i,"encoded_time_s":i/DISPLAY_FPS,"frame_id":row["frame_id"],
                    "physics_step":row["step"],"saved_physical_timestamp_sim":row["time_s"],
                    "saved_rgb_path":row["rgb_path"],"saved_global_rgb":str(root/index["scene_path"]),
                    "saved_ideal_depth":row["depth_path"],"predicted_mask_path":row["prediction_mask_path"],
                    "prediction_actual_status":observation,
                })
        finally:
            if proc.stdin:
                proc.stdin.close()
            if proc.wait():
                raise RuntimeError("ffmpeg preview export failed")
    with sidecar.open("x",encoding="utf-8",newline="") as file:
        w=csv.DictWriter(file,fieldnames=list(audit[0]))
        w.writeheader()
        w.writerows(audit)
    n=subprocess.check_output(["ffprobe","-v","error","-select_streams","v:0","-show_entries","stream=nb_frames",
                               "-of","default=noprint_wrappers=1:nokey=1",str(destination)],cwd=str(cw),text=True)
    if int(n.strip()) != len(rows):
        raise ValueError("Encoded video frame count differs from manifest")
    p.write_json(root/OUT/f"{T}_preview_manifest.json",{
        "trial_id":T,"scope":"stored physics and actual frozen observations; contact annotations are offline simulation truth",
        "display_fps":DISPLAY_FPS,"regular_source_frames":len(rows),
        "variant": "preserved raw RGB-D; support-render-material condition from p2_formal_appearance.json",
        "renderer_sha256":p.file_sha256(Path(__file__).resolve()),
        "files":{str(x.relative_to(root)):p.file_sha256(x) for x in (destination,sidecar)},
        "sources":{str(x.relative_to(root)):p.file_sha256(x) for x in
                   (source,annotation,root/"configs/p2_formal_appearance.json")},
    })


if __name__=="__main__":
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument("--root",type=Path,required=True)
    a.add_argument("--cwd",type=Path,required=True)
    o=a.parse_args()
    render(o.root.resolve(strict=True),o.cwd.resolve(strict=True))
