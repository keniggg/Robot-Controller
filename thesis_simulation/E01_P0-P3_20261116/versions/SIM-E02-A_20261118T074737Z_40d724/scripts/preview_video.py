"""Render a bounded video preview of saved RGB, depth and abstract observations."""
import argparse
import csv
from pathlib import Path
import subprocess

import cv2
import numpy as np

from study import E01, check_root, jsonl, save, sha


def put(img,text,x,y,scale=.55,color=(235,240,243)):
    cv2.putText(img,text,(x,y),cv2.FONT_HERSHEY_SIMPLEX,scale,color,1,cv2.LINE_AA)


def key(row):
    return (row["trial_id"],int(row["frame_id"]),int(row["physics_step"]))


def build(root,trial):
    check_root(root)
    cv2.setNumThreads(1)
    folder=root/"videos/SIM_E02_A"
    source=root/"datasets/SIM_E02_A/sensor_observation/nominal"/trial/"camera_aligned.jsonl"
    source_rgb=E01/"datasets/SIM_E01/annotations"/trial/"multimodal_frames.jsonl"
    raw={key(row):row for row in jsonl(source_rgb)}
    obs=[row for row in jsonl(source) if row["regular_sample"]]
    if len(obs)!=308:
        raise ValueError("Regular sample count differs from sealed E01")
    indices=[]
    fps=15
    output=folder/f"{trial}_abstract_tactile_preview.mp4"
    side=folder/f"{trial}_video_timestamps.csv"
    log=root/"logs"/f"{trial}_video.log"
    args=["ffmpeg","-hide_banner","-loglevel","error","-n","-f","rawvideo","-pixel_format","bgr24",
          "-video_size","1060x544","-framerate",str(fps),"-i","pipe:0","-c:v","libx264","-preset","fast",
          "-crf","19","-pix_fmt","yuv420p","-threads","2","-movflags","+faststart",str(output)]
    with log.open("x") as stream:
        proc=subprocess.Popen(args,cwd=str(log.parent),stdin=subprocess.PIPE,stdout=stream,stderr=stream)
        try:
            for i,row in enumerate(obs):
                k=key(row)
                parent=raw[k]
                stamp=float(row["timestamp_sim"])
                if abs(stamp-float(parent["timestamp_sim"]))>1e-10:
                    raise ValueError("Same-key RGB has different timestamp")
                src=parent["visual_observation"]
                im=cv2.imread(str(E01/src["rgb_path"]),cv2.IMREAD_COLOR)
                dep=np.load(E01/src["depth_path"],allow_pickle=False)
                if im is None or im.shape!=(489,653,3) or dep.shape!=im.shape[:2]:
                    raise ValueError("Bad sealed RGB-D shape")
                quant=np.uint8(np.clip((np.nan_to_num(dep,nan=.55)-.03)/.52,0,1)*255)
                colors=cv2.applyColorMap(255-quant,cv2.COLORMAP_TURBO)
                result=np.full((544,1060,3),23,np.uint8)
                result[56:415,16:496]=cv2.resize(im,(480,359),interpolation=cv2.INTER_AREA)
                result[56:415,564:1044]=cv2.resize(colors,(480,359),interpolation=cv2.INTER_AREA)
                t=row["sensor_observation"]["tactile_observation"]
                put(result,f"{trial} | {stamp:06.3f} s | saved wrist RGB and ideal axial depth",16,30,.65)
                put(result,"Abstract synthetic tactile | dimensionless relative response",16,447,.58)
                for j,(name,color) in enumerate((("left",(189,158,55)),("right",(93,153,230)))):
                    value=t.get(f"virtual_tactile_{name}")
                    x=22+530*j
                    cv2.rectangle(result,(x,478),(x+450,503),(53,63,75),-1)
                    if isinstance(value,(float,int)):
                        cv2.rectangle(result,(x,478),(x+int(450*np.clip(value,0,1)),503),color,-1)
                    annotation=f"{name}: {value:.3f}" if value is not None else f"{name}: unavailable"
                    put(result,annotation,x+8,495)
                put(result,"Simulation-only observation. Source timestamps and physical steps are listed in the video sidecar.",16,530,.49)
                proc.stdin.write(result.tobytes())
                indices.append(dict(encoded_frame=i,encoded_time_s=i/fps,trial_id=trial,
                                    frame_id=row["frame_id"],physics_step=row["physics_step"],
                                    source_timestamp_sim=row["timestamp_sim"],
                                    rgb_source=src["rgb_path"]))
        finally:
            proc.stdin.close()
            result=proc.wait()
        if result:
            raise RuntimeError("ffmpeg preview failed")
    with side.open("x",encoding="utf-8",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(indices[0]))
        w.writeheader()
        w.writerows(indices)
    meta=subprocess.check_output(["ffprobe","-v","error","-show_entries",
        "stream=nb_frames,width,height,r_frame_rate","-select_streams","v:0","-of","json",str(output)],
        cwd=str(log.parent),text=True)
    import json
    codec=json.loads(meta)["streams"][0]
    assert int(codec["nb_frames"])==len(indices)
    save(folder/f"{trial}_video_manifest.json",dict(
        format="saved_source_timestamps_constant_display_fps",encoded_fps=fps,
        trial_id=trial,frame_count=len(obs),width=codec["width"],height=codec["height"],
        data_scope="saved visual observation plus abstract synthetic tactile",
        files={str(p.relative_to(root)):sha(p) for p in (output,side)},
        source_files={str(p):sha(p) for p in (source,source_rgb)}))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--trial",default="nominal_01")
    a=p.parse_args()
    build(a.root.resolve(strict=True),a.trial)
