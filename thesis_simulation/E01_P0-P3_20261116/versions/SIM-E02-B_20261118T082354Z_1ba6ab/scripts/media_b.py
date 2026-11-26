"""Preserve frame-indexed release and visual-positive previews from sealed simulation data."""
import argparse
import csv
from pathlib import Path
import subprocess

import cv2
import numpy as np

from study_b import D, R, check_root, load, require, rows, save, sha

VIDEOS=Path("videos/SIM_E02_B")
SCREEN=Path("screenshots/SIM_E02_B")


def text(im,value,pos,scale=.53):
    cv2.putText(im,value,pos,cv2.FONT_HERSHEY_SIMPLEX,scale,(240,243,246),1,cv2.LINE_AA)


def render(root,trial,kind):
    vis=root/R/"vision"/(trial+"_frames.jsonl")
    raw=root/D/"annotations"/trial/"frames.jsonl"
    observation=root/D/"sensor_observation"/"nominal"/trial/"camera_aligned.jsonl"
    physics=root/D/"physics_truth"/trial/"steps.jsonl"
    tframes={r["frame_id"]:r for r in rows(observation)}
    raw_frames={r["frame_id"]:r for r in rows(raw)}
    seq=[r for r in rows(vis) if r["regular_sample"]]
    base=root/VIDEOS/f"{kind}_{trial}"
    base.mkdir()
    info=[]
    video=base/"preview.mp4"
    still=root/SCREEN/(kind+"_"+trial+".png")
    chosen=next((r["frame_id"] for r in seq if r["target_prediction_agrees"] and r["arm_speed_norm_rad_s"]>.005),None)
    if chosen is None:
        chosen=next((r["frame_id"] for r in seq if r["contact_state_gt_offline_only"]=="bilateral"),seq[0]["frame_id"])
    params=["ffmpeg","-hide_banner","-loglevel","error","-n","-f","rawvideo","-pixel_format","bgr24","-video_size","980x448",
            "-framerate","15","-i","pipe:0","-c:v","libx264","-preset","fast","-crf","19","-pix_fmt","yuv420p","-threads","2",
            "-movflags","+faststart",str(video)]
    log=Path.cwd()/(kind+"_"+trial+"_ffmpeg.log")
    used={str(p):sha(p) for p in (vis,raw,observation,physics)}
    with log.open("x",encoding="utf-8") as f:
        proc=subprocess.Popen(params,cwd=str(log.parent),stdin=subprocess.PIPE,stdout=f,stderr=f)
        try:
            for i,record in enumerate(seq):
                fid=record["frame_id"]
                match=tframes[fid]
                require(record["step"]==match["physics_step"] and record["time_s"]==match["timestamp_sim"],"Video time mismatch")
                source=Path(record["rgb_path"])
                rgb=cv2.imread(str(source))
                if record["prediction_mask_path"] is not None:
                    mk=np.load(record["prediction_mask_path"],allow_pickle=False)
                    rgb[mk]=np.uint8(rgb[mk]*.65+np.array([147,205,54])*.35)
                external=root/raw_frames[fid]["scene_path"]
                scene=cv2.imread(str(external))
                require(rgb is not None and scene is not None,"Missing RGB")
                draft=np.full((448,980,3),24,dtype=np.uint8)
                draft[46:396,12:479]=cv2.resize(rgb,(467,350))
                draft[46:396,501:968]=cv2.resize(scene,(467,350))
                text(draft,f"{trial}   t={record['time_s']:.3f}s   frozen YOLO: {record['detection_status']}",(12,26),.61)
                text(draft,"Wrist RGB / model mask when available",(12,415),.52)
                text(draft,"Outside overview | offline display only",(501,415),.52)
                t=match["sensor_observation"]["tactile_observation"]
                vl=t["virtual_tactile_left"]
                vr=t["virtual_tactile_right"]
                text(draft,f"Abstract tactile (dimensionless)  left {vl:.3f}   right {vr:.3f}",(12,437),.5)
                text(draft,"MuJoCo side state: "+record["contact_state_gt_offline_only"],(501,437),.5)
                proc.stdin.write(draft.tobytes())
                if fid==chosen:
                    require(not still.exists() and cv2.imwrite(str(still),draft),"Screenshot generation failed")
                info.append(dict(index=i,display_time_s=i/15,source_frame_id=fid,source_step=record["step"],
                                 timestamp_sim=record["time_s"],rgb=str(source),scene=str(external),
                                 predicted_mask=record["prediction_mask_path"],source_rgb_sha256=sha(source),
                                 source_scene_sha256=sha(external),
                                 predicted_mask_sha256=sha(record["prediction_mask_path"]) if record["prediction_mask_path"] else None))
        finally:
            proc.stdin.close()
            result=proc.wait()
        require(result==0,"Video rendering failed")
    index=base/"source_timestamps.csv"
    with index.open("x",encoding="utf-8",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(info[0]))
        writer.writeheader()
        writer.writerows(info)
    out=subprocess.check_output(["ffprobe","-v","error","-select_streams","v:0","-show_entries","stream=nb_frames",
                                "-of","csv=p=0",str(video)],cwd=str(log.parent),text=True)
    require(int(out.strip())==len(info),"Encoded frame count mismatch")
    save(base/"media_manifest.json",dict(trial=trial,scenario=kind,encoded_frames=len(info),clock="source sim preserved in CSV",
         screenshot_source_frame=chosen,files={str(p.relative_to(root)):sha(p) for p in (video,still,index)},sources=used))


def main():
    q=argparse.ArgumentParser(description=__doc__)
    q.add_argument("--root",type=Path,required=True)
    q.add_argument("--trial",required=True)
    q.add_argument("--kind",required=True,choices=("release","dynamic_yolo"))
    a=q.parse_args()
    cv2.setNumThreads(1)
    root=a.root.resolve(strict=True)
    check_root(root)
    render(root,a.trial,a.kind)


if __name__=="__main__":
    main()
