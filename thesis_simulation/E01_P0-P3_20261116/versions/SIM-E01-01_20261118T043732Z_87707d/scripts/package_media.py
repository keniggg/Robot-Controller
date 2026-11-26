"""Build keyframe evidence, replay videos and stage summaries from saved trial data."""
import argparse
import csv
import json
from pathlib import Path
import subprocess

import cv2
import numpy as np

from scope import sha, save, verify


PHASES = ("S0","S1","S2","S3","S4")
DATA = Path("datasets/SIM_E01")
RESULT = Path("results/SIM_E01")


def jsonl(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def csvout(path, rows):
    if not rows:
        raise ValueError(f"No rows for {path}")
    with path.open("x", encoding="utf-8", newline="") as f:
        writer=csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def path_for(root, value):
    p=(root / value).resolve(strict=True)
    p.relative_to(root)
    return p


def frame_phase(row):
    return str(row.get("simulation_phase",row.get("phase",""))).split("_")[0]


def view_id(row):
    return str(row["frame_id"]).zfill(6)


def load_bgr(root, row, key="rgb_path"):
    p=path_for(root,row[key])
    image=cv2.imread(str(p),cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"Invalid RGB frame: {p}")
    return image


def load_array(root,row,key):
    return np.load(path_for(root,row[key]),allow_pickle=False)


def depth_color(depth,lo=.03,hi=.55):
    z=np.nan_to_num(depth,nan=hi,posinf=hi,neginf=hi)
    t=np.rint(255*np.clip((z-lo)/(hi-lo),0,1)).astype(np.uint8)
    return cv2.applyColorMap(255-t,cv2.COLORMAP_TURBO)


def add_banner(image, caption):
    result=cv2.copyMakeBorder(image,30,0,0,0,cv2.BORDER_CONSTANT,value=(24,24,24))
    cv2.putText(result,caption,(10,20),cv2.FONT_HERSHEY_SIMPLEX,.42,(237,240,246),1,cv2.LINE_AA)
    return result


def contour(image,mask,color):
    flags=mask.astype(np.uint8)
    lines=cv2.findContours(flags,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]
    canvas=image.copy()
    cv2.drawContours(canvas,lines,-1,color,1)
    return canvas


def savepng(path,image):
    if path.exists() or not cv2.imwrite(str(path),image):
        raise RuntimeError(f"Failed to create {path}")


def prediction_index(root,trial):
    source=root/DATA/"yolo_predictions"/trial/"predictions.jsonl"
    if not source.is_file():
        raise FileNotFoundError(source)
    return {view_id(row):row for row in jsonl(source)}


def status(row):
    return row.get("detection_status",row.get("yolo_detection_status",row.get("status")))


def select_frames(rows):
    by_phase={phase:[] for phase in PHASES}
    for row in rows:
        ph=frame_phase(row)
        if ph in by_phase:
            by_phase[ph].append(row)
    out={}
    for ph,members in by_phase.items():
        if not members:
            continue
        if ph=="S1":
            out[ph]=members[len(members)//2]
        elif ph=="S4":
            out[ph]=members[-1]
        else:
            out[ph]=members[0]
    return out


def snapshot(root,folder,row,phase):
    d=folder/phase
    d.mkdir()
    rgb=load_bgr(root,row)
    depth=load_array(root,row,"depth_path")
    proj=load_array(root,row,"gt_projected_mask").astype(bool)
    vis=load_array(root,row,"gt_visible_mask").astype(bool)
    scene=load_bgr(root,row,"scene_path")
    savepng(d/"camera_rgb.png",rgb)
    savepng(d/"camera_depth.png",depth_color(depth))
    savepng(d/"projected_mask.png",proj.astype("uint8")*255)
    savepng(d/"visible_mask.png",vis.astype("uint8")*255)
    savepng(d/"global_scene.png",scene)
    overview=np.hstack([add_banner(cv2.resize(scene,(653,489)),f"{phase} | external view"),
                        add_banner(rgb,f"{phase} | wrist RGB | t={float(row['timestamp_sim']):.3f} s"),
                        add_banner(contour(contour(rgb,proj,(15,224,255)),vis,(232,216,25)),
                                   "projected: yellow  /  visible: cyan")])
    savepng(d/"stage_evidence.png",overview)
    files={k:{"path":row[k],"sha256":sha(path_for(root,row[k]))}
           for k in ("rgb_path","depth_path","gt_projected_mask","gt_visible_mask","scene_path")}
    evidence=dict(trial_id=row["trial_id"],frame_id=row["frame_id"],timestamp_sim=row["timestamp_sim"],
                  phase=frame_phase(row),evidence_case=phase,object_id="CARTON_REAL_001",camera_id="unknown_rgbd",
                  visibility_ratio=row.get("visibility_ratio"),contact_state_gt=row.get("contact_state_gt"),
                  source=files)
    save(d/"evidence.json",evidence)
    return {**evidence,"thumbnail":str((d/"stage_evidence.png").relative_to(root))}


def ffmpeg(root,out,rows,builder,name,fps):
    target=out/(name+".mp4")
    logdir=root/"logs/SIM_E01"
    times=[dict(encoded_index=i,encoded_time_s=i/fps,frame_id=y["frame_id"],
                source_timestamp_sim=y["timestamp_sim"],simulation_phase=frame_phase(y))
           for i,y in enumerate(rows)]
    csvout(out/(name+"_source_timestamps.csv"),times)
    a=builder(rows[0])
    h,w=a.shape[:2]
    cmd=["ffmpeg","-hide_banner","-loglevel","error","-n","-f","rawvideo","-pixel_format","bgr24",
         "-video_size",f"{w}x{h}","-framerate",str(fps),"-i","pipe:0","-vf","pad=ceil(iw/2)*2:ceil(ih/2)*2",
         "-c:v","libx264","-preset","fast","-crf","18","-pix_fmt","yuv420p","-threads","2",
         "-movflags","+faststart",str(target)]
    with (logdir/(out.name+"_"+name+".log")).open("x") as f:
        proc=subprocess.Popen(cmd,cwd=str(logdir),stdin=subprocess.PIPE,stdout=f,stderr=f)
        try:
            for i,row in enumerate(rows):
                image=a if i==0 else builder(row)
                if image.shape!=(h,w,3) or image.dtype!=np.uint8:
                    raise ValueError("Video frame shapes changed")
                proc.stdin.write(np.ascontiguousarray(image).tobytes())
        finally:
            proc.stdin.close()
            result=proc.wait()
        if result!=0:
            raise RuntimeError(f"Video encoding failed {target}: {result}")
    details=json.loads(subprocess.check_output(
        ["ffprobe","-v","error","-select_streams","v:0","-show_entries",
         "stream=nb_frames,width,height,r_frame_rate,avg_frame_rate,duration","-of","json",str(target)],
        cwd=str(logdir),text=True))["streams"][0]
    if int(details["nb_frames"])!=len(rows):
        raise ValueError("Encoded frame count differs")
    return dict(path=str(target.relative_to(root)),source_timestamps=str((out/(name+"_source_timestamps.csv")).relative_to(root)),
                sha256=sha(target),encoded_fps=fps,sample_frames=len(rows),codec_properties=details,
                source_span_s=float(rows[-1]["timestamp_sim"])-float(rows[0]["timestamp_sim"]))


def metric(rows,key,stat=np.median):
    values=[float(x[key]) for x in rows if x.get(key) is not None]
    return float(stat(values)) if values else None


def observed_status(value):
    return value in ("detected","no_detection","inference_error")


def summarize(root,trial):
    source=root/DATA/"annotations"/trial/"frames.jsonl"
    frames=jsonl(source)
    if not frames or len({view_id(a) for a in frames}) !=len(frames):
        raise ValueError("Missing or duplicate sampled frame")
    all_phases=select_frames(frames)
    pred=prediction_index(root,trial)
    if set(pred)!=set(view_id(row) for row in frames):
        raise ValueError("Prediction coverage differs from rendered frames")
    regular=[r for r in frames if r["regular_sample"]]
    if len(regular)<2:
        regular=frames
    video_frames=regular if regular[-1]["frame_id"]==frames[-1]["frame_id"] else [*regular,frames[-1]]
    screendir=root/"screenshots/SIM_E01"/trial
    screendir.mkdir()
    phases={k:snapshot(root,screendir,v,k) for k,v in all_phases.items()}
    videodir=root/"videos/SIM_E01"/trial
    videodir.mkdir()

    def scene(row):
        return add_banner(load_bgr(root,row,"scene_path"), f"{trial}  [{frame_phase(row)}]   t={float(row['timestamp_sim']):.3f} s")
    def rgbd(row):
        return np.hstack([add_banner(load_bgr(root,row),f"wrist RGB  [{frame_phase(row)}]  t={float(row['timestamp_sim']):.3f} s"),
                          add_banner(depth_color(load_array(root,row,"depth_path")),"ideal axial depth 0.03 - 0.55 m")])
    videos=[ffmpeg(root,videodir,video_frames,scene,"simulation_complete",15),
            ffmpeg(root,videodir,video_frames,rgbd,"wrist_rgbd",15)]

    stats=[]
    for phase in PHASES:
        segment=[r for r in regular if frame_phase(r)==phase]
        model_rows=[pred[view_id(r)] for r in frames if frame_phase(r)==phase]
        occ=[r["occlusion_ratio"] for r in segment if r.get("occlusion_ratio") is not None]
        stats.append(dict(phase=phase, observed_frame_count=len(segment),
            source_frame_count=sum(frame_phase(r)==phase for r in frames),
            min_time_s=metric(segment,"timestamp_sim",min),max_time_s=metric(segment,"timestamp_sim",max),
            distance_m_median=metric(segment,"camera_object_distance_m"),
            projected_area_px_median=metric(segment,"projected_area_px"),
            visible_area_px_median=metric(segment,"visible_area_px"),
            visibility_ratio_median=metric(segment,"visibility_ratio"),
            max_occlusion_ratio=metric(segment,"occlusion_ratio",max),
            partial_occlusion_frames=sum(0<float(v)<1 for v in occ),
            complete_geometric_occlusion_frames=sum(float(v)==1 for v in occ),
            no_in_fov_projection_frames=sum(r.get("projected_area_px")==0 for r in segment),
            fov_truncated_frames=sum(r.get("fov_truncated") is True for r in segment),
            ideal_valid_ratio_median=metric(segment,"valid_depth_ratio"),
            scheduled_predictions=sum(observed_status(status(x)) for x in model_rows),
            detected=sum(status(x)=="detected" for x in model_rows),
            no_detection=sum(status(x)=="no_detection" for x in model_rows),
            inference_error=sum(status(x)=="inference_error" for x in model_rows)))
    statdir=root/RESULT/"statistics"
    csvout(statdir/(trial+"_phase_summary.csv"),stats)
    categories={k:None for k in ["geometric_full_occlusion","geometric_partial_occlusion","out_of_frame",
                                "no_detection_while_visible","inference_error","clip_boundary"]}
    for row in frames:
        projected=row.get("projected_area_px",0)
        visible=row.get("visible_area_px",0)
        if projected>0 and visible==0:
            categories["geometric_full_occlusion"]=categories["geometric_full_occlusion"] or row
        if 0<visible<projected:
            categories["geometric_partial_occlusion"]=categories["geometric_partial_occlusion"] or row
        if projected==0 and row.get("fov_coverage_ratio")==0 and not row.get("frustum_depth_clipped"):
            categories["out_of_frame"]=categories["out_of_frame"] or row
        if projected>0 and visible>0 and status(pred[view_id(row)])=="no_detection":
            categories["no_detection_while_visible"]=categories["no_detection_while_visible"] or row
        if status(pred[view_id(row)])=="inference_error":
            categories["inference_error"]=categories["inference_error"] or row
        if row.get("fov_truncated") is True:
            categories["clip_boundary"]=categories["clip_boundary"] or row
    faildir=root/RESULT/"failure_cases"/trial
    faildir.mkdir()
    failures={}
    for label, row in categories.items():
        if row is not None:
            failures[label]=snapshot(root,faildir,row,label)
            failures[label]["simulation_phase"]=frame_phase(row)
        else:
            failures[label]=None
    save(faildir/"observability_cases.json",failures)
    metadata=dict(trial_id=trial,render_frame_count=len(frames),video_frame_count=len(video_frames),
                  stage_snapshots=phases, unavailable_phases=[p for p in PHASES if p not in phases],
                  video_outputs=videos, failure_cases=failures, phase_statistics=stats,
                  frame_source=str(source.relative_to(root)), frame_source_sha256=sha(source))
    save(statdir/(trial+"_media.json"),metadata)
    print(json.dumps({"trial_id":trial,"video_frames":len(video_frames),"stages":list(phases)},ensure_ascii=False))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--trial",action="append",required=True)
    a=p.parse_args()
    root=a.root.resolve(strict=True)
    verify(root)
    cv2.setNumThreads(1)
    for trial in a.trial:
        summarize(root,trial)


if __name__=="__main__":
    main()
