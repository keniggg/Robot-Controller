"""Validate the SSD, retain historical hashes, and audit submitted annotation structure."""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import uuid

BASE = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116")
VERSIONS = BASE/"versions"
C01 = VERSIONS/"CARTON-01_20261118T012933Z_fba230"
C02 = VERSIONS/"CARTON-02_20261118T022156Z_a42072"
C03 = VERSIONS/"CARTON-03_20261118T031827Z_1f0e8b"
P3R = VERSIONS/"P3-R_20261117_161035Z_f0056b"
REPO = Path("/home/zhuyupei/alicia_wa_full")
UUID = "32eb02e3-31f1-42c4-9b1a-6af81f5751e3"
WEIGHTS_SHA = "8aa5ff5112ac9912471323feaba61d3ecc955b91959233d57ba6c41857853ef6"
WEIGHTS = BASE/"source_snapshot/active_worktree/carton_segment_model/best.pt"


def sha(path):
    h=hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024*1024),b""):
            h.update(block)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_text())


def save(path, data):
    with path.open("x",encoding="utf-8") as stream:
        json.dump(data,stream,indent=2,ensure_ascii=False,allow_nan=False)
        stream.write("\n")


def load_csv(path):
    with path.open(newline="",encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))


def repo_state():
    env=dict(os.environ,GIT_OPTIONAL_LOCKS="0")
    return [subprocess.check_output(["git","-C",str(REPO),*s],cwd="/tmp",env=env,text=True)
             for s in (["rev-parse","HEAD"],["status","--porcelain=v1"])]


def mount(path):
    m=json.loads(subprocess.check_output(["findmnt","-J","-T",str(path),
         "-o","TARGET,SOURCE,FSTYPE,UUID,OPTIONS"],cwd="/tmp",text=True))["filesystems"][0]
    if m["uuid"] != UUID or m["target"]!="/home/zhuyupei/ssd_data" or m["fstype"]!="ext4" or "rw" not in m["options"].split(","):
        raise RuntimeError(f"Wrong SSD identity/write state: {m}")
    if shutil.disk_usage(path).free < 3*1024**3:
        raise RuntimeError("Verified SSD below 3 GiB free")
    return m


def verify(root):
    if root.parent!=VERSIONS or not root.name.startswith("SIM-E01-01_"):
        raise ValueError("Expected isolated SIM-E01-01 SSD experiment root")
    m=mount(root)
    bound=read(root/"source_snapshot/storage_binding.json")["mount"]
    if any(m[k]!=bound[k] for k in ("source","fstype","uuid","target")):
        raise RuntimeError("SSD binding changed")


def freeze(root):
    references={}
    def add(path,role,known=None):
        path=Path(path).resolve(strict=True)
        actual=sha(path)
        if known is not None and known!=actual:
            raise ValueError(str(path)+" differs from recorded SHA256")
        references[str(path)]={"role":role,"sha256":actual,"bytes":path.stat().st_size}

    for directory,fn in ((C01,"carton_experiment_manifest.json"),(C02,"carton02_experiment_manifest.json")):
        m=directory/fn
        add(m,directory.name)
        for relative,expected in read(m)["files"].items():
            add(directory/relative,directory.name,expected)
        add(directory/"SHA256SUMS",directory.name)
    for directory in (BASE,P3R):
        for fn in ("experiment_manifest.json","data_lineage.csv","figure_manifest.json"):
            add(directory/fn,"parent experimental anchor")
        for fn in (directory/"reports").glob("*.md"):
            add(fn,"parent report")
    for fn in ("carton03_annotation_manifest.json","annotation_task/annotation_index.csv",
               "annotation_task/annotation_status.csv","carton03_data_lineage.csv","evaluation_config.yaml"):
        add(C03/fn,"CARTON-03 user input")
    for f in sorted((C03/"annotations/round_01").glob("*.json")):
        add(f,"CARTON-03 submitted LabelMe file")
    for row in load_csv(C03/"annotation_task/annotation_index.csv"):
        add(C03/row["image_path"],"CARTON-03 source image",row["image_sha256"])
    selected=BASE/"camera_history/inventory/selected_copy_manifest.json"
    add(selected,"historical RGB-D upstream index")
    for entry in read(selected)["files"]:
        add(entry["source_path"],"historical RGB-D source",entry["sha256"])
    add(WEIGHTS,"frozen detector weight",WEIGHTS_SHA)
    add(BASE/"project/simulation/reference_scene/model.xml","A reference model")
    save(root/"source_snapshot/frozen_inputs.json",{"count":len(references),"files":references,"production_repository":repo_state()})


def cross(a,b,c):
    return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])


def intersects(a,b,c,d):
    def on(p,q,r):
        return min(p[0],q[0])-1e-9<=r[0]<=max(p[0],q[0])+1e-9 and min(p[1],q[1])-1e-9<=r[1]<=max(p[1],q[1])+1e-9
    s=[cross(a,b,c),cross(a,b,d),cross(c,d,a),cross(c,d,b)]
    if (s[0]>0)!=(s[1]>0) and (s[2]>0)!=(s[3]>0) and min(abs(v) for v in s)>1e-9:
        return True
    return any(abs(v)<=1e-9 and on(*p) for v,p in zip(s,((a,b,c),(a,b,d),(c,d,a),(c,d,b))))


def poly_errors(points):
    if len(points)<3 or len({tuple(p) for p in points})<3:
        return ["fewer_than_3_distinct_points"]
    area=abs(sum(cross((0,0),a,b) for a,b in zip(points,points[1:]+points[:1])))/2
    if area<=1e-8:
        return ["zero_area"]
    n=len(points)
    if any(intersects(points[i],points[(i+1)%n],points[j],points[(j+1)%n])
           for i in range(n) for j in range(i+2,n) if not (i==0 and j==n-1)):
        return ["self_intersection"]
    return []


def audit_annotation(root):
    index=load_csv(C03/"annotation_task/annotation_index.csv")
    status={r["image_id"]:r for r in load_csv(C03/"annotation_task/annotation_status.csv")}
    rows=[]
    for frame in index:
        image_id=frame["image_id"]
        ref=C03/frame["expected_json_path"]
        f=C03/frame["image_path"]
        flags=[]
        labels=[]
        polygons=0
        if not ref.is_file():
            flags.append("missing_json")
        else:
            try:
                a=read(ref)
                if (ref.parent/a["imagePath"]).resolve()!=f.resolve() or sha(f)!=frame["image_sha256"]:
                    flags.append("image_binding")
                if (a["imageWidth"],a["imageHeight"])!=(653,489):
                    flags.append("canvas_shape")
                for shape in a["shapes"]:
                    label=shape["label"]
                    labels.append(label)
                    points=shape["points"]
                    if any(len(p)!=2 or not all(isinstance(x,(float,int)) and math.isfinite(x) for x in p)
                           or not (0<=p[0]<=652 and 0<=p[1]<=488) for p in points):
                        flags.append("out_of_domain")
                        continue
                    if label in {"carton_visible","ignore_region"}:
                        if shape["shape_type"]!="polygon":
                            flags.append("unsupported_polygon_shape_type")
                        flags.extend(poly_errors(points))
                        polygons+=int(label=="carton_visible")
                    elif label in {"corner_1","corner_2","corner_3","corner_4"}:
                        if shape["shape_type"]!="point" or len(points)!=1:
                            flags.append("invalid_corner")
                    else:
                        flags.append("unknown_label")
            except (ValueError,TypeError,KeyError,AttributeError,OSError) as error:
                flags.append("invalid_json_structure:"+type(error).__name__)
        human=status.get(image_id,{})
        if human.get("annotation_completed","").strip().lower()!="true":
            flags.append("status_sheet_not_completed")
        if human.get("visible_status") not in {"visible_full","visible_partial","not_visible","uncertain"}:
            flags.append("visibility_not_recorded")
        if human.get("annotator_confidence") not in {"high","medium","low"}:
            flags.append("confidence_not_recorded")
        if human.get("ignore_region_present","").strip().lower()!=str("ignore_region" in labels).lower():
            flags.append("ignore_status_not_recorded_or_different")
        if polygons==0 and not human.get("notes"):
            flags.append("empty_GT_requires_review")
        rows.append(dict(image_id=image_id, json_path=str(ref), json_exists=ref.is_file(),
                     json_sha256=sha(ref) if ref.is_file() else None,
                     carton_polygons=polygons,labels=labels,status=human,findings=sorted(set(flags))))
    actual=list((C03/"annotations/round_01").glob("*.json"))
    save(root/"results/SIM_E01/statistics/carton03_annotation_preflight.json",{
      "task":"CARTON-03 prior manual GT preflight", "submission_confirmed_by_user":True,
      "JSON_count":len(actual),"shapes_found_for_all":all(r["carton_polygons"]>0 for r in rows),
      "status_csv_complete":sum(t.get("annotation_completed","").lower()=="true" for t in status.values()),
      "geometry_validation_findings_frame_count":sum(any(not x.endswith("not_recorded") and not x.startswith(("status_sheet","ignore_status")) for x in r["findings"]) for r in rows),
      "missing_or_malformed_metadata_not_imputed":True,"phase_B_final_metrics_generated":False,
      "simulation_depends_on_real_manual_GT":False, "rows":rows})
    print(json.dumps({"manual_JSONs":len(actual),"status_rows_completed":sum(t.get("annotation_completed","").lower()=="true" for t in status.values())},ensure_ascii=False))


def main(attachment):
    m=mount(VERSIONS)
    now=datetime.now(timezone.utc)
    root=VERSIONS/("SIM-E01-01_"+now.strftime("%Y%m%dT%H%M%SZ")+"_"+uuid.uuid4().hex[:6])
    root.mkdir()
    for path in ("scripts","models/SIM_E01","source_snapshot","configs","datasets/SIM_E01",
                 "results/SIM_E01/statistics","results/SIM_E01/failure_cases","figures/SIM_E01",
                 "screenshots/SIM_E01","videos/SIM_E01","logs/SIM_E01","reports/SIM_E01"):
        (root/path).mkdir(parents=True)
    print(str(root),flush=True)
    save(root/"source_snapshot/storage_binding.json",{"root":str(root),"mount":m,"selected_backend":"ssd",
         "utc":now.isoformat(),"free_bytes":shutil.disk_usage(root).free,
         "CPU_affinity_count":len(os.sched_getaffinity(0)),"load_avg":list(os.getloadavg())})
    shutil.copyfile(attachment,root/"source_snapshot/任务原文.txt")
    shutil.copyfile(__file__,root/"scripts/scope.py")
    os.chdir(root/"logs/SIM_E01")
    freeze(root)
    audit_annotation(root)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--task",type=Path,required=True)
    main(p.parse_args().task.resolve(strict=True))
