"""Check figures, research artifacts and source protection before final sealing."""
import argparse
import csv
from datetime import datetime, timezone
from pathlib import Path
import subprocess
from zipfile import ZipFile

from PIL import Image

from study_b import D, E01, E02A, F, P0, R, check_root, load, require, save, sha

FIGS = "sim_e02b_figure_manifest.json"
LINEAGE = "sim_e02b_data_lineage.csv"
MANIFEST = "sim_e02b_experiment_manifest.json"
REQUIRED_REPORTS = (
    "SIM-E02-B_P0状态与视觉覆盖审计.md",
    "SIM-E02-B_多接触状态与视觉可用性覆盖报告.md",
    "SIM-E02-B_动态YOLO正负例验证.md",
    "SIM-E02-B_多模态时序数据完整性报告.md",
    "SIM-E02-B_数据划分与防泄漏方案.md",
    "SIM-E02-B_SIM-E03训练准入评估.md",
)


def check_hash(root,ref):
    p=root/ref["path"]
    require(p.is_file() and sha(p)==ref["sha256"],"Artifact digest mismatch: "+str(p))
    return p


def checked_figures(root):
    main=load(root/F/"figure_index.json")
    again=load(root/R/"figure_rebuild/figure_index.json")
    require(main["images"]==again["images"]==20 and len(main["figures"])==len(again["figures"])==10,
            "Incomplete thesis output")
    lineage=[]
    for fig,rebuild in zip(main["figures"],again["figures"]):
        require(fig["figure_id"]==rebuild["figure_id"] and fig["sources"]==rebuild["sources"] and
                len(fig["outputs"])==len(rebuild["outputs"])==2,"Mismatched figure lineage")
        for out,recreated in zip(fig["outputs"],rebuild["outputs"]):
            a=check_hash(root,out)
            b=check_hash(root,recreated)
            require(a.name==b.name and out["sha256"]==recreated["sha256"],"Figure rebuild differs: "+a.name)
            for ref in fig["sources"]:
                check_hash(root,ref)
                lineage.append(dict(figure=fig["figure_id"],figure_path=out["path"],figure_sha256=out["sha256"],
                                    trials=" | ".join(fig["trials"]),source=ref["path"],source_sha256=ref["sha256"],
                                    role=" | ".join(ref["roles"]),generator="scripts/figures_b.py"))
    with (root/LINEAGE).open("x",encoding="utf-8",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=list(lineage[0]))
        writer.writeheader()
        writer.writerows(lineage)
    save(root/FIGS,dict(schema_version=1,scope="simulation-derived records",figure_count=10,Exact_SHA256_rebuilds=20,
                       entries=main["figures"],rebuild_index_sha256=sha(root/R/"figure_rebuild/figure_index.json"),
                       lineage_sha256=sha(root/LINEAGE)))


def media_indexes(root):
    receipts={}
    for folder in ("screenshots/SIM_E02_B","videos/SIM_E02_B","reports/SIM_E02_B"):
        for p in sorted((root/folder).rglob("*manifest*.json")):
            if not p.is_file():
                continue
            rel=str(p.relative_to(root))
            data=load(p)
            if "files" in data and isinstance(data["files"],dict):
                for file,digest in data["files"].items():
                    check_hash(root,dict(path=file,sha256=digest))
            elif isinstance(data.get("files"),list):
                for entry in data["files"]:
                    if isinstance(entry,dict) and {"path","sha256"}.issubset(entry):
                        check_hash(root,entry)
            receipts[rel]=sha(p)
    return receipts


def verify_viewer(root):
    folder=root/"source_snapshot/native_viewer"
    manifest=folder/"native_viewer_bundle_manifest.json"
    b=load(manifest)
    archive=check_hash(root,dict(path=b["archive"],sha256=b["archive_sha256"]))
    require(b["native_windows_execution_verified"] is False,"Windows runtime was not reachable in this session")
    for path,digest in b["source_files"].items():
        check_hash(root,dict(path=path,sha256=digest))
    with ZipFile(archive) as z:
        require(z.testzip() is None and all(not Path(name).is_absolute() and ".." not in Path(name).parts
                                            for name in z.namelist()),"Replay archive is not intact")
    shots=root/"screenshots/SIM_E02_B/native_linux_mujoco/native_screenshot_manifest.json"
    captured=0
    blank_attempts=0
    if shots.is_file():
        for frame in load(shots)["captures"]:
            require(frame["Windows_GUI_capture"] is False and frame["GUI_client_window_limited_capture"] is True,
                    "Native capture platform/scope mismatch")
            png=check_hash(root,dict(path=frame["screenshot_path"],sha256=frame["screenshot_sha256"]))
            with Image.open(png) as image:
                if all(lo==hi for lo,hi in image.convert("RGB").getextrema()):
                    blank_attempts+=1
                else:
                    captured+=1
    return dict(portable_archive=b["archive"],archive_sha256=b["archive_sha256"],
                Windows_GUI_capture=False,Ubuntu_native_capture_count=captured,blank_capture_attempts=blank_attempts,
                bundle_manifest=str(manifest.relative_to(root)))


def seal(root):
    check_root(root)
    require(not (root/"SHA256SUMS").exists(),"Existing sealed release")
    initial=load(root/"source_snapshot/protection_start.json")
    require(initial==load(root/"source_snapshot/protection_end.json"),"Protection receipts differ")
    for name in REQUIRED_REPORTS:
        require((root/"reports"/name).stat().st_size>0,"Missing report "+name)
    gate=load(root/R/"gate_assessment.json")
    require(gate["status"] in ("PASS","PARTIAL","BLOCKED") and gate["real_calibration_P0"]=="BLOCKED",
            "Invalid readiness or P0 changed")
    core=(
       R/"p0_frozen_coverage.json",R/"p1_verification.json",R/"p1_guard_revalidation.json",
       R/"vision/vision_overview.json",R/"vision/vision_independent_verification.json",
       R/"multimodal_validation.json",R/"joint_state_observation_coverage.json",
       R/"split_and_shortcut_audit.json",R/"gate_assessment.json")
    for rel in core:
        require((root/rel).is_file(),"Missing validation "+str(rel))
    viewer=verify_viewer(root)
    checked_figures(root)
    media=media_indexes(root)
    all_paths=sorted(root.rglob("*"))
    require(not any(p.is_symlink() for p in all_paths),"Symlink in release")
    inventory={str(p.relative_to(root)):sha(p) for p in all_paths if p.is_file()}
    files=inventory.copy()
    save(root/MANIFEST,dict(
         schema_version=1,release=root.name,completed_utc=datetime.now(timezone.utc).isoformat(),status=gate["status"],
         coverage_summary=gate,prior_mount=load(root/"source_snapshot/storage_binding.json"),
         frozen_history=initial["sealed_inputs"],frozen_model_reference=dict(
             path=str(E01/"models/SIM_E01/carton_nominal/model.xml"),
             sha256=sha(E01/"models/SIM_E01/carton_nominal/model.xml")),
         abstract_config=dict(path=str(E02A/"configs/abstract_tactile_v1.json"),
                              sha256=sha(E02A/"configs/abstract_tactile_v1.json")),
         calibration_version=str(P0),hardware_connected=False,training_started=False,production_changed=False,
         reports={name:files["reports/"+name] for name in REQUIRED_REPORTS},
         verification={str(k):files[str(k)] for k in core},
         figure_lineage={rel:files[rel] for rel in (FIGS,LINEAGE)},media_indexes=media,native_viewer=viewer,files=files))
    inventory[MANIFEST]=sha(root/MANIFEST)
    with (root/"SHA256SUMS").open("x",encoding="utf-8") as stream:
        stream.writelines(f"{d}  {path}\n" for path,d in sorted(inventory.items()))
    subprocess.run(["sha256sum","-c","--quiet","SHA256SUMS"],cwd=str(root),check=True)
    print(f"{gate['status']}: sealed {len(inventory)} files, 20 figure rebuilds verified.",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    seal(p.parse_args().root.resolve(strict=True))
