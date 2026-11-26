"""Render a small evidence plate; raw RGB and mapped observation files stay unchanged."""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np

from plan_roi import read, sha, write


def plot(root):
    cfg=read(root/"configs/frozen_frame_and_roi_plan.json")
    # Representative roles were selected by original frame IDs, not by mask scores.
    samples=[("view_contact_01",95),("view_contact_01",157),("right_02",74)]
    fig,axes=plt.subplots(2,3,figsize=(11,5.7),constrained_layout=True)
    x0,y0,x1,y1=cfg["roi"]["xyxy_half_open_full_raster"]
    paths=["configs/frozen_frame_and_roi_plan.json","scripts/plot_roi_evidence.py"]
    for c,(trial,fid) in enumerate(samples):
        frame=next(v for v in cfg["frames"] if v["trial"]==trial and v["frame_id"]==fid)
        p=frame["images"]["rgb_path"]["released"]
        paths.append(p)
        full=plt.imread(root/p)
        for d,branch in enumerate("AB"):
            path=f'datasets/prediction/{branch}/{frame["key"]}/trace.json'
            paths.append(path)
            obs=read(root/path)
            ax=axes[d,c]
            ax.imshow(full)
            if branch=="B":
                ax.add_patch(Rectangle((x0-.5,y0-.5),x1-x0,y1-y0,fill=False,
                                       edgecolor="#61cee9",linestyle="--",linewidth=1.4))
            if obs["mask_original"]:
                paths.append(obs["mask_original"])
                mask=np.load(root/obs["mask_original"],allow_pickle=False)
                ax.contour(mask,[.5],colors="#ffd166",linewidths=1.4)
            state="accepted" if obs["frozen_acceptance"] else "confidence rejection"
            ax.set_title(f"{branch} · {trial} #{fid} · {state}",fontsize=9,loc="left")
            ax.axis("off")
    fig.suptitle("Full-image and fixed-region results in the same source coordinates\n"
                 "Blue dashed: fixed ROI   ·   Gold: accepted prediction mask",fontsize=12)
    out=root/"results/paired_visual_evidence.png"
    if out.exists():
        raise FileExistsError(out)
    fig.savefig(out,dpi=240,facecolor="white")
    plt.close(fig)
    write(root/"results/paired_visual_evidence_source.json",{"artifact":out.relative_to(root).as_posix(),
        "sha256":sha(out),"inputs":[{"path":p,"sha256":sha(root/p)} for p in paths],
        "render_scope":"original raw RGB with ROI rectangle or actual full-raster prediction contour"})
    

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    plot(p.parse_args().root)
