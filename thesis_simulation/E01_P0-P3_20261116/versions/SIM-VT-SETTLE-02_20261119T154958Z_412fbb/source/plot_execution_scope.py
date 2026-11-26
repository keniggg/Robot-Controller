#!/usr/bin/env python3
"""Draw the archived-vs-current execution comparison and the admission chain."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.patches import FancyBboxPatch

ARCHIVE = Path("audit/SETTLE-02_parent_trace_verification.json")
TRACE = Path("figures/numerical_sources/SETTLE-02_parent_motion.csv")
RECEIPT = Path("runs/execution_receipt.json")
ACCEPTANCE = Path("evaluation/acceptance.json")
STAGES = (
    ("PHYSICAL_SETTLING", "New settling", "No physical trial"),
    ("STATIONARY_SUPPORT", "Stationary support", "No qualifying trajectory"),
    ("STATE_RECONSTRUCTION", "State reconstruction", "No qualified snapshot"),
    ("ORIGINAL_GUARD_REVALIDATION", "Original guard recheck", "No restored state"),
    ("NATIVE_FCL_RECHECK", "Native FCL recheck", "No new state or receipt"),
    ("STATIC_HOLD_PILOT", "Static hold", "No original admission"),
    ("RGBD_CAPTURE", "RGB-D capture", "No new pilot"),
)
COUNTS = (
    ("new_settling_attempts", "Settling attempts"),
    ("new_physics_steps", "Integrated steps"),
    ("new_static_hold_trials", "Static hold trials"),
    ("new_rgbd_frames", "Wrist RGB-D frames"),
)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def metadata(root, rel):
    return {"path": str(rel), "sha256": digest(root / rel)}


def get(root, rel):
    return json.loads((root / rel).read_text(encoding="utf-8"))


def csv_write(path, rows):
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def plot(root, output):
    for d in ("figures/numerical_sources", "figures/thesis_png", "figures/thesis_pdf", "audit"):
        (output/d).mkdir(parents=True, exist_ok=True)
    archive, receipt, acceptance = (get(root, path) for path in (ARCHIVE, RECEIPT, ACCEPTANCE))
    # This figure construction is specific to the evidence branch where nothing ran.
    if any(type(receipt[k]) is not int or receipt[k] != 0 for k,_ in COUNTS):
        raise ValueError("Physical work occurred: require actual new trajectories, do not reuse this no-run comparison")
    if any(acceptance[k]["status"] != "BLOCKED" for k,_,_ in STAGES):
        raise ValueError("Stage execution status changed")
    with (root / TRACE).open(encoding="utf-8") as f:
        archived_rows = list(csv.DictReader(f))
    if int(archived_rows[-1]["step"]) != archive["archived_steps"]:
        raise ValueError("Archived last step does not match verification receipt")
    times = [1000 * float(r["time_s"]) for r in archived_rows]
    displacement = [1000 * float(r["vertical_down_disp_m"]) for r in archived_rows]
    plt.rcParams.update({"font.size": 11, "axes.spines.top": False, "axes.spines.right": False, "pdf.fonttype": 42, "figure.dpi": 140})
    entries = []
    def add(fig, stem, title, numeric, sources, upstream=()):
        artifacts = []
        for suffix in ("png","pdf"):
            rel = Path(f"figures/thesis_{suffix}/{stem}.{suffix}")
            meta = {"CreationDate": None, "ModDate": None} if suffix == "pdf" else {}
            fig.savefig(output / rel, dpi=300, metadata=meta)
            artifacts.append(metadata(output, rel))
        plt.close(fig)
        entries.append(dict(id=stem, title=title, scope="new execution audit; no new physics", trial_source_group="SETTLE-02 no new trial",
                            source=[metadata(root, p) for p in sources] + list(upstream), outputs=artifacts,
                            numerical_source=[metadata(root if p == TRACE else output, p) for p in numeric],
                            generator={"path": "source/plot_execution_scope.py", "sha256": digest(Path(__file__))}))

    counts = Path("figures/numerical_sources/SETTLE-02_execution_comparison.csv")
    sources = [dict(metric="preparation_attempts", archive_settle_01=1, current_settle_02=receipt["new_settling_attempts"],
                    archive_scope="single archived preparation recorded in verified trace", current_scope="actual execution receipt"),
               dict(metric="physical_integration_steps", archive_settle_01=archive["archived_steps"], current_settle_02=receipt["new_physics_steps"],
                    archive_scope="integrated steps in verified trajectory", current_scope="actual execution receipt"),
               dict(metric="new_static_hold_trials", archive_settle_01="", current_settle_02=receipt["new_static_hold_trials"],
                    archive_scope="outside archived preparation trace", current_scope="actual execution receipt"),
               dict(metric="new_rgbd_frames", archive_settle_01="", current_settle_02=receipt["new_rgbd_frames"],
                    archive_scope="outside archived preparation trace", current_scope="actual execution receipt")]
    csv_write(output / counts, sources)
    f, (ax, card) = plt.subplots(1, 2, figsize=(9.2,3.6), layout="constrained", width_ratios=[1.25, 1])
    f.suptitle("Archived physical trace and SETTLE-02 execution scope", fontsize=13)
    ax.plot(times, displacement,"o-",color="#14668b",ms=3)
    ax.axvline(times[-1], color="#a94442", lw=1, ls="--")
    ax.set(title=f"SETTLE-01 | {archive['archived_steps']} integrated steps",
           xlabel="Archived simulation time (ms)",ylabel="Vertical displacement (mm)")
    ax.grid(alpha=.20)
    ax.annotate("Original guard stop", xy=(times[-1],displacement[-1]), xytext=(times[-1]-14,displacement[-1]-.075),
                arrowprops=dict(arrowstyle="-", color="#a94442"), color="#8a3c39",fontsize=9)
    card.set_axis_off()
    card.add_patch(FancyBboxPatch((.04,.03),.92,.92, transform=card.transAxes,
                                 boxstyle="round,pad=0.02",facecolor="#f5f6f8",edgecolor="#cbd1d8"))
    card.text(.08,.86,"SETTLE-02 | execution receipt",color="#232b35",fontweight="semibold",transform=card.transAxes)
    for i,(key,label) in enumerate(COUNTS):
        ypos = .69-i*.14
        card.text(.12,ypos,label,color="#394451",transform=card.transAxes)
        card.text(.87,ypos,str(receipt[key]),color="#394451",ha="right",fontweight="semibold",transform=card.transAxes)
    card.text(.12,.105,"No new physical trajectory",color="#8a3c39",fontsize=9,transform=card.transAxes)
    add(f,"SETTLE-02_execution_comparison","Archived physical steps vs recorded absence of new execution",(counts,TRACE),
        (ARCHIVE,TRACE,RECEIPT), archive["sources"])

    chain = Path("figures/numerical_sources/SETTLE-02_admission_chain.csv")
    rows = [dict(order=i + 1, acceptance_id=key, status=acceptance[key]["status"], execution_state="NOT_RUN",
                 reason=acceptance[key]["reason"], physical_evidence="NONE_NEW") for i,(key,_,_) in enumerate(STAGES)]
    csv_write(output / chain, rows)
    f, ax = plt.subplots(figsize=(8.6,4.7),layout="constrained")
    f.suptitle("SETTLE-02 | admission chain")
    ax.set(xlim=(0,1),ylim=(0,len(STAGES)+.24))
    ax.set_axis_off()
    for i,((key,label,note),row) in enumerate(zip(STAGES,rows)):
        y = len(STAGES)-i-.55
        color = "#934744" if i==0 else "#647381"
        if i<len(STAGES)-1:
            ax.plot([.042,.042],[y-1,y],lw=1,color="#afb8c1",zorder=1)
        ax.scatter(.042,y,s=30,color=color,zorder=2)
        ax.text(.078,y,label,va="center",color="#292e34",fontweight="semibold")
        ax.text(.45,y,note,va="center",color="#394451")
        ax.text(.975,y,f"{row['status']} / NOT RUN",va="center",ha="right",color=color,fontsize=9)
    ax.text(.081,.02,"No failed restoration, FCL query, or hold was observed; those stages were not entered.",fontsize=9,color="#394451")
    add(f,"SETTLE-02_admission_chain","Restoration, original guards and new native FCL: stages not executed",(chain,),
        (ACCEPTANCE,RECEIPT))
    (output/"audit/SETTLE-02_execution_figure_entries.json").write_text(json.dumps(entries,ensure_ascii=False,indent=2)+"\n",encoding="utf-8")

if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("--root", type=Path, required=True, help="Read-only sources in the complete SETTLE-02 version")
    cli.add_argument("--output", type=Path, required=True, help="Destination for rebuilt plots, tables and figure provenance")
    args = cli.parse_args()
    plot(args.root, args.output)
