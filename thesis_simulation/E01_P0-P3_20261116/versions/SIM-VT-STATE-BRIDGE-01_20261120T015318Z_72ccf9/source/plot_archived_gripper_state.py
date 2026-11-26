#!/usr/bin/env python3
"""Plot the archived SETTLE-03 qpos and CAD aperture records; integrate nothing."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

ARCHIVE = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-VT-SETTLE-03_20261119T161332Z_970a5b")
TRACE = ARCHIVE / "characterization/physical/trajectory.jsonl"
RESULT = ARCHIVE / "characterization/physical/settling_result.json"
SOURCE_HASHES = (
    "d41ee1ea50f78ba8eb3fcd429ab3d8db5e52d2bf343b51974fe789edf00e5a5f",
    "cdb13c63a4788437a6c0acbeaf060f11d429a019f3b9e3f0a0e4a674514fd593",
)
BASE = "STATE-BRIDGE-01_archived_opening_semantics"


def sha(blob):
    return hashlib.sha256(blob).hexdigest()


def report(trace, receipt, output):
    a, b = trace.read_bytes(), receipt.read_bytes()
    if (sha(a), sha(b)) != SOURCE_HASHES:
        raise ValueError("Expected immutable SETTLE-03 trace and result bytes")
    res = json.loads(b)
    rows = [json.loads(l) for l in a.splitlines()]
    if (res["steps"] != 128 or res["trajectory"]["sha256"] != sha(a)
            or len(rows) != res["steps"] + 1
            or any(row["step"] != i or abs(row["simulated_seconds"]-.002*i) > 1e-12
                   for i, row in enumerate(rows))):
        raise ValueError("Archived trajectory identity mismatch")
    csvrows = []
    for row in rows:
        q = row["robot_qpos"]
        cmd = row["actuator_position_reference"]
        if len(q) != 8 or cmd[-2:] != [-.025, .025]:
            raise ValueError("Archived bilateral labels or fixed reference mismatch")
        left, right = q[-2:]
        gap = row["opening_m"]
        csvrows.append({
            "source_step": row["step"], "simulated_seconds": row["simulated_seconds"],
            "left_qpos_m": left, "right_qpos_m": right,
            "left_minus_reference_um": (left+.025)*1e6,
            "right_minus_reference_um": (right-.025)*1e6,
            "left_outward_minus_limit_um": (-left-.025)*1e6,
            "right_outward_minus_limit_um": (right-.025)*1e6,
            "joint_coordinate_span_m": right-left, "archived_cad_aperture_m": gap,
            "joint_coordinate_span_minus_50mm_um": ((right-left)-.05)*1e6,
            "archived_cad_aperture_minus_50mm_um": (gap-.05)*1e6,
            "native_mimic_residual_um": (left+right)*1e6,
        })

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({
        "font.family": "DejaVu Sans", "font.size": 10, "axes.labelsize": 10,
        "axes.titlesize": 11, "axes.spines.top": False, "axes.spines.right": False,
        "pdf.fonttype": 42,
    })
    c_right, c_left, c_span, c_cad = "#3075AE", "#B9462D", "#725590", "#137E76"
    fig, ax = plt.subplots(2, 1, figsize=(8.0, 5.8), sharex=True)
    fig.subplots_adjust(left=.125, right=.955, bottom=.14, top=.845, hspace=.34)
    fig.text(.125, .96, "Archived settling: two slide positions and aperture",
             fontsize=15, fontweight="bold", va="top")
    fig.text(.125, .905, "MuJoCo SETTLE-03    |    Fixed references ±25 mm    |    No new steps",
             fontsize=9.5, color="#3F4B54", va="top")
    times = [1000*r["simulated_seconds"] for r in csvrows]

    def plot(axis, key, name, color):
        vals = [r[key] for r in csvrows]
        axis.plot(times, vals, color=color, label=name, linewidth=1.8)
        axis.plot(times[-1], vals[-1], color=color, marker="o", markersize=4)

    plot(ax[0], "right_outward_minus_limit_um", "Right qpos relative to +25 mm", c_right)
    plot(ax[0], "left_outward_minus_limit_um", "Left outward stroke relative to 25 mm", c_left)
    ax[0].set_ylabel("Outward minus limit (µm)")
    ax[0].set_title("A. Individual slide coordinates", loc="left", fontweight="bold")
    plot(ax[1], "joint_coordinate_span_minus_50mm_um", "Joint-coordinate span $q_R - q_L$", c_span)
    plot(ax[1], "archived_cad_aperture_minus_50mm_um", "Archived CAD aperture diagnostic", c_cad)
    ax[1].set_ylabel("Quantity minus 50 mm (µm)")
    ax[1].set_title("B. Joint span and CAD aperture are not interchangeable", loc="left", fontweight="bold")
    ax[1].set_xlabel("Archived simulation time (ms)")
    for axis in ax:
        axis.axhline(0, color="#3C4650", linestyle="--", linewidth=.9)
        axis.grid(True, axis="y", color="#DEE5EB", linewidth=.65)
        axis.legend(loc="upper right" if axis is ax[0] else "center right", frameon=True, framealpha=.93, edgecolor="none",
                    fontsize=8.6)
        axis.set_xlim(0, 265)
    fig.text(.125, .035, "Dots: step 128. +0.444 µm on the right occurred in the stored physical qpos.",
             fontsize=8.5, color="#3F4B54")
    d = output / "figures"
    files = [d/"numerical_sources"/(BASE+".csv"), d/"thesis_png"/(BASE+".png"),
             d/"thesis_pdf"/(BASE+".pdf")]
    for p in files:
        p.parent.mkdir(parents=True, exist_ok=True)
    with files[0].open("x", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, tuple(csvrows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(csvrows)
    with files[1].open("xb") as f:
        fig.savefig(f, dpi=200, format="png", metadata={"Software":"STATE-BRIDGE-01 archived evidence"})
    with files[2].open("xb") as f:
        fig.savefig(f, format="pdf", metadata={"CreationDate":None,"ModDate":None,
                    "Title":"Archived SETTLE-03 bilateral position and aperture"})
    plt.close(fig)
    refs = lambda p: {"path":str(p), "sha256":sha(Path(p).read_bytes())}
    audit = output/"audit"/"archived_gripper_plot_sources.json"
    audit.parent.mkdir(parents=True,exist_ok=True)
    with audit.open("x",encoding="utf-8",newline="\n") as f:
        json.dump({
            "scope":"archived evidence only; no new results or FCL checks",
            "inputs":[refs(trace),refs(receipt)], "outputs":[dict(refs(p), path=p.relative_to(output).as_posix()) for p in files],
            "source_group_id":rows[-1]["source_group_id"],
            "new_physics_steps":0, "archived_source_steps":[0,128],
            "endpoint":csvrows[-1],
            "generator": {"path":"source/plot_archived_gripper_state.py",
                          "sha256":sha(Path(__file__).read_bytes())},
        },f,indent=2,ensure_ascii=False,allow_nan=False)
        f.write("\n")
    print(audit)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--trace", type=Path, default=TRACE)
    p.add_argument("--receipt", type=Path, default=RESULT)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    report(args.trace, args.receipt, args.output)


if __name__ == "__main__":
    main()
