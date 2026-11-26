"""Plot the sealed simulation-derived static appearance matrix without new inference."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.ticker import PercentFormatter
import numpy as np
from PIL import Image


BACKGROUND = "#f7f8fa"
INK = "#182b3a"
MUTED = "#4d6273"
ACCENT = "#087f73"
RULE = "#dce3e9"
STATES = {
    "D0": "PILOT-02 start",
    "D1": "Anchor candidate 01",
    "D2": "Anchor candidate 02",
}
COLORS = {"D0": "#007e77", "D1": "#3859b8", "D2": "#a34c12"}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def require(ok, why):
    if not ok:
        raise ValueError(why)


def file_reference(root, path):
    return {"path": path.relative_to(root).as_posix(), "sha256": digest(path)}


def verified(root, reference):
    path = (root / reference["path"]).resolve(strict=True)
    require(root in path.parents and digest(path) == reference["sha256"],
            f"Input checksum mismatch for {reference['path']}")
    return path


def load_matrix(root):
    protocol_path = root / "configs/protocol.json"
    receipt_path = root / "supervision/matrix/score_receipt.json"
    pred_receipt_path = root / "diagnostics/prediction/prediction_receipt.json"
    pairs_path = root / "supervision/matrix/paired_comparisons.json"
    model_path = root / "models/frozen_scene/model.xml"
    protocol, receipt = read(protocol_path), read(receipt_path)
    require(receipt["status"] == "MATRIX_SCORE_PASS"
            and receipt["protocol_sha256"] == digest(protocol_path)
            and receipt["prediction_receipt_sha256"] == digest(pred_receipt_path)
            and receipt["new_mj_steps"] == 0
            and digest(model_path) == protocol["physical_protocol"]["model_sha256"],
            "The sealed static matrix or physical model failed verification")
    index = verified(root, receipt["scored_index"])
    rows = [json.loads(line) for line in index.read_text(encoding="utf-8").splitlines()]
    pairs = read(pairs_path)
    require([row["cell_id"] for row in rows] == [cell["cell_id"] for cell in protocol["cells"]]
            and len(rows) == receipt["cell_count"]
            and len(pairs) == receipt["pair_count"],
            "Matrix IDs or counts differ from the frozen protocol")
    for row in rows:
        for key in ("source_state", "appearance_config", "rgb", "depth",
                    "offline_visible_mask", "offline_projected_mask", "predicted_mask"):
            if row[key]:
                verified(root, row[key])
        require(row["model_sha256"] == protocol["physical_protocol"]["model_sha256"]
                and row["scope"] == "STATIC_DIAGNOSTIC_ZERO_STEP"
                and row["supervision_after_prediction_sealed"]
                and row["offline_rgb_reproduced"] and row["offline_depth_reproduced"],
                "Plot input contains an unverified cell")
    by_id = {r["cell_id"]: r for r in rows}
    for pair in pairs:
        a, b = by_id[pair["cell_a"]], by_id[pair["cell_b"]]
        require(a["state_id"] == b["state_id"] == pair["state_id"]
                and a["detection_status"] == pair["status_a"]
                and b["detection_status"] == pair["status_b"]
                and a["mask_iou"] == pair["mask_iou_a"]
                and b["mask_iou"] == pair["mask_iou_b"],
                "Paired comparison is inconsistent with the sealed matrix")
    inputs = [file_reference(root, p) for p in
              (protocol_path, receipt_path, pred_receipt_path, index, pairs_path, model_path)]
    return protocol, rows, pairs, inputs


def status(row):
    if row["qualified_static_anchor"]:
        return "Qualified"
    if row["detection_status"] == "no_detection":
        return "Miss"
    if row["accepted_detector_anchor"]:
        return "Offline IoU failed"
    return "Failed depth / quality"


def confidence(row):
    return row["detector"]["confidence"] if row["detector"] else None


def cell_csv(path, rows):
    values = []
    for r in rows:
        exposure = {field: r[field] for field in (
            "cell_id", "state_id", "condition_id", "source_group_id", "source_run_id",
            "source_step", "simulation_time_s", "exposure_id", "model_sha256",
            "renderer_sha256", "appearance_config_sha256", "detection_status",
            "accepted_detector_anchor", "qualified_static_anchor", "mask_iou",
            "fov_coverage", "fov_truncated", "projected_pixels_in_frame",
            "visible_pixels_in_frame", "occluded_pixels_in_frame")}
        exposure.update(status_label=status(r), confidence=confidence(r),
                        predicted_depth_valid_ratio=(r["prediction_depth"]["valid_depth_ratio"]
                                                     if r["prediction_depth"] else None),
                        in_frame_visible_ratio=r["visible_pixels_in_frame"] / r["projected_pixels_in_frame"],
                        rgba=json.dumps(r["rgba"]), scope="simulation-derived static diagnostic")
        for key in ("source_state", "appearance_config", "rgb", "depth",
                    "predicted_mask", "offline_visible_mask", "offline_projected_mask"):
            for field in ("path", "sha256"):
                exposure[f"{key}_{field}"] = r[key][field] if r[key] else None
        values.append(exposure)
    table(path, values)


def table(path, rows):
    with path.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def header(fig, title, detail):
    fig.text(0.065, 0.961, title, fontsize=22, weight="bold", color=INK, va="top")
    fig.text(0.066, 0.907, detail, fontsize=11, color=MUTED, va="top")


def treatments(protocol):
    return {c["id"]: ("Black" if c["rgba"][:3] == [0, 0, 0] else "Gray")
            + f"  |  α = {c['rgba'][3]:.2f}" for c in protocol["conditions"]}


def grid(root, protocol, rows):
    conditions = treatments(protocol)
    fig, axs = plt.subplots(3, len(conditions), figsize=(13.6, 8.8), facecolor=BACKGROUND)
    fig.subplots_adjust(left=.127, right=.966, top=.848, bottom=.085, wspace=.085, hspace=.25)
    header(fig, "Wrist-camera appearance comparison",
           "Original wrist RGB at three frozen states   ·   Only the rendered worktop appearance varies")
    for ax, r in zip(axs.flat, rows):
        with Image.open(root / r["rgb"]["path"]) as image:
            ax.imshow(np.asarray(image.convert("RGB")), interpolation="nearest")
        ax.set_axis_off()
        if r["state_id"] == "D0":
            ax.set_title(r["condition_id"] + "   " + conditions[r["condition_id"]], color=INK,
                         fontsize=12, weight="bold", pad=8)
        if r["condition_id"] == "A":
            ax.text(-.085, .57, r["state_id"], color=INK, fontsize=14, transform=ax.transAxes,
                    ha="right", va="center", weight="bold")
            ax.text(-.085, .46, STATES[r["state_id"]].replace(" ", "\n", 1),
                    color=MUTED, fontsize=8, transform=ax.transAxes, ha="right", va="top")
        accepted = r["qualified_static_anchor"]
        label = "Qualified   •   " + f"{confidence(r):.3f}" if accepted else status(r)
        ax.text(.02, -.07, label, transform=ax.transAxes, va="top", ha="left", fontsize=10,
                color=ACCENT if accepted else MUTED, weight="bold" if accepted else "normal")
    fig.text(.127, .021, "Simulation-derived   ·   12 static renders   ·   3 recorded states   ·   1 shared physical source group   ·   0 new integration steps",
             fontsize=9, color=MUTED)
    return fig


def axis_style(ax):
    ax.set_facecolor("white")
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.spines["left"].set_color(RULE)
    ax.spines["bottom"].set_color(RULE)
    ax.tick_params(color=RULE, labelcolor=MUTED, labelsize=9)


def metric(ax, rows, conditions, field, title, gate, show_legend):
    axis_style(ax)
    ax.axhspan(-.19, .02, color="#edf1f5", zorder=0)
    ax.axhline(gate, color="#8796a3", linestyle=(0,(3,2)), lw=1, zorder=1)
    ax.text(len(conditions) - .61, gate + .019, f"Gate {gate:.2f}", ha="right",
            va="bottom", fontsize=8, color=MUTED)
    locations = {condition: i for i, condition in enumerate(conditions)}
    for i, (state, color) in enumerate(COLORS.items()):
        offset = (i - 1) * .105
        for r in rows:
            if r["state_id"] != state:
                continue
            val = field(r)
            x = locations[r["condition_id"]] + offset
            if val is None:
                ax.scatter(x, -.078, s=29, marker="x", color=color, linewidth=1.3)
            else:
                ax.scatter(x, val, s=52, color=color, edgecolor="white", linewidth=.7, zorder=3)
        if show_legend:
            ax.scatter([], [], color=color, label=state, s=42)
    ax.set(xlim=(-.45, len(conditions)-.55), ylim=(-.16, 1.035),
           xticks=range(len(conditions)), xticklabels=list(conditions),
           yticks=[-.078,.25,.50,.75,1], yticklabels=["Missing",".25",".50",".75","1.00"])
    ax.set_title(title, fontsize=13, loc="left", weight="bold", color=INK)
    ax.grid(axis="y", color=RULE, lw=.65, zorder=0)
    if show_legend:
        ax.legend(loc="center left", bbox_to_anchor=(0, .21), ncol=3, frameon=False,
                  fontsize=9, borderaxespad=.15, labelcolor=MUTED)


def paired_panel(ax, rows, protocol):
    by_key = {(r["state_id"], r["condition_id"]): r for r in rows}
    ax.set_axis_off()
    ax.set_title("Frozen paired contrasts", fontsize=13, loc="left", weight="bold", color=INK)
    contrasts = protocol["paired_contrasts"]
    values = [[f"{status(by_key[state, c['before']])} → {status(by_key[state, c['after']])}"
               for state in STATES] for c in contrasts]
    labels = [[label.replace(" → ", " →\n") if len(label) > 17 else label
               for label in line] for line in values]
    names = [f"{c['before']} → {c['after']}   {c['factor']}" for c in contrasts]
    grid = ax.table(cellText=labels, rowLabels=names, colLabels=list(STATES), cellLoc="center",
                    rowLoc="left", bbox=[.22, .15, .77, .72])
    grid.auto_set_font_size(False)
    grid.set_fontsize(9)
    for (row_index, column), cell in grid.get_celld().items():
        cell.set_edgecolor(RULE)
        cell.set_linewidth(.75)
        cell.set_facecolor("#eef2f5" if row_index == 0 or column == -1 else "white")
        cell.set_text_props(color=INK if row_index == 0 or column == -1 else MUTED,
                            weight="bold" if row_index == 0 else "normal")
        if row_index and column >= 0 and values[row_index - 1][column] == "Miss → Qualified":
            cell.set_facecolor("#deefe7")
            cell.set_text_props(color="#13664c")
        if row_index and column >= 0 and values[row_index - 1][column] == "Qualified → Miss":
            cell.set_facecolor("#f9e7db")
            cell.set_text_props(color="#863f19")


def geometry(ax, rows):
    axis_style(ax)
    baseline = [r for r in rows if r["condition_id"] == "A"]
    x = np.arange(len(baseline))
    fov = [r["fov_coverage"] for r in baseline]
    ratio = [r["visible_pixels_in_frame"] / r["projected_pixels_in_frame"] for r in baseline]
    ax.bar(x-.16, fov, .27, color="#376c9c", label="Full projection inside frame")
    ax.bar(x+.16, ratio, .27, color="#8dbabc", label="Visible share inside frame")
    ax.set(ylim=(0,1.16), xticks=x, xticklabels=[r["state_id"] for r in baseline])
    ax.yaxis.set_major_formatter(PercentFormatter(1, decimals=0))
    ax.set_title("Offline geometric coverage", fontsize=13, loc="left", weight="bold", color=INK)
    ax.grid(axis="y", color=RULE, lw=.65, zorder=0)
    ax.set_axisbelow(True)
    for i, (f, r) in enumerate(zip(fov, ratio)):
        ax.text(i-.16, f-.06, f"{f:.0%}", ha="center", va="center", color="white", fontsize=9)
        ax.text(i+.16, r-.06, f"{r:.2%}", ha="center", va="center", color=INK, fontsize=8)
    ax.legend(loc="upper center", bbox_to_anchor=(.5,.99), frameon=False,
              labelcolor=INK, fontsize=8, ncol=2)


def quality(protocol, rows, pairs):
    fig, ax = plt.subplots(2, 2, figsize=(13.6, 8.6), facecolor=BACKGROUND,
                           gridspec_kw={"height_ratios": [1.02,1]})
    fig.subplots_adjust(left=.11, right=.95, top=.829, bottom=.106, hspace=.43, wspace=.30)
    header(fig, "Detection outcome and geometric coverage",
           "Frozen carton detector   ·   Same-state contrasts preserve camera pose and physical geometry")
    keys = treatments(protocol)
    metric(ax[0,0], rows, keys, confidence, "Detector confidence", .50, True)
    metric(ax[0,1], rows, keys, lambda r: r["mask_iou"], "Predicted mask IoU", protocol["static_iou_min"], False)
    paired_panel(ax[1,0], rows, protocol)
    geometry(ax[1,1], rows)
    depth_matches = sum(pair["depth_exact"] for pair in pairs)
    mask_matches = sum(pair["projection_mask_exact"] and pair["visibility_mask_exact"] for pair in pairs)
    fig.text(.106, .042, f"Simulation-derived   ·   Same-state matches: depth {depth_matches}/{len(pairs)}, both geometry masks {mask_matches}/{len(pairs)}.",
             fontsize=9, color=MUTED)
    fig.text(.106, .020, "Crosses mark missing outputs. The exposure count includes paired renders from one physical source group.",
             fontsize=9, color=MUTED)
    return fig


def save_plot(fig, png, pdf, title):
    with png.open("xb") as stream:
        fig.savefig(stream, dpi=240, format="png", facecolor=BACKGROUND,
                    metadata={"Title": title, "Source": "simulation-derived static appearance matrix"})
    with pdf.open("xb") as stream:
        fig.savefig(stream, format="pdf", facecolor=BACKGROUND,
                    metadata={"Title": title, "Subject": "Simulation-derived static appearance matrix",
                              "CreationDate": None, "ModDate": None})
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--output", type=Path, help="Optional separate reconstruction directory")
    args = parser.parse_args()
    root = args.root.resolve(strict=True)
    output = args.output.resolve() if args.output else root / "figures"
    script = root / "source/make_static_appearance_figures.py"
    require(script.is_file() and digest(script) == digest(Path(__file__).resolve()),
            "The executed figure script must match the archived source")
    protocol, rows, pairs, source_inputs = load_matrix(root)
    products = ("thesis_png", "thesis_pdf", "numerical_sources")
    for directory in products:
        (output / directory).mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({"font.family": "DejaVu Sans", "pdf.fonttype": 42})
    identifiers = ("F01_static_appearance_matrix", "F02_static_detection_quality")
    figures = [
        (identifiers[0], "Wrist-camera appearance comparison", grid(root, protocol, rows)),
        (identifiers[1], "Detection outcome and geometric coverage", quality(protocol, rows, pairs)),
    ]
    manifest = {
        "version": root.name,
        "scope": "simulation-derived static diagnostic",
        "physical_source_group_ids": sorted({r["source_group_id"] for r in rows}),
        "frozen_inputs": source_inputs,
        "script": file_reference(root, script),
        "command": "python3 source/make_static_appearance_figures.py --root .",
        "software": {"matplotlib": matplotlib.__version__, "numpy": np.__version__},
        "figures": [],
    }
    for ident, title, figure in figures:
        png = output / "thesis_png" / (ident + ".png")
        pdf = output / "thesis_pdf" / (ident + ".pdf")
        cells = output / "numerical_sources" / (ident + "_cells.csv")
        cell_csv(cells, rows)
        numerical = [cells]
        if ident == identifiers[1]:
            pair_path = output / "numerical_sources" / (ident + "_pairs.csv")
            table(pair_path, pairs)
            numerical.append(pair_path)
        save_plot(figure, png, pdf, title)
        manifest["figures"].append({
            "id": ident,
            "title": title,
            "png": file_reference(output, png),
            "pdf": file_reference(output, pdf),
            "numerical_sources": [file_reference(output, path) for path in numerical],
            "exposure_ids": [r["exposure_id"] for r in rows],
            "cell_ids": [r["cell_id"] for r in rows],
        })
    manifest["output_paths_relative_to"] = "figures/"
    with (output / "static_figure_manifest.json").open("x", encoding="utf-8") as stream:
        json.dump(manifest, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


if __name__ == "__main__":
    main()
