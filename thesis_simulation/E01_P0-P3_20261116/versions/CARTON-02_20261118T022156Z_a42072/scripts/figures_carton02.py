"""Render 12 CARTON-02 figures from stored measurements and verified predictions."""
import argparse
import csv
from datetime import datetime, timezone
import json
import os
from pathlib import Path

import cv2
import numpy as np

from scope import PRIOR, read_json, sha, verify, write_json


VIEWS = ("A", "repeat", "B")
BLUE = "#15617a"
ORANGE = "#c76c2a"
GREEN = "#16785b"
PURPLE = "#9254a2"
GRAY = "#6c7682"
FONT = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
STAMP = datetime(2000, 1, 1, tzinfo=timezone.utc)
TIME_BASE_LABEL = "相对本段首帧 / s"


def load_csv(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def corners(ax, uv, color=GREEN, label=None):
    uv = np.asarray(uv)
    loop = np.r_[uv, uv[:1]]
    ax.plot(loop[:, 0], loop[:, 1], color=color, lw=1, label=label)
    ax.scatter(*uv.T, s=12, color=color, edgecolors="white", linewidths=.3, zorder=4)


def med(values):
    return float(np.median(values)) if values else None


def finite(values):
    return [float(x) for x in values if x not in ("", None)]


def box(ax, points, margins, shape):
    xy = np.asarray(points)
    y, x = shape[:2]
    lo = np.maximum(xy.min(axis=0) - margins, 0)
    hi = np.minimum(xy.max(axis=0) + margins, [x, y])
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(hi[1], lo[1])
    ax.set_axis_off()


class Figures:
    def __init__(self, root, out, primary):
        self.root = root
        self.out = out
        self.primary = primary
        self.raw_reports = root / "results"
        self.historical = read_json(PRIOR / "datasets/carton_real/index.json")
        self.pred_path = PRIOR / "datasets/carton_predictions/real/predictions.json"
        self.pred = {(row["burst"].split("_", 1)[0], row["frame_id"]): row for row in read_json(self.pred_path)}
        self.data = {(row["burst"].split("_", 1)[0], row["frame_id"]): row for row in self.historical}
        self.config = read_json(root / "figures/source/plot_config.json")
        self.stage = self.result("failure_cases/b_detector_stage.json")
        self.track_path = self.raw_reports / "tracking/frame_metrics.csv"
        self.track = load_csv(self.track_path)
        self.frame_path = self.raw_reports / "cross_view/geometry_frames.json"
        self.geom = read_json(self.frame_path)
        if isinstance(self.geom, dict):
            self.geom = self.geom["rows"]
        self.residual_path = self.raw_reports / "reprojection/residual_vectors.csv"
        self.residual = load_csv(self.residual_path)
        self.default_refs = {}
        self.entries = []
        self.lineage = []
        self.roles = {}

    def result(self, rel):
        return read_json(self.raw_reports / rel)

    def use(self, path, role):
        p = Path(path).resolve(strict=True)
        self.roles.setdefault(str(p), set()).add(role)
        if str(p) not in self.default_refs:
            self.default_refs[str(p)] = sha(p)
        return p

    def image(self, view, frame="000000"):
        row = self.data[view, frame]
        p = self.use(PRIOR / row["rgb_path"], "frozen rectified RGB")
        src = row["origin"]["rgb.png"]["source_path"]
        self.use(src, "original rectified RGB")
        return cv2.cvtColor(cv2.imread(str(p)), cv2.COLOR_BGR2RGB)

    def depth(self, view, frame="000000", domain="rectified"):
        row = self.data[view, frame]
        if domain == "rectified":
            p = self.use(PRIOR / row["depth_path"], "frozen rectified depth")
            self.use(row["origin"]["depth_rectified_unfiltered.npy"]["source_path"], "original rectified depth")
        else:
            names = {"native": "depth_native.npy", "aligned": "depth_aligned_unfiltered.npy",
                     "processed": "depth_processed.npy"}
            parent = Path(row["origin"]["rgb.png"]["source_path"]).parent
            p = self.use(parent / names[domain], f"original {domain} depth")
        z = np.load(p, allow_pickle=False) * row["depth_scale_m"]
        return np.where((z >= .03) & (z <= 2), z, np.nan)

    def predicted(self, view, frame):
        row = self.pred[view, frame]
        p = row["predicted_mask_path"]
        if p is None:
            return None
        return np.load(self.use(PRIOR / p, "frozen predicted mask"), allow_pickle=False)

    def input_for(self, view, frame="000000"):
        row = self.data[view, frame]
        return self.use(Path(row["origin"]["rgb.png"]["source_path"]).parent / "metadata.json", "original image and TF metadata")

    def get_geom(self, view, frame="000000", rect=True):
        rows = [a for a in self.geom if a["view"] == view and str(a["frame_id"]).zfill(6) == frame]
        return next(a for a in rows if ("rect" if rect else "native") in a["depth_domain"])

    def get_corners(self, view):
        self.use(self.frame_path, "conditional geometry per frame")
        return np.array(self.get_geom(view)["corners_px"], dtype=float)

    def tracking(self, view):
        self.use(self.track_path, "static tracker per-frame metrics")
        return [row for row in self.track if row["view"] == view]

    def full_inputs(self, views, roles):
        for view in views:
            for idx in range(10):
                frame = str(idx).zfill(6)
                row = self.data[view, frame]
                original = Path(row["origin"]["rgb.png"]["source_path"]).parent
                for name in roles:
                    self.use(original / name, "calculation input from original frame")

    def image_axes(self, ax, view, frame="000000", crop=False, pts=None, margin=12):
        rgb = self.image(view, frame)
        ax.imshow(rgb)
        ax.set_axis_off()
        if crop:
            box(ax, pts if pts is not None else self.get_corners(view), margin, rgb.shape)
        return rgb.shape

    def fig1(self):
        fig, axes = plt.subplots(2, 3, figsize=(12.5, 7))
        depth_images = []
        for j, view in enumerate(VIEWS):
            ax = axes[0, j]
            self.image_axes(ax, view)
            ax.set_title(view + " · 第 0 帧")
            ax = axes[1, j]
            depth_images.append(ax.imshow(self.depth(view), cmap="viridis", vmin=.14, vmax=.32))
            ax.set_axis_off()
        fig.colorbar(depth_images[-1], ax=axes[1].tolist(), shrink=.82, label="光轴深度 / m")
        return fig, "RGB-D 对照", "每列来自独立静止片段。深度为对齐后矫正、未滤波的实采值。色标统一为 0.14–0.32 m。"

    def fig2(self):
        fig, axes = plt.subplots(2, 4, figsize=(14.5, 7.3))
        for j, domain in enumerate(("native", "aligned", "rectified", "processed")):
            ax = axes[0, j]
            z = self.depth("B", domain=domain)
            ax.imshow(z, cmap="viridis", vmin=.14, vmax=.32)
            ax.set_title(f"B · {domain} {z.shape[1]}×{z.shape[0]}")
            ax.set_axis_off()
        self.use(self.raw_reports / "camera/image_domain_support_audit.json", "camera support audit")
        for j, view in enumerate(VIEWS):
            ax = axes[1, j]
            sample_id = self.data[view, "000000"]["sample_id"]
            filename = self.use(self.raw_reports / "camera/frame_masks" / (sample_id + ".npz"), "distinct pixel support masks")
            with np.load(filename, allow_pickle=False) as archive:
                state = archive["rectified_valid"].astype("uint8")
                state[archive["rectified_structural_blank"]] = 2
                ax.imshow(state, cmap=ListedColormap(["#bc562e", "#a3d5c0", "#243b52"]), vmin=0, vmax=2)
            ax.set_title(view + " · 矫正深度各域")
            ax.set_axis_off()
        self.table(axes[1,3], ["指标","像素"], [
            ("矫正画布", "319,317"), ("深度支持域", "307,200"), ("结构性无映射", "12,117")])
        fig.legend(handles=[Patch(color=c, label=t) for c, t in [("#a3d5c0", "有效"), ("#bc562e", "支持域内缺失"), ("#243b52", "结构性无映射")]],
                   loc="lower center", bbox_to_anchor=(.5, .06), ncol=3, frameon=False)
        return fig, "深度图像域与支持域", "原生和对齐画布均为 640×480，按各自坐标定义读取。矫正画布的 12,117 个结构空位单独标识。Processed 以独立色板显示。"

    def fig3(self):
        fig, axes = plt.subplots(1, 3, figsize=(12, 5))
        for ax, view in zip(axes, VIEWS):
            uv = self.get_corners(view)
            self.image_axes(ax, view, pts=uv, crop=True, margin=20)
            corners(ax, uv, "#00d9ce")
            for i, (x, y) in enumerate(uv):
                ax.annotate(str(i), (x, y), xytext=(-4, 5), textcoords="offset points", color="white")
            ax.set_title(view)
        return fig, "候选四角与可见顶面", "点位用于离线几何。真实语义掩码和用户复核仍待完成。"

    def fig4(self):
        fig = plt.figure(figsize=(13, 4.9))
        for j, view in enumerate(VIEWS):
            ax = fig.add_subplot(1, 3, j + 1, projection="3d")
            filename = self.get_geom(view)["pointcloud_path"]
            archive = self.use(self.root / filename, "filtered and original visible-plane samples")
            with np.load(archive, allow_pickle=False) as points:
                self.scatter_plane(ax, points)
            ax.set_title(view)
            ax.set_xlabel("X / mm")
            ax.set_ylabel("Y / mm")
            ax.set_zlabel("Z / mm")
            ax.view_init(22, -62)
        self.full_inputs(VIEWS, ["depth_rectified_unfiltered.npy", "metadata.json"])
        fig.legend(handles=[Line2D([], [], marker=".", linestyle="", color=GRAY, label="过滤前"),
                            Line2D([], [], marker=".", linestyle="", color=BLUE, label="平面内点")],
                   loc="lower center", bbox_to_anchor=(.5, .055), ncol=2, frameon=False)
        return fig, "三视点的可见顶面点云", "每列点云处于该视点自身的光学坐标系。图示每隔固定步长抽取一点供显示。"

    @staticmethod
    def scatter_plane(ax, archive):
        for key, color, alpha in [("raw_roi_xyz_m", GRAY, .34), ("filtered_xyz_m", BLUE, .8)]:
            pts = archive[key] * 1000
            ax.scatter(*pts[::max(1, len(pts)//1400)].T, s=2, color=color, alpha=alpha)
        ax.set_box_aspect((1, 1, .62))

    def fig5(self):
        fig, axes = plt.subplots(1, 3, figsize=(13, 4.6))
        for view, color in [("A", BLUE), ("repeat", ORANGE)]:
            data = self.tracking(view)
            t = np.array(finite([i["time_s"] for i in data]))
            def values(key):
                return np.array([float(row[key]) if row[key] else np.nan for row in data])
            x,y = values("mask_center_x_px"), values("mask_center_y_px")
            axes[0].scatter(x,y, label=view, color=color)
            axes[1].plot(t, 1000*values("depth_median_m"), ".-", label=view, color=color)
            xyz = np.c_[values("visible_centroid_x_m"), values("visible_centroid_y_m"), values("visible_centroid_z_m")]
            d = 1000*np.linalg.norm(xyz-np.nanmedian(xyz, axis=0), axis=1)
            axes[2].plot(t,d, ".-", label=view, color=color)
        self.full_inputs(("A","repeat"), ["rgb.png","depth_rectified_unfiltered.npy","metadata.json"])
        self.use(self.pred_path, "freeze source for tracking features")
        axes[0].set(xlabel="x / px", ylabel="y / px", title="掩码中心")
        axes[0].invert_yaxis()
        axes[0].set_aspect("equal", adjustable="datalim")
        axes[1].set(xlabel=TIME_BASE_LABEL, ylabel="中位深度 / mm", title="掩码支持域深度")
        axes[2].set(xlabel=TIME_BASE_LABEL, ylabel="相对本段中位质心 / mm", title="可见面质心变化")
        for ax in axes:
            ax.legend(frameon=False)
            ax.grid(alpha=.22)
        return fig, "A 和 repeat 的静态重复性", "图中断点为当帧没有新观测。真实物体中心和完整位姿缺少独立参考。"

    def base_residual(self):
        self.use(self.residual_path, "four-corner observed-predicted residual vectors")
        return self.residual

    def fig6(self):
        fig, axes = plt.subplots(2, 2, figsize=(12, 8.2))
        for ax, view in zip(axes[0], ("A", "B")):
            ref = self.get_corners(view)
            self.image_axes(ax, view, crop=True, pts=ref, margin=30)
            corners(ax, ref, "#00d9ce", "人工候选四角")
            if view == "B":
                points = self.residual_arrays()[0]
                corners(ax, points, "#ffd000", "A 面经历史 TF 投影")
            ax.legend(loc="upper left", fontsize=8, facecolor="white", framealpha=.9)
            ax.set_title(view + (" · 源顶面" if view=="A" else " · 目标视点"))
        feature_path = self.use(self.raw_reports/"cross_view/feature_correspondence.json", "matched image features and holdout")
        features = read_json(feature_path)
        for ax, key, label in zip(axes[1], ("printed_face", "table_context"), ("包装印刷", "桌垫参照")):
            matches = features[key]["matches"]
            matches = [m for m in matches if m["split"] == "held_out"]
            b = self.image("B")
            ax.imshow(b)
            ax.set_title(label + f" · 留出 {len(matches)} 点")
            if matches:
                q = np.asarray([m["b_px"] for m in matches])
                p = np.asarray([m["plane_predicted_b_px"] if key=="printed_face" else m["predicted_b_px"] for m in matches])
                ax.scatter(*q.T, s=14, marker="x", color="#00ffff", label="B 匹配点")
                ax.scatter(*p.T, s=9, marker="o", color="#ffda28", label="由 A 的历史 TF 投影")
                box(ax, np.r_[p,q], 25, b.shape)
                ax.legend(loc="upper left", fontsize=7)
            else:
                ax.set_axis_off()
        self.input_for("A")
        self.input_for("B")
        self.depth("A")
        self.depth("B")
        return fig, "A 到 B 的跨视点几何对应", "上方为候选四角与历史投影。下方为额外特征对应，二维匹配仍不能验证完整三维位姿。"

    def residual_arrays(self):
        rows = self.base_residual()
        pred = np.array([[float(row["B_projected_x_px"]), float(row["B_projected_y_px"])] for row in rows])
        obs = np.array([[float(row["B_observed_x_px"]), float(row["B_observed_y_px"])] for row in rows])
        return pred, obs

    def fig7(self):
        fig, axes = plt.subplots(1, 2, figsize=(11.4, 5.7), gridspec_kw={"width_ratios": [1.4, 1]})
        pred, obs = self.residual_arrays()
        ax = axes[0]
        self.image_axes(ax, "B", crop=True, pts=np.r_[pred, obs], margin=16)
        corners(ax, pred, "#ffcf38", "投影")
        corners(ax, obs, "#00dcc6", "候选")
        for i, (p, q) in enumerate(zip(pred, obs)):
            ax.annotate("", xy=p, xytext=q, arrowprops=dict(arrowstyle="->", color="#fff", lw=1.7))
            ax.annotate(str(i), q, color="white", xytext=(3, 4), textcoords="offset points")
        ax.legend(loc="upper left", fontsize=8, frameon=True)
        d = pred - obs
        norm = np.linalg.norm(d, axis=1)
        axes[1].bar(np.arange(len(d))-.18, d[:,0], .36, color=BLUE, label="Δx")
        axes[1].bar(np.arange(len(d))+.18, d[:,1], .36, color=ORANGE, label="Δy")
        axes[1].plot(np.arange(len(d)), norm, "o", color=PURPLE, label="合成长度")
        axes[1].set(xticks=np.arange(len(d)), xlabel="角点编号", ylabel="像素 / px")
        axes[1].legend(frameon=False)
        axes[1].grid(axis="y", alpha=.24)
        self.input_for("A")
        self.input_for("B")
        self.depth("A")
        return fig, "B 的四角重投影残差", "箭头从观测候选点指向预测点，按原像素尺度显示。右图残差取预测减观测。"

    def fig8(self):
        fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.8))
        ss = self.use(self.raw_reports/"cross_view/geometry_summary.json", "dimensions and conditional sensitivity")
        estimates = read_json(ss)
        for dim, (ax, side, name) in enumerate(zip(axes, ("long_mm", "short_mm"), ("长边", "短边"))):
            for i, view in enumerate(VIEWS):
                for offset, domain, color, label in [(-.1,"rectified",BLUE,"矫正"),(.1,"native",ORANGE,"原生反投影")]:
                    row = next(t for t in estimates if t["view"]==view and t["depth_domain"]==domain)
                    lo, m, hi = row[side+"_min_median_max"]
                    interval = row["burst_wide_sensitivity_low_high_mm"]
                    ax.vlines(i+offset, interval[0][dim], interval[1][dim], color=color, alpha=.25,
                              linewidth=5, label="条件敏感范围" if i==0 and domain=="rectified" else None)
                    ax.errorbar(i+offset, m, [[m-lo], [hi-m]], fmt="o", capsize=3, color=color, 
                                label=label if i==0 else None)
            ax.set(title=name, ylabel="边长 / mm", xticks=range(3), xticklabels=VIEWS)
            ax.grid(axis="y", alpha=.2)
            ax.legend(frameon=False)
        self.use(self.frame_path, "frame-level conditional metric dimensions")
        self.full_inputs(VIEWS, ["depth_native.npy", "depth_rectified_unfiltered.npy", "metadata.json", "upstream_metadata.json"])
        return fig, "长短边估计与条件敏感性", "点为段内中位数，细线为段内最小和最大值，淡色范围为点选与平面扰动的条件敏感区间。"

    def fig9(self):
        fig, axs = plt.subplots(3, 10, figsize=(16.5, 6))
        self.use(self.pred_path, "saved detector availability")
        for j, view in enumerate(VIEWS):
            pts = self.get_corners(view)
            for i in range(10):
                frame=f"{i:06d}"
                ax=axs[j,i]
                self.image_axes(ax, view, frame, pts=pts, crop=True, margin=14)
                mask=self.predicted(view, frame)
                if mask is not None:
                    ax.contour(mask.astype(float), levels=[.5], colors=["#20f9dd"], linewidths=.6)
                ax.set_title(("有" if mask is not None else "无")+f" {i:02d}", fontsize=8)
            axs[j,0].text(-.08,.5,view, transform=axs[j,0].transAxes, rotation=90, ha="right", va="center")
        return fig, "逐帧 YOLO 掩码连续性", "青色曲线为真实 RGB 上的冻结预测。无表示当帧无预测。每段按各自固定图像窗口展示。"

    def fig10(self):
        fig, axes=plt.subplots(3, 1, figsize=(11.5, 7), sharex=True)
        states={"no_detection":0,"lost":1,"coasting":2,"observed":3}
        palette={"no_detection":GRAY,"lost":"#993c3b","coasting":ORANGE,"observed":GREEN}
        for ax, view in zip(axes,VIEWS):
            data = self.tracking(view)
            t=np.array(finite([r["time_s"] for r in data]))
            y=np.array([states[r["state"]] for r in data])
            ax.step(t,y,where="post",alpha=.36,color=BLUE)
            for state,i in states.items():
                ax.scatter(t[y==i],y[y==i],color=palette[state],s=25,zorder=3)
            ax.set(ylim=(-.4,3.4),yticks=list(states.values()),yticklabels=list(states),title=view)
            ax.grid(alpha=.2)
        axes[-1].set_xlabel(TIME_BASE_LABEL)
        self.full_inputs(VIEWS, ["metadata.json"])
        self.use(self.pred_path, "frozen input of each tracking series")
        return fig, "三个独立静态片段的跟踪状态", "每次采集从空状态开始。Coasting 保留内部身份和龄期，当前帧没有观测掩码。"

    def fig11(self):
        fig, axes=plt.subplots(1, 3, figsize=(13, 5))
        ax=axes[0]
        uv=self.get_corners("B")
        self.image_axes(ax, "B", crop=True, pts=uv, margin=23)
        corners(ax, uv, "#00e3bb")
        ax.set_title("B · 包装可见")
        ax=axes[1]
        z=self.depth("B")
        ax.imshow(z,cmap="viridis",vmin=.145,vmax=.18)
        box(ax,uv,23,z.shape)
        corners(ax,uv,"#ffffff")
        ax.set_title("B · 可见面深度")
        self.use(self.raw_reports / "failure_cases/b_detector_stage.json", "post-threshold box and mask count")
        b=[i for i in self.stage["rows"] if i["view"]=="B"]
        t=axes[2]
        t.axis("off")
        vals=[("冻结后候选框",f"{sum(r['box_count'] for r in b)} / {len(b)} 帧"),
              ("通过封装的检测",f"{sum(r['status']=='detected' for r in b)} / {len(b)} 帧"),
              ("关联初始化", f"{sum(r['state']!='no_detection' for r in self.tracking('B'))} / 10 帧")]
        self.table(t,["检查","结果"],vals)
        return fig, "B 视点漏检与初始化失败", "色深仅用于展示局部几何。模型阶段计数来自与原推理同配置的补充检查。"

    @staticmethod
    def table(ax, headers, rows):
        ax.set_axis_off()
        tab=ax.table(cellText=rows,colLabels=headers,cellLoc="left",colLoc="left",loc="center")
        tab.auto_set_font_size(False)
        tab.set_fontsize(10)
        tab.scale(1,2.1)
        for (i,j),cell in tab.get_celld().items():
            cell.set_edgecolor("#d6e1e8")
            cell.set_facecolor("#dcebf1" if i==0 else ("#f5f8fa" if i%2 else "white"))

    def fig12(self):
        fig, ax=plt.subplots(figsize=(13, 4.9))
        self.use(self.frame_path, "conditional per-view geometry")
        self.use(self.track_path, "static tracking outcomes")
        self.use(self.raw_reports/"camera/transform_chain.json", "TF audit status")
        self.use(self.raw_reports/"failure_cases/b_detector_stage.json", "detector stage diagnosis")
        self.base_residual()
        self.table(ax, ["能力","本轮直接证据","证据边界"], [
            ["B 几何可观测性", "RGB 可见，顶面有有效深度", "完整几何和绝对尺寸缺少参考"],
            ["B 语义可检测性", "冻结阈值下 0/10 接收", "原因仍受外观、视点等因素混杂"],
            ["静态视觉关联", "A 和 repeat 有短时关联", "B 未初始化，动态稳定性待验证"],
            ["真实几何准确性", "录得相机链可重算残差", "手眼、尺度与物体静止缺少独立参考"],
        ])
        return fig, "当前相机观测与不确定性", "几何、检测和关联各有对应证据。短时结果适用于相应历史片段。"

    def run(self):
        scripts_by_fig = self.config["analysis_scripts_by_figure"]
        for number in range(1,13):
            self.roles={}
            for path,role in [(Path(__file__),"plot builder"), (self.root/"figures/source/plot_config.json","plot configuration"),
                              (PRIOR/"datasets/carton_real/index.json","frozen real frame inventory")]:
                self.use(path,role)
            for relative in scripts_by_fig.get(str(number), []):
                self.use(self.root/relative, "upstream analysis code or configuration")
            fig,title,note=getattr(self,f"fig{number}")()
            fig.suptitle(f"图 {number}  {title}",fontsize=15, y=.96)
            fig.text(.5,.021,note,ha="center",va="bottom",fontsize=9,color="#415261",wrap=True)
            fig.subplots_adjust(left=.065,right=.954,top=.85,bottom=.15,wspace=.34,hspace=.32)
            fid=f"CARTON-02-F{number:02d}"
            name=f"figure_{number:02d}"
            output=[]
            for ext in ("png","pdf"):
                folder=self.out/("thesis_"+ext)
                folder.mkdir(exist_ok=True)
                path=folder/f"{name}.{ext}"
                metadata={"Software":"CARTON-02"} if ext=="png" else {
                    "Creator":"CARTON-02 saved-data figures","CreationDate":STAMP,"ModDate":STAMP}
                fig.savefig(path,dpi=170,bbox_inches="tight",pad_inches=.16,metadata=metadata)
                output.append({"path":str(path.relative_to(self.root)), "sha256":sha(path)})
            plt.close(fig)
            sources=[dict(path=path,sha256=self.default_refs[path],roles=sorted(roles))
                     for path,roles in sorted(self.roles.items())]
            self.entries.append({"figure_id":fid,"title":title,"note":note,"sources":sources,"outputs":output})
            for src in sources:
                self.lineage.append({"figure_id":fid,"source_path":src["path"],"source_sha256":src["sha256"],
                      "source_roles":"|".join(src["roles"]), "script":str(Path(__file__).resolve()),
                      "script_sha256":self.default_refs[str(Path(__file__).resolve())],
                      "parameters":str(self.root/"figures/source/plot_config.json"),
                      "output_paths":"|".join(o["path"] for o in output)})
        for path, digest in self.default_refs.items():
            if sha(Path(path)) != digest:
                raise ValueError("Figure source changed mid-run: "+path)
        loc=self.root if self.primary else self.out
        write_json(loc/"carton02_figure_manifest.json", {"figures":self.entries,"count":len(self.entries),
                   "outputs":sum(len(e["outputs"]) for e in self.entries),
                   "fixed_pdf_metadata_utc":STAMP.isoformat()})
        with (loc/"carton02_data_lineage.csv").open("x",newline="") as stream:
            writer=csv.DictWriter(stream,fieldnames=list(self.lineage[0]))
            writer.writeheader()
            writer.writerows(self.lineage)
        print(json.dumps({"figures":len(self.entries),"lineage_rows":len(self.lineage)}))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--primary", action="store_true")
    args=parser.parse_args()
    root=args.root.resolve(strict=True)
    verify(root)
    out=args.out.resolve()
    out.relative_to(root)
    if out != root/"figures":
        out.mkdir()
    if args.primary and any((root/name).exists() for name in ("carton02_figure_manifest.json","carton02_data_lineage.csv")):
        raise FileExistsError("Primary figure provenance already exists")
    if (out/"thesis_png").exists() or (out/"thesis_pdf").exists():
        raise FileExistsError("Figure outputs already exist")
    cache=root/"logs"/("matplotlib-"+str(os.getpid()))
    cache.mkdir()
    os.environ["MPLCONFIGDIR"]=str(cache)
    import matplotlib
    matplotlib.use("Agg")
    global plt, ListedColormap, Patch, Line2D
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Patch
    from matplotlib.lines import Line2D
    from matplotlib import font_manager
    font_manager.fontManager.addfont(str(FONT))
    font=font_manager.FontProperties(fname=FONT).get_name()
    plt.rcParams.update({"font.family":font,"axes.unicode_minus":False,"pdf.fonttype":42,"savefig.facecolor":"white"})
    Figures(root,out,args.primary).run()


if __name__=="__main__":
    main()
