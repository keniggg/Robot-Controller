from pathlib import Path
import json

import matplotlib as mpl
from matplotlib import font_manager
import matplotlib.pyplot as plt
import numpy as np

stage = Path(__file__).resolve().parent
stats = json.loads((stage / "motion_analysis.json").read_text())
data = np.load(stage / "motion_samples.npz")
font_path = "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf"
font_manager.fontManager.addfont(font_path)
mpl.rcParams.update({
    "font.family": [font_manager.FontProperties(fname=font_path).get_name(), "DejaVu Sans"],
    "axes.unicode_minus": False, "axes.spines.top": False, "axes.spines.right": False,
    "font.size": 11,
})
fig, axes = plt.subplots(1, 2, figsize=(10.6, 3.4), layout="constrained")
result = stats["duration_sec"]
panels = (
    (axes[0], 3, 73, 74, 0, "J4 · 运动途中", "相对轨迹目标写入录包（秒）"),
    (axes[1], 5, result - .7, result + .7, result, "J6 · 轨迹成功回执前后",
     "相对轨迹成功回执（秒）"),
)
for ax, axis, low, high, offset, title, xlabel in panels:
    tt, qq = data["command_t"], data["command_q"][:, axis]
    tr, qr = data["raw_t"], data["raw_q"][:, axis]
    base = int(qq[np.searchsorted(tt, low)])
    tx = (tt >= low) & (tt < high)
    rx = (tr >= low) & (tr < high)
    ax.step(tt[tx] - offset, (qq[tx] - base) * 360 / 4096, where="post",
            color="#176B93", label="SDK 已发送位置", lw=1.5, marker=".", ms=4)
    ax.plot(tr[rx] - offset, (qr[rx] - base) * 360 / 4096,
            color="#BE5836", label="原始编码器读数", lw=1.35, marker="o", ms=3.5)
    ax.set_xlim(low - offset, high - offset)
    ax.set_title(title, loc="left")
    ax.set_xlabel(xlabel)
    ax.set_ylabel("相对角度（°）")
    ax.grid(axis="y", alpha=.25)
    ax.legend(loc="best", frameon=False)
axes[1].axvline(0, color="#555555", ls="--", lw=1.2)
fig.savefig(stage / "encoder_vs_sdk.png", dpi=180)
