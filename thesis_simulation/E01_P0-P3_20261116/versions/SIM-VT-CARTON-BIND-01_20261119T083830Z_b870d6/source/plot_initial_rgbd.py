#!/usr/bin/env python3
"""Plot the native zero-step RGB-D archive without a new MuJoCo render."""
import argparse
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.image as image
from matplotlib import pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--release', type=Path, required=True)
    parser.add_argument('--initial-check', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    worker = args.release / 'models/worker_preflight_03'
    rows = worker/'rgbd/frames.jsonl'
    metadata = json.loads(rows.read_text())
    assert metadata['physical_step'] == 0 and metadata['sensor_accepted_for_algorithm']
    rgb = worker/metadata['rgb_lossless_path']
    depth = worker/metadata['depth_axial_m_path']
    box = json.loads(args.initial_check.read_text())['checks']['target_collision_box_footprint_xyxy_px']
    array = np.load(depth, allow_pickle=False)
    fig, axes = plt.subplots(1,2,figsize=(8.7,3.6),layout='constrained')
    axes[0].imshow(image.imread(rgb)); axes[0].set_title('Native wrist RGB')
    axes[0].add_patch(Rectangle((box[0],box[1]),box[2]-box[0],box[3]-box[1],fill=False,
                           edgecolor='#f5c548',linestyle='--',linewidth=1.5,label='Projected collision box (offline)'))
    axes[0].legend(loc='lower left',framealpha=.85,fontsize=7)
    depth_map = axes[1].imshow(array, cmap='viridis', vmin=.10,vmax=.50)
    axes[1].set_title('Native axial depth')
    fig.colorbar(depth_map,ax=axes[1],shrink=.86,extend='both',label='Depth (m)')
    for ax in axes:
        ax.set_xlim(0,653)
        ax.set_ylim(489,0)
        ax.set_xlabel('Image x (pixels)')
    axes[0].set_ylabel('Image y (pixels)')
    fig.suptitle('CARTON-BIND-01 native startup preflight  |  integration step 0',fontsize=12)
    out = args.output
    out.mkdir(exist_ok=True)
    for suffix in ['png','pdf']:
        fig.savefig(out/('CARTON_BIND_01_initial_rgbd.'+suffix),dpi=200)
    plt.close(fig)
    def source(path):
        return dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    sources = dict(rgb=source(rgb), axial_depth=source(depth), frame_index=source(rows),
                    model_sha256=metadata['model_sha256'], bbox_offline_xyxy_px=box,
                    run_id=metadata['run_id'], physical_step=0,
                    depth_display_m=[.1,.5], plotting_script=dict(path='source/plot_initial_rgbd.py',
                        sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()),
                    offline_initial_check=dict(path='results/initial_independent_check.json',
                        sha256=hashlib.sha256(args.initial_check.read_bytes()).hexdigest()),
                    products={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in out.glob('CARTON_BIND_01_initial_rgbd.*')})
    with (out/'figure_manifest.json').open('x') as stream:
        json.dump(sources,stream,ensure_ascii=False,indent=2)
        stream.write('\n')


if __name__ == '__main__':
    main()
