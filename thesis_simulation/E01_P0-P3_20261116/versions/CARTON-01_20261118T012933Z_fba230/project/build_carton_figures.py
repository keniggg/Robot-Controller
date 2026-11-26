"""Rebuild 10 CARTON-01 evidence figures from saved records, without inference.

Usage: python3 -B build_carton_figures.py ROOT --out NEW_EMPTY_OUTPUT
Every panel labels missing evidence. This script never writes source data.
The output directory must not exist, preserving previous figures/manifests.
"""
import argparse
import csv
import hashlib
import json
import os
import textwrap
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from PIL import Image

MODEL_SHA = '8aa5ff5112ac9912471323feaba61d3ecc955b91959233d57ba6c41857853ef6'
METADATA_TIME = datetime(2000, 1, 1, tzinfo=timezone.utc)
FONT = Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')


def configure_plotting(cache):
    # Bind font/cache writes to the explicitly chosen new output directory.
    # Import only after this is set; --help remains a read-only operation.
    global plt, Polygon, Rectangle
    cache.mkdir()
    os.environ['MPLCONFIGDIR'] = str(cache)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Rectangle
    from matplotlib.font_manager import FontProperties
    if FONT.exists():
        plt.rcParams['font.family'] = FontProperties(fname=str(FONT)).get_name()
    plt.rcParams.update({'font.size': 10, 'axes.unicode_minus': False,
                        'pdf.fonttype': 42, 'savefig.bbox': 'tight'})


class Evidence:
    def __init__(self, root, config):
        self.root = root
        self.config = config
        self.current = {}
        self.hashes = {}
        self.identities = {}
        self.missing = set()

    def path(self, value):
        if value is None:
            return None
        p = Path(value)
        return p if p.is_absolute() else self.root / p

    def record(self, value, role='data', declared=None):
        p = self.path(value)
        if p is None:
            return None
        key = str(p.resolve())
        if p.is_file():
            st = p.stat()
            identity = (st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns)
            if key in self.identities and identity != self.identities[key]:
                raise ValueError('Input changed while figures were being built: ' + key)
            self.identities[key] = identity
            if key not in self.hashes:
                self.hashes[key] = hashlib.sha256(p.read_bytes()).hexdigest()
            if declared is not None and self.hashes[key] != declared:
                raise ValueError('Input hash mismatch: ' + key)
            self.current[key] = dict(path=key, sha256=self.hashes[key], bytes=p.stat().st_size, role=role)
            return p
        self.missing.add(key)
        return None

    def json(self, value, default=None):
        p = self.record(value)
        return json.loads(p.read_text()) if p else default

    def records(self, value):
        data = self.json(value, [])
        if isinstance(data, list):
            return data
        if isinstance(data, dict):
            for key in ['records', 'rows', 'predictions', 'samples']:
                if isinstance(data.get(key), list):
                    return data[key]
        raise ValueError('Unsupported record schema: ' + str(value))

    def find(self, key, patterns):
        if key in self.config:
            return self.path(self.config[key])
        for pattern in patterns:
            matches = sorted(self.root.glob(pattern))
            if matches:
                return matches[0]
        return None

    def image(self, row, field='rgb_path'):
        p = self.record(row.get(field), 'input_rgb' if field == 'rgb_path' else field,
                        row.get('input_sha256') if field == 'rgb_path' else None)
        if p:
            return np.asarray(Image.open(p).convert('RGB'))
        return None

    def array(self, row, field):
        p = self.record(row.get(field), field)
        if p:
            return np.load(p, allow_pickle=False)
        return None


def unavailable(ax, reason='unavailable: no saved evidence'):
    ax.set_axis_off()
    ax.text(.5, .5, '\n'.join(textwrap.wrap(reason, 38)), ha='center', va='center', transform=ax.transAxes,
            color='#8c4a25', bbox=dict(facecolor='#fff5e6', edgecolor='#d6b58a', pad=10))


def image_panel(ev, ax, row, title, masks=False, corners=None, bbox=False, projected=None):
    if not row:
        unavailable(ax)
        return
    image = ev.image(row)
    if image is None:
        unavailable(ax, 'unavailable: RGB file missing')
        return
    ax.imshow(image)
    if masks:
        for field, color in [('target_mask_path', '#00d7ee'), ('predicted_mask_path', '#ff9f21')]:
            mask = ev.array(row, field)
            if mask is not None and mask.any():
                ax.contour(mask.astype(float), levels=[.5], colors=[color], linewidths=1.2)
        target = ev.array(row, 'target_mask_path')
        if target is not None and not target.any():
            ax.text(.02, .03, '理想目标域为空；无法评价代理IoU', color='white',
                    bbox=dict(facecolor='#873d26', alpha=.85), transform=ax.transAxes, fontsize=8)
    if corners is not None:
        ax.add_patch(Polygon(corners, closed=True, fill=False, color='#ff35ce', lw=1.8))
        for i, xy in enumerate(corners):
            ax.text(*xy, str(i + 1), color='yellow', fontsize=9)
    if projected is not None:
        ax.add_patch(Polygon(projected, closed=True, fill=False, color='#00d7ee', lw=1.4, linestyle='--'))
    if bbox:
        mask = ev.array(row, 'target_mask_path')
        if mask is not None and mask.any():
            yy, xx = np.nonzero(mask)
            ax.add_patch(Rectangle((xx.min(), yy.min()), xx.max()-xx.min()+1, yy.max()-yy.min()+1,
                                   fill=False, color='#00d7ee', lw=1.7))
        else:
            ax.text(.02, .03, 'unavailable: 无理想目标bbox', color='white',
                    bbox=dict(facecolor='#873d26', alpha=.85), transform=ax.transAxes, fontsize=8)
    ax.set_title(title, fontsize=10)
    ax.set_xlim(-.5, image.shape[1]-.5)
    ax.set_ylim(image.shape[0]-.5, -.5)
    ax.set_axis_off()


def first_by_burst(rows):
    ans = []
    for burst in sorted({r.get('burst', 'unknown') for r in rows}):
        candidates = [r for r in rows if r.get('burst', 'unknown') == burst]
        ans.append(sorted(candidates, key=lambda r: r.get('frame_id', ''))[0])
    return ans


def rate_panel(ax, rows, key='group'):
    groups = defaultdict(list)
    for r in rows:
        groups[str(r.get(key, 'unknown'))].append(r)
    if not groups:
        unavailable(ax)
        return
    labels, values = [], []
    for k, rs in sorted(groups.items()):
        inferred = [r for r in rs if r.get('status') in ['detected', 'no_detection']]
        n = sum(r.get('status') == 'detected' for r in inferred)
        labels.append(f'{k}\n{n}/{len(inferred)}' if inferred else f'{k}\nunavailable')
        values.append(n / len(inferred) if inferred else np.nan)
    ax.bar(np.arange(len(labels)), values, color='#307ea1')
    ax.set_xticks(np.arange(len(labels)), labels, rotation=20, ha='right', fontsize=8)
    ax.set_ylim(0, 1.12)
    ax.set_ylabel('有效掩码接收比例（有推理记录）')
    ax.set_title('输出可用性；无真实GT，非准确率')
    ax.grid(axis='y', alpha=.2)


def table_panel(ax, rows, columns, title):
    ax.set_axis_off()
    if not rows:
        unavailable(ax)
        return
    tab = ax.table(cellText=rows, colLabels=columns, cellLoc='left', loc='center')
    tab.auto_set_font_size(False)
    tab.set_fontsize(9)
    tab.scale(1, 1.8)
    for (i, _), cell in tab.get_celld().items():
        cell.set_edgecolor('#d6dde2')
        if i == 0:
            cell.set_facecolor('#e5eff5')
    ax.set_title(title)


def pick_groups(rows, prefixes):
    return [r for r in rows if any(str(r.get('group', '')).startswith(p) for p in prefixes)]


def condition_title(row):
    c = row.get('condition', '')
    if isinstance(c, dict):
        c = ', '.join(f'{k}={v}' for k, v in c.items())
    if isinstance(row.get('condition'), dict):
        c = '; '.join(f'{k}={row["condition"][k]}' for k in ['view', 'light', 'texture'] if k in row['condition'])
    conf = row.get('confidence')
    conf = f'{conf:.3f}' if isinstance(conf, (float, int)) else 'unavailable'
    return f"{row.get('sample_id', row.get('group', '?'))}\n{str(c)[:68]} | {row.get('status', 'unavailable')} | conf={conf}"


class Figures:
    def __init__(self, root, out, config):
        self.ev = Evidence(root, config)
        self.root = root
        self.out = out
        self.entries = []
        self.lineage = []
        self.real_path = root/'datasets/carton_predictions/real/predictions.json'
        self.index_path = self.ev.find('simulation_index', ['datasets/carton_sim_v3/index.json', 'datasets/carton_sim_v2/index.json', 'datasets/carton_sim/index.json'])
        default_predictions = ('simulation_v3' if self.index_path and self.index_path.parent.name == 'carton_sim_v3' else 'simulation')
        self.sim_path = self.ev.path(config.get('simulation_predictions', f'datasets/carton_predictions/{default_predictions}/predictions.json'))
        self.summary_path = self.ev.path(config.get('summary', 'results/yolo_domain_comparison/summary.json'))
        self.geom_cfg_path = self.ev.find('geometry_config', ['results/geometry/geometry_config.json', 'geometry/**/geometry_config.json', '**/geometry_config.json'])
        self.geom_sum_path = self.ev.find('geometry_summary', ['results/geometry/geometry_summary.json', 'geometry/**/geometry_summary.json', '**/geometry_summary.json'])
        self.surface_path = self.ev.find('g0_manifest', ['project/carton_static_render_v3/provenance.json', 'project/carton_static_render_v2/provenance.json', 'project/carton_static_render/provenance.json', 'models/**/g0_surface_manifest.json', '**/g0_surface_manifest.json'])
        self.camera_path = self.ev.find('camera_evidence', ['results/carton_correspondence/camera_evidence.json'])
        self.model_source_path = self.ev.find('model_source', ['results/model_source/model_source_audit.json'])
        self.global_files = [Path(__file__).resolve(), self.root/'documentation/任务原文.txt',
                             self.root/'storage_binding.json']
        self.global_files += sorted(self.root.glob('project/*.py'))
        self.global_files += sorted(self.root.glob('configs/**/*'))
        self.global_files += sorted(self.root.glob('config/**/*'))
        self.global_files += [self.real_path.parent/'runtime.json', self.sim_path.parent/'runtime.json']
        self.global_files += sorted(self.root.glob('source_snapshot/*.py'))
        if self.surface_path:
            self.global_files += sorted(self.surface_path.parent.glob('*.json'))
        self.model = self.root.parent.parent/'source_snapshot/active_worktree/carton_segment_model/best.pt'
        self.global_files += [self.model]

    def begin(self):
        self.ev.current = {}
        self.ev.missing = set()
        for p in self.global_files:
            if p.is_file():
                self.ev.record(p, 'code_or_configuration')
        self.ev.record(self.model, 'frozen_model', MODEL_SHA)
        self.real = self.ev.records(self.real_path)
        predictions = self.ev.records(self.sim_path)
        self.index = self.ev.records(self.index_path) if self.index_path else []
        predicted = {r['sample_id']: r for r in predictions}
        self.sim = []
        for r in self.index:
            pred = predicted.pop(r['sample_id'], None)
            if pred and pred.get('rgb_path') != r.get('rgb_path'):
                raise ValueError('Prediction/index render version mismatch for ' + r['sample_id'])
            self.sim.append(pred or dict(r, render_status=r.get('status'), status='inference_unavailable'))
        self.sim.extend(predicted.values())
        self.summary = self.ev.json(self.summary_path, {})
        self.geom = self.ev.json(self.geom_cfg_path, {})
        self.geom_sum = self.ev.json(self.geom_sum_path, [])
        actual_provenance = next((r.get('provenance_path') for r in self.index if r.get('provenance_path')), None)
        provenance_path = self.surface_path if 'g0_manifest' in self.ev.config else (actual_provenance or self.surface_path)
        self.surface = self.ev.json(provenance_path, {})
        self.camera = self.ev.json(self.camera_path, {})
        self.model_source = self.ev.json(self.model_source_path, {})
        # Verify saved raw RGB provenance even when a figure only aggregates predictions.
        # Array inputs are added when actually loaded for display or derived metrics.
        for row in self.real + self.sim:
            self.ev.record(row.get('rgb_path'), 'raw_inference_input', row.get('input_sha256', row.get('rgb_sha256')))
            for f, hash_key in [('metadata_path', None), ('predicted_mask_path', None),
                                ('target_mask_path', 'target_mask_sha256'), ('depth_path', 'depth_sha256'),
                                ('diagnostics_path', None), ('provenance_path', None), ('model_path', None)]:
                self.ev.record(row.get(f), f, row.get(hash_key) if hash_key else None)
            for name, origin in row.get('origin', {}).items():
                self.ev.record(origin.get('source_path'), 'historical_source_' + name, origin.get('sha256'))

    def finish(self, fig, number, slug, title, limits):
        fig.suptitle(title, fontsize=15)
        fig.text(.5, .012, limits, ha='center', fontsize=9, color='#5a3344', wrap=True)
        fig.tight_layout(rect=(0, .055, 1, .94))
        outputs = []
        for fmt in ['png', 'pdf']:
            p = self.out/f'figure_carton_{number:02d}_{slug}.{fmt}'
            metadata = ({'Creator': 'CARTON-01 saved-data figure builder', 'Producer': 'Matplotlib',
                         'CreationDate': METADATA_TIME, 'ModDate': METADATA_TIME}
                        if fmt == 'pdf' else {'Software': 'CARTON-01 saved-data figure builder'})
            fig.savefig(p, dpi=180, metadata=metadata)
            outputs.append(dict(path=str(p.resolve()), sha256=hashlib.sha256(p.read_bytes()).hexdigest(),
                                bytes=p.stat().st_size))
        plt.close(fig)
        inputs = list(self.ev.current.values())
        fid = f'CARTON-01-F{number:02d}'
        self.entries.append(dict(figure_id=fid, title=title, outputs=outputs, inputs=inputs,
                                 missing_inputs=sorted(self.ev.missing), limitations=limits,
                                 reconstruction='Run the saved builder against the same ROOT with --out a new directory.'))
        for src in inputs:
            self.lineage.append(dict(figure_id=fid, source_path=src['path'], source_sha256=src['sha256'],
                                     source_role=src['role'], processing_script=str(Path(__file__).resolve()),
                                     processing_script_sha256=self.ev.hashes[str(Path(__file__).resolve())],
                                     model_sha256=MODEL_SHA, trial_root=str(self.root),
                                     outputs=';'.join(x['path'] for x in outputs)))

    def fig1(self):
        self.begin()
        fig, axs = plt.subplots(1, 3, figsize=(14, 4.5))
        for i, ax in enumerate(axs):
            rs = first_by_burst(self.real)
            image_panel(self.ev, ax, rs[i] if i < len(rs) else None,
                        rs[i].get('burst', '') if i < len(rs) else 'unavailable')
        self.finish(fig, 1, 'real_carton', '真实 carton 历史影像 / observed physical target',
                    '30帧来自同一场景3段短burst；外观对应不等于SKU或训练实例身份已核实。')

    def fig2(self):
        self.begin()
        fig, axs = plt.subplots(2, 2, figsize=(11, 8))
        for row, r in zip(axs, [self.real[0] if self.real else None, self.sim[0] if self.sim else None]):
            label = '真实RGB-D' if r and r.get('group') == 'A_real' else 'G0 仿真可见面代理'
            image_panel(self.ev, row[0], r, label + ' RGB')
            depth = self.ev.array(r, 'depth_path') if r else None
            if depth is None:
                unavailable(row[1], 'unavailable: saved depth')
            else:
                depth = depth.astype(float)*r.get('depth_scale_m', 1)
                valid = np.isfinite(depth)&(depth>0)&(depth<2)
                view = np.where(valid, depth, np.nan)
                vmin, vmax = (np.nanpercentile(view, [5, 95]) if valid.any() else [0, 1])
                im = row[1].imshow(view, cmap='viridis', vmin=vmin, vmax=vmax)
                fig.colorbar(im, ax=row[1], label='轴向深度 m')
                row[1].set_title(label + ' depth (each panel own color range)')
                row[1].set_axis_off()
        self.finish(fig, 2, 'rgbd', '真实与仿真 RGB-D 保存证据',
                    '仿真为理想深度；真实/仿真各自色阶。源RGB纹理自重投影属于诊断，非独立泛化验证。')

    def fig3(self):
        self.begin()
        fig, axs = plt.subplots(2, 2, figsize=(12, 9))
        rs = first_by_burst(self.real)
        for i, ax in enumerate(axs.flat[:3]):
            r = rs[i] if i < len(rs) else None
            image_panel(self.ev, ax, r, condition_title(r) if r else 'unavailable', masks=True)
        rate_panel(axs[1, 1], self.real, 'burst')
        self.finish(fig, 3, 'real_yolo', '真实 carton：冻结 YOLO 掩码与输出可用性',
                    '橙色=预测掩码；无人工分割GT。输出比例、置信度和邻帧重复性均不是真实分割准确率。')

    def fig4(self):
        self.begin()
        fig, axs = plt.subplots(1, 2, figsize=(13, 5))
        rows = pick_groups(self.sim, ['B']) or self.sim
        r = rows[0] if rows else None
        image_panel(self.ev, axs[0], r, condition_title(r) if r else 'unavailable', masks=True)
        stats = next((s for s in self.summary.get('simulated_proxy', []) if r and s.get('sample_id') == r['sample_id']), {})
        gt = self.ev.array(r, 'target_mask_path') if r else None
        truth = int(gt.sum()) if gt is not None else 'unavailable'
        table_panel(axs[1], [[r.get('status', 'unavailable') if r else 'unavailable', truth,
                             stats.get('prediction_proxy_iou', 'unavailable')]],
                    ['接收状态', '理想可见域 px', '仅仿真代理IoU'], '基线诊断（无真实IoU）')
        self.finish(fig, 4, 'simulation_yolo', 'MuJoCo carton 代理：冻结 YOLO 与理想可见域',
                    '青色=理想可见面投影；橙色=预测掩码。仅仿真可评价与该代理真值的重合，非真实D405性能。')

    def fig5(self):
        self.begin()
        fig, axs = plt.subplots(2, 2, figsize=(12, 9))
        rs = first_by_burst(self.real)
        a = next((r for r in rs if r.get('burst', '').startswith('A_')), rs[0] if rs else None)
        b = next((r for r in rs if r.get('burst', '').startswith('B_')), None)
        for ax, r, view in [(axs[0, 0], a, 'A'), (axs[0, 1], b, 'B')]:
            corners = self.geom.get('views', {}).get(view, {}).get('corners_xy')
            rendered = next((s for s in self.sim if s.get('view') == view), None)
            diag = self.ev.json(rendered.get('diagnostics_path'), {}) if rendered else {}
            errors = diag.get('corner_reprojection_errors_px')
            suffix = f'；角点差中位={np.median(errors):.2f}px' if errors else ''
            image_panel(self.ev, ax, r, view + '：人工角点(紫)/代理投影(青)' + suffix,
                        corners=corners, projected=diag.get('predicted_polygon_xy_px'))
        image_panel(self.ev, axs[1, 0], self.sim[0] if self.sim else None,
                    '仿真理想可见域 bbox（青色）', bbox=True)
        rows = []
        for r in self.geom_sum:
            if r.get('source') == 'depth_rectified_unfiltered.npy':
                vals = [r.get(k, [None, None, None])[1] for k in ['long_mm_min_median_max', 'short_mm_min_median_max', 'height_proxy_mm_min_median_max']]
                rows.append([r.get('view'), *[f'{v:.2f}' if v is not None else 'unavailable' for v in vals]])
        table_panel(axs[1, 1], rows, ['view', '长边代理 mm', '短边代理 mm', '支承面高差 mm'],
                    '条件尺度估计；未核实真实外形尺寸')
        self.finish(fig, 5, 'projection_geometry', '投影与条件几何证据',
                    '人工角点非实物分割GT；源A自重投影非独立校准，B跨视图差异保留。不计算真实IoU。短边/支承面偏差须保留。')

    def fig6(self):
        self.begin()
        fig, axs = plt.subplots(2, 3, figsize=(15, 8))
        rows = pick_groups(self.sim, ['C', 'D'])
        if len(rows) > 5:
            rows_show = [rows[i] for i in np.linspace(0, len(rows)-1, 5, dtype=int)]
        else:
            rows_show = rows
        for i, ax in enumerate(list(axs.flat)[:5]):
            r = rows_show[i] if i < len(rows_show) else None
            image_panel(self.ev, ax, r, condition_title(r) if r else '光照/纹理条件 unavailable', masks=True)
        rate_panel(axs[1, 2], rows)
        self.finish(fig, 6, 'lighting_texture', '光照与纹理敏感性 / saved static conditions',
                    'C/D条件为明确假设的受控敏感性分析；纹理来自历史RGB时存在源视角泄漏，不能归因真实D405噪声。')

    def fig7(self):
        self.begin()
        fig, axs = plt.subplots(2, 3, figsize=(15, 8))
        rows = pick_groups(self.sim, ['E'])
        show = [rows[i] for i in np.linspace(0, len(rows)-1, min(5,len(rows)), dtype=int)] if rows else []
        for i, ax in enumerate(list(axs.flat)[:5]):
            r = show[i] if i < len(show) else None
            image_panel(self.ev, ax, r, condition_title(r) if r else '视角条件 unavailable', masks=True)
        rate_panel(axs[1, 2], rows)
        self.finish(fig, 7, 'viewpoint', '视角变化与可见面外推边界',
                    '单可见面代理不含遮挡面。视角变化结果只说明该诊断代理的表现，不等于完整实物三维域一致。')

    def fig8(self):
        self.begin()
        fig, axs = plt.subplots(1, 2, figsize=(13, 5))
        prior = self.root.parent/'P3-R_20261117_161035Z_f0056b/results/vision/manifest.json'
        old = self.ev.json(prior, {})
        trials = old.get('trials', self.summary.get('old_primitive_negatives', []))
        rows = [[r.get('object_id', '?'), r.get('real_yolo_calls', r.get('calls', 'unavailable')),
                 r.get('fresh_predicted_masks', r.get('fresh_masks', 'unavailable'))] for r in trials]
        table_panel(axs[0], rows, ['历史对象', '既有YOLO调用', '有效预测掩码'], 'P3-R 旧几何负对照（引用，未重跑）')
        new = pick_groups(self.sim, ['F'])
        rate_panel(axs[1], new)
        self.finish(fig, 8, 'primitive_negative', '旧几何对象负对照与类别适用范围',
                    '历史0/177仅指原wrapper接受输出；不能重述为原始网络raw0。长方体/圆柱未被证明是训练carton类别。')

    def fig9(self):
        self.begin()
        fig, ax = plt.subplots(figsize=(13, 5.5))
        grade = self.surface.get('grade', 'unavailable')
        if isinstance(grade, str) and grade.startswith('G0'):
            grade = 'G0 静态可见面代理'
        rows = [
            ['G0', '可见面/外观代理', f'当前渲染声明：{grade}；源视角纹理诊断', '静态视觉诊断'],
            ['G1', '有尺度条件的近似几何', '人工面角点+历史深度；有条件偏差', '尺度/投影敏感性，勿当实测CAD'],
            ['G2', '准确几何来源对应', 'unavailable：无独立尺寸/CAD及完整对应证据', '完整实物几何不可宣称'],
            ['G3', '几何/外观/动力学真实标定', 'unavailable：质量/摩擦/柔顺性/接触未核实', '真实接触/抓取不可宣称'],
        ]
        table_panel(ax, rows, ['等级', '含义', '本轮证据', '适用范围'], '证据等级与允许结论')
        self.finish(fig, 9, 'evidence_grade', 'CARTON-01 证据等级与动态门槛',
                    'G0渲染代理与G1条件估计分开记载。未满足完整对象/位姿/视觉链门槛时，S0–S4动态验证保持HOLD。')

    def fig10(self):
        self.begin()
        fig, axs = plt.subplots(1, 3, figsize=(15, 5))
        merged = [dict(r, display_domain='A_real') for r in self.real] + self.sim
        rate_panel(axs[0], merged, 'group')
        for domain, color, rows in [('real', '#137c78', self.real), ('simulation', '#b66d1c', self.sim)]:
            det = [r for r in rows if r.get('status') == 'detected' and r.get('confidence') is not None]
            if det:
                axs[1].scatter([r.get('mask_pixels', 0) for r in det], [r['confidence'] for r in det],
                               s=30, label=f'{domain} n={len(det)}', alpha=.7, color=color)
        axs[1].set(xlabel='预测mask面积 px', ylabel='模型置信度', ylim=(.45, 1.02), title='输出特征；置信度非精度')
        if axs[1].collections:
            axs[1].legend()
        else:
            unavailable(axs[1], 'unavailable: accepted predictions')
        rows = []
        for domain, data in [('真实', self.real), ('仿真', self.sim)]:
            performed = [r for r in data if r.get('status') in ['detected', 'no_detection']]
            detected = [r for r in performed if r.get('status') == 'detected']
            valid = [r.get('mask_depth_valid_fraction') for r in detected if r.get('mask_depth_valid_fraction') is not None]
            rows.append([domain, f'{len(detected)}/{len(performed)}' if performed else 'unavailable', f'{np.median(valid):.3f}' if valid else 'unavailable'])
        table_panel(axs[2], rows, ['domain', '有效输出', 'mask内有效深度比例中位数'], '真实/仿真证据边界')
        self.finish(fig, 10, 'domain_difference', '真实与仿真视觉域差异：可用性与特征',
                    '不同条件非独立重复样本；真实无GT，不做真实IoU/误检率。理想仿真深度不代表D405精度或失效概率。')

    def run(self):
        self.out.mkdir(parents=True, exist_ok=False)
        configure_plotting(self.out/'.render_cache')
        for i in range(1, 11):
            getattr(self, 'fig' + str(i))()
        for path, identity in self.ev.identities.items():
            st = Path(path).stat()
            if (st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns) != identity:
                raise ValueError('Source changed before figure manifest commit: ' + path)
        manifest = dict(schema='CARTON-01-figures-v2', artifact_metadata_epoch_utc=METADATA_TIME.isoformat(),
                        source_root=str(self.root), output_root=str(self.out), figures=self.entries,
                        effective_configuration=self.ev.config,
                        selected_inputs={'simulation_index': str(self.index_path), 'simulation_predictions': str(self.sim_path),
                                         'evaluation_summary': str(self.summary_path),
                                         'geometry_config': str(self.geom_cfg_path), 'geometry_summary': str(self.geom_sum_path)},
                        metadata_policy='PNG Software is fixed; PDF CreationDate/ModDate fixed at 2000-01-01 UTC; no wall-clock metadata',
                        processing_script=str(Path(__file__).resolve()),
                        processing_script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                        output_count=20, no_inference=True)
        (self.out/'carton_figure_manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
        with (self.out/'carton_data_lineage.csv').open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(self.lineage[0]))
            w.writeheader()
            w.writerows(self.lineage)
        print(json.dumps({'figures': 10, 'outputs': 20, 'lineage_rows': len(self.lineage), 'out': str(self.out)}))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--config', type=Path, help='optional geometry_config/geometry_summary/g0_manifest overrides')
    parser.add_argument('--sim-index', type=Path, help='saved render index; default prefers v3, then v2, then v1')
    parser.add_argument('--sim-predictions', type=Path, help='saved prediction JSON for the selected render version')
    parser.add_argument('--provenance', type=Path, help='override selected render provenance')
    parser.add_argument('--summary', type=Path, help='override saved domain evaluation summary')
    args = parser.parse_args()
    config = json.loads(args.config.read_text()) if args.config else {}
    for arg, key in [('sim_index', 'simulation_index'), ('sim_predictions', 'simulation_predictions'),
                     ('provenance', 'g0_manifest'), ('summary', 'summary')]:
        value = getattr(args, arg)
        if value is not None:
            config[key] = str(value)
    root = args.root.resolve(strict=True)
    out = args.out.resolve()
    if out.exists():
        raise FileExistsError('Use a new output directory; existing figures/manifests are immutable')
    Figures(root, out, config).run()
