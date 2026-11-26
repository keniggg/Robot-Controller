#!/usr/bin/env python3
"""Offline analysis of repeated known loads in official 60-channel CSV records.

No ROS, SDK, serial port, or production controller interfaces are imported.
Units and the load protocol come from the operator, not from CSV metadata.
"""
import argparse
import csv
import datetime
import hashlib
import json
import os
from pathlib import Path
import time

import numpy as np

from experiment_storage import select


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_record(path, address):
    channels = ['pressure_%d' % i for i in range(1, 61)]
    groups = {}
    with path.open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream)
        assert reader.fieldnames == ['timestamp', 'relative_time_sec', 'slave_address'] + channels
        for row in reader:
            key = int(row['slave_address'])
            groups.setdefault(key, []).append((float(row['relative_time_sec']),
                                               [float(row[c]) for c in channels], row['timestamp']))
    quality = {}
    for key, rows in groups.items():
        t = np.array([r[0] for r in rows])
        x = np.array([r[1] for r in rows])
        assert x.shape == (len(t), 60) and np.isfinite(x).all() and np.isfinite(t).all()
        assert (x >= 0).all() and (x < 65535).all() and (x == np.floor(x)).all()
        dt = np.diff(t)
        assert (dt > 0).all(), 'Non-increasing timestamps within a device'
        same = np.all(x[1:] == x[:-1], axis=1)
        longest = run = 1
        for identical in same:
            run = run + 1 if identical else 1
            longest = max(longest, run)
        absolute = [datetime.datetime.fromisoformat(r[2]) for r in rows]
        absolute_deltas = np.array([(v-absolute[0]).total_seconds() for v in absolute])
        clock_difference = absolute_deltas - (t-t[0])
        quality[str(key)] = dict(frames=len(t), start_sec=float(t[0]), end_sec=float(t[-1]),
                                duration_sec=float(t[-1]-t[0]), recorded_hz=float((len(t)-1)/(t[-1]-t[0])),
                                median_dt_sec=float(np.median(dt)), max_gap_sec=float(dt.max()),
                                gaps_over_50ms=int((dt > .05).sum()), gaps_over_100ms=int((dt > .1).sum()),
                                identical_adjacent_arrays=int(same.sum()), longest_identical_array_run=longest,
                                max_clock_disagreement_sec=float(np.abs(clock_difference).max()),
                                duplicate_values_do_not_prove_duplicate_physical_frames=True)
    rows = groups[address]
    return np.array([r[0] for r in rows]), np.array([r[1] for r in rows]), quality


def detect_loads(t, total):
    initial = total[t < t[0]+10]
    baseline = float(np.median(initial))
    sigma = float(1.4826*np.median(np.abs(initial-baseline)))
    threshold = baseline + max(100, 10*sigma)
    width = 2*int(round(.125/np.median(np.diff(t))))+1
    padded = np.pad(total, (width//2, width//2), mode='edge')
    smooth = np.median(np.lib.stride_tricks.sliding_window_view(padded, width), axis=1)
    active = smooth > threshold
    edges = np.flatnonzero(np.diff(np.r_[False, active, False].astype(int)))
    episodes = []
    for start, stop in zip(edges[::2], edges[1::2]):
        if t[stop-1]-t[start] >= 1:
            episodes.append((start, stop))
    return episodes, dict(initial_baseline_median=baseline, initial_robust_sigma=sigma,
                          threshold_AD=threshold, median_filter_frames=width,
                          minimum_episode_duration_sec=1,
                          load_boundaries_inferred_from_signal_not_independent_force_measurements=True)


def interval(t, x, start, end):
    indices = np.flatnonzero((t >= start) & (t < end))
    if len(indices) < 20:
        return None
    total = x[indices].sum(axis=1)
    center = float(t[indices].mean())
    return dict(start_sec=float(t[indices[0]]), end_sec=float(t[indices[-1]]),
                midpoint_sec=center, frames=len(indices), mean=float(total.mean()),
                std=float(total.std()), minimum=float(total.min()), maximum=float(total.max()),
                channel_mean=x[indices].mean(axis=0).tolist(),
                channel_std=x[indices].std(axis=0).tolist())


def baseline_window(t, x, start, end, window, guard, use_end):
    lo, hi = start+guard, end-guard
    if hi <= lo:
        return None
    if use_end:
        lo = max(lo, hi-window)
    else:
        hi = min(hi, lo+window)
    return interval(t, x, lo, hi)


def biggest_internal_drop(t, total, start, end):
    candidates = np.arange(start+3, end-5, .05)
    drops = []
    for center in candidates:
        before = total[(t >= center-1) & (t < center)]
        after = total[(t >= center) & (t < center+1)]
        if len(before) and len(after):
            drops.append((float(np.median(before)-np.median(after)), float(center)))
    if not drops:
        return None
    drop, center = max(drops)
    return dict(estimated_change_time_sec=center, before_after_1s_median_drop_AD=drop,
                timing_inferred=True, exact_hand_contact_time_not_known=True)


def main():
    started = time.monotonic()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--address', type=int, default=2)
    parser.add_argument('--mass-g', type=float, required=True)
    parser.add_argument('--expected-cycles', type=int, default=3)
    parser.add_argument('--window', type=float, default=10)
    parser.add_argument('--guard', type=float, default=1)
    parser.add_argument('--reposition-cycle', type=int)
    args = parser.parse_args()
    assert args.mass_g > 0 and args.window >= 5 and args.guard >= 0
    storage = select('ssd')
    binding = storage.validate(args.output)
    args.output.mkdir(exist_ok=True)
    original_hash = digest(args.source)
    t, x, quality = read_record(args.source, args.address)
    totals = x.sum(axis=1)
    episodes, detection = detect_loads(t, totals)
    assert len(episodes) == args.expected_cycles, 'Detected cycles differ from declared protocol; inspect trace'
    cycles = []
    for number, (start, stop) in enumerate(episodes, 1):
        load_start, load_end = float(t[start]), float(t[stop-1])
        blank_start = float(t[episodes[number-2][1]]) if number > 1 else float(t[0])
        blank_end = float(t[episodes[number][0]]) if number < len(episodes) else float(t[-1])
        before = baseline_window(t, x, blank_start, load_start, args.window, args.guard, True)
        after = None if stop == len(t) else baseline_window(t, x, float(t[stop]), blank_end,
                                                           args.window, args.guard, False)
        end = load_end-args.guard
        window_start = end-args.window
        assert window_start >= load_start
        chosen = (t >= window_start) & (t < end)
        mean_time = float(t[chosen].mean())
        b0 = np.array(before['channel_mean'])
        if after:
            weight = (mean_time-before['midpoint_sec'])/(after['midpoint_sec']-before['midpoint_sec'])
            assert 0 <= weight <= 1
            baseline = b0 + weight*(np.array(after['channel_mean'])-b0)
            weights = (t[chosen]-before['midpoint_sec'])/(after['midpoint_sec']-before['midpoint_sec'])
            baseline_frames = b0[None, :] + weights[:, None]*(np.array(after['channel_mean'])-b0)[None, :]
        else:
            weight = None
            baseline = b0
            baseline_frames = np.broadcast_to(b0, (int(chosen.sum()), 60))
        delta = x[chosen]-baseline_frames
        net = delta.sum(axis=1)
        channel_delta = delta.mean(axis=0)
        assert np.isclose(channel_delta.sum(), net.mean())
        threshold = 3*np.array(before['channel_std'])
        resolved = np.flatnonzero(channel_delta > threshold)
        sorted_points = sorted(resolved, key=lambda i: channel_delta[i], reverse=True)
        def alternate(sec):
            sel = t[chosen] >= end-sec
            return dict(seconds=sec, frames=int(sel.sum()), total_mean_AD=float(totals[chosen][sel].mean()),
                        net_mean_AD=float(net[sel].mean()))
        full = (t >= load_start+3) & (t < min(load_start+8, end))
        loaded = totals[chosen]
        cycle = dict(cycle=number, loaded_start_sec=load_start, loaded_end_sec=load_end,
                     loaded_duration_sec=load_end-load_start, final_unload_observed=bool(stop < len(t)),
                     window_start_sec=float(t[chosen][0]), window_end_sec=float(t[chosen][-1]),
                     window_frames=int(chosen.sum()), total_mean_AD=float(loaded.mean()),
                     total_std_AD=float(loaded.std()), total_min_AD=float(loaded.min()), total_max_AD=float(loaded.max()),
                     baseline_mean_AD=float(baseline.sum()), baseline_interpolation_weight=weight,
                     net_mean_AD=float(net.mean()), net_std_AD=float(net.std()),
                     net_CV_percent=float(100*net.std()/net.mean()),
                     net_slope_AD_per_sec=float(np.polyfit(t[chosen]-mean_time, net, 1)[0]),
                     blank_before=before, blank_after=after,
                     blank_return_difference_AD=None if after is None else after['mean']-before['mean'],
                     channel_signed_net_mean_AD=channel_delta.tolist(),
                     resolved_vendor_points_1based=[int(i+1) for i in sorted_points],
                     primary_channel_net_AD=[dict(point=int(i+1),net_AD=float(channel_delta[i])) for i in sorted_points],
                     positive_channel_shares=(np.maximum(channel_delta, 0)/np.maximum(channel_delta, 0).sum()).tolist(),
                     early_5s_total_mean_AD=float(totals[full].mean()),
                     sensitivity_windows=[alternate(sec) for sec in (5, 8, 10)],
                     fixed_window_is_not_automatically_a_stationary_state=True)
        if number == args.reposition_cycle:
            cycle['operator_repositioned_twice'] = True
            cycle['internal_drop'] = biggest_internal_drop(t, totals, load_start, load_end)
            cycle['primary_window_after_inferred_second_placement'] = (
                cycle['internal_drop'] is not None and
                cycle['window_start_sec'] > cycle['internal_drop']['estimated_change_time_sec']+5)
        # Endpoint windows occur at different dwell times. Also compare fixed
        # elapsed windows so creep is not mislabeled as placement repeatability.
        reference_time = load_start
        reference_kind = 'detected_loading_onset'
        if cycle.get('internal_drop'):
            reference_time = cycle['internal_drop']['estimated_change_time_sec']
            reference_kind = 'inferred_reposition_signal_time_not_measured_hand_release'
        matched = []
        for offset_start, offset_end in ((3,8),(5,15),(10,20)):
            lo, hi = reference_time+offset_start, reference_time+offset_end
            sel = (t >= lo) & (t < hi) & (t <= load_end)
            if hi > load_end or sel.sum() < 20:
                continue
            if after:
                wi = (t[sel]-before['midpoint_sec'])/(after['midpoint_sec']-before['midpoint_sec'])
                blanks = b0[None,:]+wi[:,None]*(np.array(after['channel_mean'])-b0)[None,:]
            else:
                blanks = np.broadcast_to(b0,(int(sel.sum()),60))
            net_at_time = (x[sel]-blanks).sum(axis=1)
            matched.append(dict(offset_start_sec=offset_start,offset_end_sec=offset_end,
                                reference_kind=reference_kind,reference_time_sec=reference_time,
                                actual_start_sec=float(t[sel][0]),actual_end_sec=float(t[sel][-1]),
                                frames=int(sel.sum()),total_mean_AD=float(totals[sel].mean()),
                                net_mean_AD=float(net_at_time.mean()),net_std_AD=float(net_at_time.std()),
                                net_slope_AD_per_sec=float(np.polyfit(t[sel]-t[sel].mean(),net_at_time,1)[0])))
        cycle['matched_elapsed_windows'] = matched
        cycles.append(cycle)
    means = np.array([c['net_mean_AD'] for c in cycles])
    between = dict(net_mean_AD=means.tolist(), relative_to_first_percent=(100*(means/means[0]-1)).tolist(),
                   between_window_means_CV_percent=float(100*means.std()/means.mean()),
                   peak_to_peak_over_mean_percent=float(100*np.ptp(means)/means.mean()),
                   best_zero_intercept_gain_minimax_error_lower_bound_percent=float(100*np.ptp(means)/(means.max()+means.min())),
                   ADC_differences_are_not_calibrated_force_errors=True)
    a = np.array([c['channel_signed_net_mean_AD'] for c in cycles])
    norms = np.linalg.norm(a, axis=1)
    cosine = (a@a.T)/(norms[:, None]*norms[None, :])
    matched_comparisons = []
    for offset in ((3,8),(5,15),(10,20)):
        rows = []
        for cycle in cycles:
            row = next((v for v in cycle['matched_elapsed_windows'] if
                        (v['offset_start_sec'],v['offset_end_sec']) == offset),None)
            if row:
                rows.append(dict(cycle=cycle['cycle'],**row))
        if rows:
            first_mean=rows[0]['net_mean_AD']
            matched_comparisons.append(dict(offset_sec=list(offset),rows=rows,
                                           relative_to_first_percent=[100*(v['net_mean_AD']/first_mean-1) for v in rows]))
    report = dict(schema=1, created=time.time(), source=str(args.source), source_sha256=original_hash,
                  analyzer=str(Path(__file__).resolve()), analyzer_sha256=digest(Path(__file__).resolve()),
                  storage=binding, address=args.address, unit='AD counts, per operator',
                  reference_mass_g=args.mass_g, reference_added_force_mN=args.mass_g*9.80665,
                  acquisition_configuration_not_embedded_in_CSV=True, quality=quality, detection=detection,
                  window_policy=dict(seconds=args.window, end_guard_sec=args.guard,
                                     rule='Last fixed window before each detected load end; also applied to file-censored last episode. Never choose the flattest region.'),
                  cycles=cycles, between_cycles=between, matched_elapsed_comparisons=matched_comparisons,
                  endpoint_dwell_times_differ=True, channel_cosine_similarity=cosine.tolist(),
                  final_unload_missing=not cycles[-1]['final_unload_observed'],
                  full_range_calibration_possible_from_one_nonzero_mass=False,
                  physical_force_accuracy_5percent_established=False,
                  force_curve_fitted=False, hardware_access=False, production_changes=False,
                  timestamps_used='relative_time_sec; absolute CSV timestamp has no explicit timezone',
                  duplicate_array_caveat='Identical quantized arrays are counted, not removed; CSV lacks a device frame counter to establish physical freshness.')
    assert digest(args.source) == original_hash, 'Source CSV changed during analysis'
    storage.validate(args.output, expected=binding)
    (args.output/'analysis.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    with (args.output/'cycle_summary.csv').open('w', encoding='utf-8-sig', newline='') as stream:
        keys = ['cycle','loaded_start_sec','loaded_end_sec','window_start_sec','window_end_sec',
                'window_frames','total_mean_AD','baseline_mean_AD','net_mean_AD','net_std_AD',
                'net_CV_percent','net_slope_AD_per_sec','final_unload_observed','resolved_vendor_points_1based']
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        for cycle in cycles:
            writer.writerow({k:cycle[k] for k in keys})
    make_plots(args.output, t, totals, x, report)
    report['analysis_elapsed_sec'] = time.monotonic()-started
    (args.output/'analysis.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    write_report(args.output, report)
    print(json.dumps(dict(output=str(args.output), quality=quality,
                          cycles=[{k:c[k] for k in ('cycle','window_start_sec','window_end_sec',
                                                   'total_mean_AD','baseline_mean_AD','net_mean_AD',
                                                   'net_CV_percent','net_slope_AD_per_sec',
                                                   'resolved_vendor_points_1based')} for c in cycles],
                          between_cycles=between,
                          matched_elapsed_comparisons=[dict(offset_sec=v['offset_sec'],
                              net_mean_AD=[row['net_mean_AD'] for row in v['rows']],
                              relative_to_first_percent=v['relative_to_first_percent']) for v in matched_comparisons],
                          channel_cosine_similarity=cosine.tolist()), ensure_ascii=False, indent=2))


def make_plots(out, t, total, values, report):
    os.environ.setdefault('MPLCONFIGDIR', str(out/'matplotlib_config'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties
    font_path = Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    if font_path.exists():
        plt.rcParams['font.family'] = FontProperties(fname=str(font_path)).get_name()
    plt.rcParams.update({'axes.unicode_minus':False,'font.size':10,'axes.spines.top':False,'axes.spines.right':False})
    colors = ['#176b9b','#d17822','#7c55a6']
    fig, axes = plt.subplots(2, 1, figsize=(13.5, 8), constrained_layout=True)
    axes[0].plot(t, total, color='#26374a', lw=.7)
    for cycle, color in zip(report['cycles'], colors):
        axes[0].axvspan(cycle['loaded_start_sec'], cycle['loaded_end_sec'], color=color, alpha=.08)
        axes[0].axvspan(cycle['window_start_sec'], cycle['window_end_sec'], color=color, alpha=.32,
                       label='第%d轮末段10秒'%cycle['cycle'])
        if cycle.get('internal_drop'):
            when = cycle['internal_drop']['estimated_change_time_sec']
            axes[0].axvline(when, color='#be3d38', ls='--', lw=1)
            axes[0].annotate('第三轮再次放置（信号推断）', (when, total.max()),
                             xytext=(when-15,total.max()+110), fontsize=9,
                             arrowprops={'arrowstyle':'->','color':'#be3d38'})
        # Plot complete episodes; do not hide drift or transients.
        selected = (t >= cycle['loaded_start_sec']) & (t <= cycle['loaded_end_sec'])
        baseline = cycle['baseline_mean_AD']
        axes[1].plot(t[selected]-cycle['loaded_start_sec'], total[selected]-baseline,
                     color=color, lw=.8, label='第%d轮'%cycle['cycle'])
        axes[1].axhline(cycle['net_mean_AD'], color=color, ls=':', lw=1)
    axes[0].set(title='官方记录：电子皮肤2，50 g 重复加载（三轮）',
                xlabel='CSV 相对记录时间 / s', ylabel='60点总量 / AD', ylim=(0,total.max()+230))
    axes[1].set(title='各轮完整加载过程：同一50 g，保留过渡与漂移',
                xlabel='距本轮加载检测起点 / s', ylabel='总量减本轮参考基线 / AD')
    for ax in axes:
        ax.grid(alpha=.2)
        ax.legend(loc='best',frameon=False)
    fig.savefig(out/'50g_repeat_trace.png', dpi=170)
    plt.close(fig)
    fig, axes = plt.subplots(1, 2, figsize=(13.5, 4.5), constrained_layout=True)
    for color, cycle in zip(colors, report['cycles']):
        for blank in (cycle['blank_before'], cycle['blank_after']):
            if not blank:
                continue
            mask = (t >= blank['start_sec']) & (t <= blank['end_sec'])
            axes[0].plot(t[mask],total[mask],lw=.65,color=color)
    axes[0].set(title='用于扣除的空托盘窗口（原始值）',xlabel='CSV 相对时间 / s',ylabel='总量 / AD')
    matrix = np.array([c['channel_signed_net_mean_AD'] for c in report['cycles']])
    chosen = np.array(sorted({point-1 for c in report['cycles']
                              for point in c['resolved_vendor_points_1based']}),dtype=int)
    if len(chosen) > 8:
        chosen = np.sort(chosen[np.argsort(np.max(matrix[:,chosen],axis=0))[-8:]])
    locations = np.arange(len(chosen))
    for number, (cycle,color) in enumerate(zip(report['cycles'],colors)):
        axes[1].bar(locations+(number-1)*.24,matrix[number,chosen],width=.23,color=color,label='第%d轮'%cycle['cycle'])
    axes[1].set_xticks(locations)
    axes[1].set_xticklabels([str(i+1) for i in chosen])
    axes[1].set(title='主要通道的末段净响应',xlabel='厂家点号（1起始）',ylabel='通道均值减插值基线 / AD')
    axes[1].legend(frameon=False)
    for ax in axes:
        ax.grid(axis='y',alpha=.2)
    fig.savefig(out/'50g_baseline_channels.png',dpi=170)
    plt.close(fig)


def write_report(out, data):
    lines = ['# 官方50 g重复加载记录分析','',
             '离线分析，未连接设备、未修改生产源码或设备配置。原CSV保持不变。','',
             '- 原始文件：`%s`'%data['source'],
             '- SHA256：`%s`'%data['source_sha256'],
             '- 分析地址：2。AD、屏蔽0、50 g和未手动调零均由用户说明；CSV本身不含配置字段。',
             '- 用户说明第三轮放置两次；该轮仍作为一轮分析，前期重复放置没有计入末段窗口。',
             '- 每轮统一取加载检测终点前1秒，再向前10秒；并不预先宣称该窗口已经完全稳态。',
             '- 前两轮用加载前后空托盘逐点基线插值；第三轮没有后卸载，只用前基线。','',
             '|轮次|末段窗口/s|总均值/AD|基线/AD|净均值/AD|净信号CV|',
             '|---|---|---:|---:|---:|---:|']
    for c in data['cycles']:
        lines.append('|%d|%.2f–%.2f|%.2f|%.2f|%.2f|%.2f%%|'%(c['cycle'],c['window_start_sec'],c['window_end_sec'],c['total_mean_AD'],c['baseline_mean_AD'],c['net_mean_AD'],c['net_CV_percent']))
    lines.extend(['','## 结论与限制','',
                  '- 三轮相对第一轮的净AD均值变化为：%s。'%(', '.join('%.2f%%'%v for v in data['between_cycles']['relative_to_first_percent'])),
                  '- 这些是AD响应差异，不是已经校准的力误差。官方原始数组本身包含该差异，不能仅归因于自制界面的总量求和或绘图。',
                  '- 第二轮加载过程中存在明显上升，第三轮存在重复放置和末段波动；原因不能只由CSV确定。',
                  '- 三轮实际持载时长不同，末段差异同时包含时间效应，不能全称为重新放置误差；加载后同等时刻的比较见下表。',
                  '- 第三轮记录结束时仍处于加载状态，无法验证第三次卸载回零。',
                  '- 单一非零质量不能完成20–100 g标定、证明60点灵敏度相同或验证全范围±5%准确度。',
                  '- 相邻相同量化数组没有删除，未将其直接判为缓存错误或重复物理帧。','',
                  '## 对齐加载后时刻的敏感性比较','',
                  '前两轮起点为AD上升检测时刻；第三轮起点按再次放置信号估计，不等于已测得的松手时刻。','',
                  '|相对取样窗/s|各轮净均值/AD|各轮相对第一轮|','|---|---|---|'])
    for row in data['matched_elapsed_comparisons']:
        lines.append('|%d–%d|%s|%s|'%(*row['offset_sec'],
            ', '.join('%.2f'%v['net_mean_AD'] for v in row['rows']),
            ', '.join('%.2f%%'%v for v in row['relative_to_first_percent'])))
    lines.extend(['','![完整加载曲线](50g_repeat_trace.png)','',
                  '![基线与通道](50g_baseline_channels.png)',''])
    (out/'analysis.md').write_text('\n'.join(lines),encoding='utf-8')


if __name__ == '__main__':
    main()
