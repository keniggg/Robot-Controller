"""Summarize archived observations only; no ROS or device imports."""
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/gen36_offline_resume_20261121_a02')


def angle(r):
    sine = np.linalg.norm([r[2, 1]-r[1, 2], r[0, 2]-r[2, 0], r[1, 0]-r[0, 1]]) / 2
    return float(np.degrees(np.arctan2(sine, (np.trace(r)-1)/2)))


def stats(v):
    return dict(n=len(v), median=float(np.median(v)), p95=float(np.percentile(v, 95)),
                minimum=float(min(v)), maximum=float(max(v)))


def main():
    sources = {}
    def read(p):
        raw = p.read_bytes()
        sources[str(p)] = hashlib.sha256(raw).hexdigest()
        return json.loads(raw)
    stations = []
    for directory in ['canonical_c01_c35', 'canonical_c37_c43']:
        for item in read(ROOT/directory/'index.json'):
            p = Path(item['path'])
            data = read(p)
            assert sources[str(p)] == item['sha256'] and data['status'] == 'qualified'
            stations.append(data)
    fitted = read(ROOT/'canonical_refit_results.json')
    assert fitted['train_count'] == 18 and fitted['validation_count'] == 29
    assert len(stations) == 42
    pairs = []
    # Adjacent recorded successful stations only. Exact one-axis changes are
    # separated from mixed changes; no arbitrary tolerance makes them pure.
    for a, b in zip(stations, stations[1:]):
        qa, qb = np.array(a['q_rad']), np.array(b['q_rad'])
        changed = np.flatnonzero(np.abs(qb-qa) > 1e-12).tolist()
        ca, cb = np.array(a['T_camera_board']), np.array(b['T_camera_board'])
        vision = angle(ca[:3, :3] @ cb[:3, :3].T)
        row = dict(first=a['index'], second=b['index'], changed_axes=[k+1 for k in changed],
                   q_delta_deg=np.degrees(qb-qa).tolist(), visual_relative_angle_deg=vision,
                   exact_one_axis=len(changed) == 1)
        if len(changed) == 1:
            commanded = abs(float(np.degrees(qb[changed[0]]-qa[changed[0]])))
            row.update(feedback_angle_deg=commanded, visual_minus_feedback_deg=vision-commanded)
        pairs.append(row)
    result = dict(scope='Offline only; no new physical observation or calibration deployment',
        stations=42, frames=sum(x['frames'] for x in stations),
        rejected_frames=sum(len(x['rejected']) for x in stations),
        joint_ranges_deg=np.degrees(np.stack([r['q_rad'] for r in stations])).T.tolist(),
        adjacent_pairs=pairs, one_axis_groups={}, sources=sources,
        limitations=['One-axis relative rotation magnitude is invariant to any fixed handeye transform and fixed joint zero; it assumes a fixed board and correct visual pose.',
                    'Short increments, quantized encoders and planar pose noise cannot establish a motor gain or mechanical fault; no gain is estimated.',
                    'All frames at a station share the physical pose and are not independent motion trials.',
                    'C35 is a retrospective image recovery; original online quality results are preserved.'])
    result['joint_ranges_deg'] = [dict(axis=i+1, minimum=min(x), maximum=max(x)) for i, x in enumerate(result['joint_ranges_deg'])]
    for axis in range(1, 7):
        v = [x['visual_minus_feedback_deg'] for x in pairs if x['exact_one_axis'] and x['changed_axes'] == [axis]]
        if v:
            result['one_axis_groups'][str(axis)] = stats(v)
    with (ROOT/'canonical_diagnostics_summary.json').open('x') as f:
        json.dump(result, f, indent=2, allow_nan=False)
    with (ROOT/'canonical_validation.csv').open('x', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['model', 'station', 'group', 'distance_to_frozen_training_center_mm', 'rotation_to_frozen_training_mean_deg'])
        for model, res in fitted['results'].items():
            for r in res['validation']:
                writer.writerow([model, r['capture'], r['group'][0], r['center_distance_to_training_mean_mm'], r['rotation_to_training_mean_deg']])
    with (ROOT/'six_grasp_case_regression.csv').open('x', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['model', 'case', 'frames', 'maximum_plane_discrepancy_mm', 'frames_pass_7mm', 'case_pass'])
        for model, res in fitted['results'].items():
            for name, r in res['regression'].items():
                writer.writerow([model, name, r['count'], r['max_mm'], r['passes_7mm'], r['max_mm'] <= 7])
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), constrained_layout=True)
    labels = {'unchanged':'Current calibration', 'handeye_only':'Handeye fit only', 'handeye_joint_zeros':'Handeye + joint-zero fit'}
    q_by_name = {'c%02d'%r['index']: np.degrees(r['q_rad'][2]) for r in stations}
    for name, res in fitted['results'].items():
        rows = [r for r in res['validation'] if r['group'] == ['automatic']]
        axes[0].plot([q_by_name[r['capture']] for r in rows],
                     [r['center_distance_to_training_mean_mm'] for r in rows], '.-', label=labels[name])
    axes[0].set(xlabel='Measured Joint 3 (degrees)', ylabel='Board-center drift from training mean (mm)',
                title='28 excluded-from-fit archived poses')
    axes[0].legend(fontsize=8)
    cases = list(fitted['results']['unchanged']['regression'])
    for i, (name, res) in enumerate(fitted['results'].items()):
        axes[1].bar(np.arange(6)+(i-1)*.24, [res['regression'][k]['max_mm'] for k in cases], width=.24, label=labels[name])
    axes[1].axhline(7, color='red', ls='--', label='Original 7 mm gate')
    axes[1].set_xticks(range(6));axes[1].set_xticklabels(['Bare table', 'Black mat', 'Old 1', 'Old 2', 'Old 3', 'Old 4'], rotation=20)
    axes[1].set(ylabel='Maximum frozen plane discrepancy (mm)', title='Six independent-of-fit grasp regressions')
    axes[1].legend(fontsize=8)
    for ax in axes:
        ax.grid(axis='y', alpha=.25)
    fig.suptitle('OFFLINE DIAGNOSTIC — parameters not deployed')
    fig.savefig(ROOT/'canonical_diagnostics.png', dpi=160)
    plt.close(fig)
    print(json.dumps({k:result[k] for k in ['stations', 'frames', 'rejected_frames', 'one_axis_groups']}, indent=2))


if __name__ == '__main__':
    main()
