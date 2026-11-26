"""Replay fixed-board validation poses with parameters inferred on the separate A03 board."""
import json
import sys
from pathlib import Path

import numpy as np

BASE = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
SESSION = BASE / 'gen36_board_resume_real_a03'
PREVIOUS = BASE / 'gen36_offline_resume_20261121_a02'
sys.path.insert(0, str(BASE / 'gen36_handeye_refit_crosscheck_20261121_a01' / 'inputs'))
from compare_frozen_pairs import CENTER, MODELS, OPT, metric, sha


def main():
    sources = {}

    def read(path):
        sources[str(path)] = sha(path)
        return json.loads(path.read_bytes())

    previous = read(PREVIOUS / 'canonical_refit_results.json')
    urdf, urdf_hash, handeye, handeye_hash = MODELS['deployed']
    assert sha(urdf) == urdf_hash and sha(handeye) == handeye_hash
    fk = metric.MetricFk(urdf.read_text())
    x = metric.handeye(handeye)[0]
    captures = {}
    for station in read(PREVIOUS / 'manual_pixel_center_recompute.json')['stations']:
        original = read(Path(station['source']))
        joints = [row['accepted_before_q_rad'][:6] for row in original['rows'] if row['qualified_rgb']]
        assert np.allclose(joints, joints[0], atol=1e-12, rtol=0)
        observed = np.array([row['T_optical_board_corrected'] for row in station['rows']])
        assert len(observed) == len(joints)
        pose = np.eye(4)
        pose[:3, :3] = metric.matrix(metric.rotation_mean(metric.from_matrix(observed[:, :3, :3])))
        pose[:3, 3] = np.median(observed[:, :3, 3], axis=0)
        captures['manual_%d' % station['station']] = (joints[0], OPT @ pose, 'manual')
    for number in [*range(1, 36), *range(37, 44)]:
        folder = 'canonical_c01_c35' if number < 36 else 'canonical_c37_c43'
        sample = read(PREVIOUS / folder / ('station_c%02d.json' % number))
        assert sample['status'] == 'qualified' and np.allclose(sample['T_tool_camera'], x, rtol=0, atol=1e-10)
        captures['c%02d' % number] = (sample['q_rad'], sample['T_camera_board'], 'automatic')
    reference = previous['training_captures']
    heldout = previous['validation_captures']
    assert len(reference) == 18 and len(heldout) == 29 and set(captures) == set(reference + heldout)
    variants = {'unchanged': np.zeros(10)}
    for method in ['J2_J4_skew_all_four_median', 'all_eight_matched_yaw_removed_median']:
        data = read(SESSION / ('physical_offsets_' + method + '_regression.json'))
        for label, value in data['cases'].items():
            variants[method + '/' + label] = value['diagnostic_parameters']

    results = {}
    for variant, z in variants.items():
        rows = [dict(q=np.array(q), C=np.array(c), fk=fk) for q, c, group in captures.values()]
        poses = dict(zip(captures, metric.predict(rows, x, np.asarray(z))))
        differences = {}
        for label in heldout:
            ref = [poses[key] for key in reference if captures[key][2] == captures[label][2]]
            center = np.mean([transform @ CENTER for transform in ref], axis=0)
            differences[label] = float(np.linalg.norm((poses[label] @ CENTER - center)[:3]) * 1000)
        automatic = [value for name, value in differences.items() if name.startswith('c')]
        assert len(automatic) == 28
        results[variant] = dict(manual_5_mm=differences['manual_5'], automatic_max_mm=max(automatic),
                                automatic_median_mm=float(np.median(automatic)), individual_mm=differences)
        print(variant, 'manual5/autoMedian/autoMax', *(round(v, 3) for v in (
            differences['manual_5'], np.median(automatic), max(automatic))))
    for row in previous['results']['unchanged']['validation']:
        delta = results['unchanged']['individual_mm'][row['capture']] - row['center_distance_to_training_mean_mm']
        assert abs(delta) < 1e-6
    for path, expected in previous['sources'].items():
        if path in sources:
            assert sources[path] == expected
    sources.update({str(urdf): urdf_hash, str(handeye): handeye_hash, str(Path(__file__)): sha(Path(__file__))})
    with (SESSION / 'heldout_board_replay.json').open('x') as output:
        json.dump(dict(results=results, sources=sources, reference=reference, heldout=heldout,
                       units='mm to the mean board center of the same fixed-board reference group',
                       verified='all 29 original baseline distances reproduced'), output, indent=2, allow_nan=False)


if __name__ == '__main__':
    main()
