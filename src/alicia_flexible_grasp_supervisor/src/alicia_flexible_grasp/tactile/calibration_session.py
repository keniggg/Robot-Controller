"""Calibration evidence and aggregate force candidates, independent of ROS/SDK.

Candidates describe one side, acquisition mode and declared load fixture. They
are never installed in the sensor or used by the production grasp controller.
"""
import math
import uuid

import numpy as np


def validate_values(values, count=60):
    a = np.asarray(values, dtype=float)
    if a.shape != (count,) or not np.isfinite(a).all():
        raise ValueError('需要完整、有限的 %d 点阵列' % count)
    return a


def summarize_capture(frames, duration, hz, count=60):
    if len(frames) < max(20, int(duration * hz * 0.8)):
        raise ValueError('有效样本不足，本次采样作废，请重新采集')
    times = np.asarray([f[0] for f in frames], dtype=float)
    if times[-1] - times[0] < duration * 0.9 or np.max(np.diff(times)) > 0.5:
        raise ValueError('采样覆盖不足或存在超过 0.5 秒的断流')
    a = np.stack([validate_values(f[1], count) for f in frames])
    totals = a.sum(axis=1)
    return dict(samples=len(frames), duration_sec=float(times[-1] - times[0]),
                mean=a.mean(axis=0).tolist(), std=a.std(axis=0).tolist(),
                total_mean=float(totals.mean()), total_std=float(totals.std()),
                total_min=float(totals.min()), total_max=float(totals.max()),
                saturated=bool((a >= 65535).any()))


class CalibrationEvidence:
    def __init__(self):
        self.baselines = {}
        self.samples = []
        self.candidates = {}

    def add(self, side, mode, summary, role, mass_g=0.0, fixture=''):
        if side not in ('left', 'right') or mode not in (0, 1):
            raise ValueError('无效的侧别或数据单位')
        if role not in ('baseline', 'train', 'validation', 'unload'):
            raise ValueError('无效的采样用途')
        if not math.isfinite(mass_g) or mass_g < 0:
            raise ValueError('质量须为有限非负数')
        if summary['saturated']:
            raise ValueError('检测到饱和，不能作为标定证据')
        key = '%s:%d' % (side, mode)
        record = dict(id=uuid.uuid4().hex, side=side, mode=mode, role=role,
                      mass_g=mass_g, reference_force_mn=mass_g * 9.80665,
                      fixture=fixture.strip(), summary=summary)
        if role == 'baseline':
            self.baselines[key] = record
            self.candidates.pop(key, None)
        else:
            if key not in self.baselines:
                raise ValueError('请先采集当前单位和侧别的空载/仅转接头基线')
            if role in ('train', 'validation') and (mass_g <= 0 or not fixture.strip()):
                raise ValueError('须提供正的已知质量和已确认的加载夹具说明')
            baseline = self.baselines[key]
            record['baseline_id'] = baseline['id']
            record['signal'] = summary['total_mean'] - baseline['summary']['total_mean']
            if role in ('train', 'validation'):
                self.candidates.pop(key, None)
        self.samples.append(record)
        return record

    def compare_units(self, side, mode):
        """Compare fixed scales on known loads, without fitting a conversion."""
        if mode != 1:
            raise ValueError('请在设备标定输出模式采集后核对 N 与 mN')
        baseline = self.baselines.get('%s:1' % side)
        if baseline is None or not baseline['fixture']:
            raise ValueError('请先采集当前侧的基线并填写加载夹具说明')
        rows = [r for r in self.samples if r['role'] == 'validation' and r.get('baseline_id') == baseline['id']]
        if len({r['mass_g'] for r in rows}) < 2:
            raise ValueError('请至少采集 2 级已知的独立验证载荷')
        if any(r['fixture'] != baseline['fixture'] for r in rows):
            raise ValueError('基线与独立验证载荷的夹具说明须一致')

        comparisons = []
        for row in rows:
            signal = row['signal']
            noise = math.hypot(row['summary']['total_std'], baseline['summary']['total_std'])
            if signal <= max(1e-9, 5 * noise):
                raise ValueError('验证载荷的净读数未超过基线/加载噪声的 5 倍')
            reference_n = row['reference_force_mn'] / 1000
            comparisons.append(dict(sample_id=row['id'], mass_g=row['mass_g'], reference_n=reference_n,
                                    net_reading=signal, noise_std_reading=noise,
                                    relative_error_if_n_pct=100 * (signal / reference_n - 1),
                                    relative_error_if_mn_pct=100 * (signal / 1000 / reference_n - 1)))
        errors_if_n = [abs(row['relative_error_if_n_pct']) for row in comparisons]
        errors_if_mn = [abs(row['relative_error_if_mn_pct']) for row in comparisons]
        return dict(schema=1, side=side, mode=mode, baseline_id=baseline['id'], fixture=baseline['fixture'],
                    scope='baseline_subtracted_sum_of_60_channels', loads=comparisons,
                    mean_abs_relative_error_if_n_pct=float(np.mean(errors_if_n)),
                    mean_abs_relative_error_if_mn_pct=float(np.mean(errors_if_mn)))

    def fit(self, side, mode):
        key = '%s:%d' % (side, mode)
        baseline = self.baselines.get(key)
        if baseline is None:
            raise ValueError('没有当前基线')
        rows = [r for r in self.samples if r.get('baseline_id') == baseline['id']]
        train = [r for r in rows if r['role'] == 'train']
        if len({r['mass_g'] for r in train}) < 3:
            raise ValueError('至少需要 3 个不同的非零训练载荷')
        fixtures = {r['fixture'] for r in rows if r['role'] in ('train', 'validation')}
        if len(fixtures) != 1:
            raise ValueError('加载夹具说明不一致，请保持相同加载路径')
        x = np.array([r['signal'] for r in train])
        y = np.array([r['reference_force_mn'] for r in train])
        if not (np.all(x > 0) or np.all(x < 0)):
            raise ValueError('载荷响应方向不一致，检查漂移、接触和加载路径')
        for r in train:
            noise = math.hypot(r['summary']['total_std'], baseline['summary']['total_std'])
            if abs(r['signal']) <= max(1e-9, 5 * noise):
                raise ValueError('载荷响应未超过基线/加载噪声的 5 倍')
        ordered = sorted(zip(y, abs(x)))
        if any(b[1] <= a[1] for a, b in zip(ordered, ordered[1:])):
            raise ValueError('响应未随载荷单调增加，不能拟合')
        gain = float(x.dot(y) / x.dot(x))
        residual = gain * x - y
        validations = []
        for r in rows:
            if r['role'] == 'validation':
                estimate = gain * r['signal']
                validations.append(dict(sample_id=r['id'], mass_g=r['mass_g'],
                                        estimated_force_mn=estimate,
                                        reference_force_mn=r['reference_force_mn'],
                                        error_mn=estimate-r['reference_force_mn']))
        candidate = dict(schema=1, state='candidate_not_applied', side=side, mode=mode,
                         scope='aggregate_force_for_declared_fixture_only',
                         fixture=next(iter(fixtures)), baseline_id=baseline['id'],
                         gain_mn_per_unit=gain, baseline_total=baseline['summary']['total_mean'],
                         train_sample_ids=[r['id'] for r in train],
                         train_rms_mn=float(np.sqrt(np.mean(residual**2))),
                         train_max_abs_mn=float(np.max(abs(residual))),
                         validation=validations,
                         independent_validation_loads=len({v['mass_g'] for v in validations}),
                         validation_status='measured_no_acceptance_limit_defined' if validations else 'pending',
                         production_applied=False, firmware_written=False)
        self.candidates[key] = candidate
        return candidate
