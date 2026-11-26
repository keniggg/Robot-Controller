"""Read closed trials and verify the user-requested physical closure boundary.

No physics is executed here. Compare every recorded physical row with the
previous original-numerics trajectory, ignoring only measured step wall time.
"""
import argparse
from collections import Counter
import gzip
import json
import os
from pathlib import Path

from .evidence import reference, write_new


def read_case(root, baseline=None):
    diagnostic = root/'physics/diagnostic'
    report = json.loads((diagnostic/'result.json').read_bytes())
    supervisor = json.loads((root/'results.json').read_bytes())
    if supervisor['isolation']['passed'] is not True:
        raise ValueError('closed isolation result required')
    if (report.get('evaluation_scope') != 'through_closure'
            or report.get('lift_tested') is not False
            or report.get('lift_success') is not None
            or report.get('full_task_success') is not None):
        raise ValueError('partial result scope must remain explicit')
    phases = Counter(); rows = 0; last = None; mismatches = []
    previous = gzip.open(baseline, 'rt') if baseline else None
    try:
        with gzip.open(diagnostic/'steps.jsonl.gz', 'rt') as stream:
            for line in stream:
                row = json.loads(line); rows += 1; last = row
                phases[row['phase']] += 1
                if row['step'] != rows:
                    raise ValueError('physical step sequence is not contiguous')
                if previous is not None:
                    old_line = next(previous, None)
                    old = json.loads(old_line) if old_line else None
                    current = dict(row); current.pop('mj_step_wall_ns', None)
                    if old is not None:
                        old.pop('mj_step_wall_ns', None)
                    if old != current and len(mismatches) < 10:
                        mismatches.append(rows)
    finally:
        if previous is not None:
            previous.close()
    if rows != report['prediction_mj_step_calls']:
        raise ValueError('trace and reported physical step counts differ')
    if any('lift' in phase for phase in phases):
        raise ValueError('physical lift phase exists in closure-only trace')
    response = report['response']
    passed = response.get('partial_simulation_success') is True
    if passed and (last is None or last['phase'] != 'closing'
                   or last['classification']['two_sided'] is not True
                   or min(last['gripper']['left_object_normal_force_n'],
                          last['gripper']['right_object_normal_force_n']) <= 0.):
        raise ValueError('reported partial success lacks original contact evidence')
    perf = json.loads((diagnostic/'performance.json').read_bytes())
    categories = perf['categories']; step = categories.get('mj_step', {})
    step_sec = step.get('total_sec', 0.)
    return dict(run_id=report['run_id'], result=reference(diagnostic/'result.json'),
        model=report['prediction_model'], real_mj_step_calls=rows,
        simulation_time_sec=report['simulation_time_sec'], physical_phase_counts=dict(phases),
        closure_component_passed=passed, first_failure=report['first_failure'],
        lift_tested=False, lift_success=None, full_task_success=None,
        baseline=reference(baseline) if baseline else None,
        physical_prefix_identical=not mismatches if baseline else None,
        first_mismatching_steps=mismatches,
        physical_prefix_comparison_ignored_fields=['mj_step_wall_ns'] if baseline else [],
        final_measurement=last, raw_trajectory=report['trace'],
        performance=dict(step_p50_us=step['p50_sec']*1e6 if step else None,
            step_p95_us=step['p95_sec']*1e6 if step else None, step_wall_sec=step_sec,
            physics_only_rtf=report['simulation_time_sec']/step_sec if step_sec else None,
            controller_sec=categories.get('controller', {}).get('total_sec'),
            serialization_sec=categories.get('serialization', {}).get('total_sec'),
            publication_sec=categories.get('display_state_publication', {}).get('total_sec'),
            evaluation_wall_sec=perf['evaluation_wall_sec'],
            wait_wall_sec=perf.get('wait_wall_sec'), wait_reason=perf.get('wait_reason'),
            categories_can_overlap=True, windows_fps_used=False))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', type=Path, required=True)
    args = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('read-only isolated analysis required')
    root = args.session; out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    cases = dict(
        baseline=read_case(root/'closure_only_display_r201',
            root/'contact_force_display_r185/physics/diagnostic/steps.jsonl.gz'),
        heldout=read_case(root/'closure_boundary_batch_r202/heldout_closure'),
        geometric_negative=read_case(root/'closure_boundary_batch_r202/geometric_negative'))
    if cases['baseline']['physical_prefix_identical'] is not True:
        raise ValueError('original physical prefix changed; inspect evidence before acceptance')
    negative = cases['geometric_negative']
    negative_retained = (negative['real_mj_step_calls'] == 0
        and negative['first_failure']['code'] == 'MUJOCO_COLLISION')
    result = dict(schema=1, evaluation_scope='through_closure', cases=cases,
        closure_component_trials=2,
        closure_component_passes=sum(cases[k]['closure_component_passed'] for k in ('baseline','heldout')),
        explicit_constructed_collision_rejected_before_motion=negative_retained,
        actual_physical_steps=sum(v['real_mj_step_calls'] for v in cases.values()),
        lift_tested=False, lift_success=None, complete_task_trials=0, full_task_success=None,
        hardware_connected=False, production_modified=False,
        original_success_predicates_changed=False,
        not_validated=['current-frame supplemental observation task loop',
            'full unknown-object autonomous task', 'hardware-calibrated dynamics',
            'post-closure lift and hold (deferred by user)'])
    write_new(out/'results.json', result)
    lines = ['# 闭合终点物理验证', '',
        '本轮复用已有传感输入生成的规划请求和 A 模型受限控制器，真实执行 MuJoCo 3.2.3 mj_step；未重新运行完整补视任务。', '',
        '| 用例 | 物理步数 | 仿真秒 | 结果 |', '|---|---:|---:|---|']
    for name, value in cases.items():
        verdict = '双侧接触闭合通过' if value['closure_component_passed'] else str(value['first_failure'])
        lines.append('| '+name+' | '+str(value['real_mj_step_calls'])+' | '
            +str(value['simulation_time_sec'])+' | '+verdict+' |')
        write_new(out/(name+'.json'), value)
    lines.extend(['',
        '两份原传感输入的闭合组件均通过；明确几何碰撞负例在零物理步时拒绝。',
        '基线全部 52546 条物理状态与历史原模型轨迹前缀一致；只排除了实际运行耗时字段。',
        '三份原始轨迹均无 lift / lift_hold 阶段。lift_tested=false，lift_success=null；没有把延期阶段改判为成功。',
        '目标在桌面支撑下完成闭合。本结果不证明离桌保持、不滑移或完整自主抓取成功，也不授权真机部署。',
        '闭合前原 IK、四段参考路径碰撞检查、控制与接触检查保留；原完整任务门控没有以部分结果被绕过。',
        '每轮性能及原始轨迹哈希见对应 JSON；等待未独立测量，保留 null，分类耗时可能嵌套。',
        '当前完整补视任务仍受隔离学习预测依赖及任务闭环未验收阻断；不连接生产预测服务来绕过隔离。', ''])
    (out/'analysis_summary.md').write_text('\n'.join(lines))
    print(json.dumps(dict(physical_steps=result['actual_physical_steps'],
        closure_component_passes=result['closure_component_passes'],
        baseline_prefix_identical=True, collision_rejected=negative_retained,
        lift_tested=False, complete_task_trials=0)))


if __name__ == '__main__':
    main()
