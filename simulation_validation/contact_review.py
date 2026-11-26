"""Read closed physical evidence, compare numerical factors, write analysis.

This program never creates MjData, advances physics or changes a prior result.
"""
import argparse
import gzip
import json
import os
from pathlib import Path

from .evidence import reference, write_new

CASES = (
    ('baseline', 'contact_force_display_r185'),
    ('multiccd', 'multiccd_display_r188'),
    ('repeat', 'multiccd_reviewed_batch_r189/repeat'),
    ('heldout', 'multiccd_reviewed_batch_r189/heldout_prior_failure'),
    ('old_negative_multiccd', 'multiccd_reviewed_batch_r189/collision_negative'),
    ('old_negative_original', 'contact_validation_batch_r192/old_negative_multiccd_off'),
    ('geometric_negative', 'contact_validation_batch_r192/explicit_geometric_negative'),
    ('hold', 'contact_validation_batch_r192/post_lift_hold'),
    ('noslip3', 'noslip_hold_r195'),
)


def read_case(root):
    diagnostic = root/'physics/diagnostic'
    report_path = diagnostic/'result.json'
    report = json.loads(report_path.read_bytes())
    supervisor = json.loads((root/'results.json').read_bytes())
    if supervisor.get('isolation', {}).get('passed') is not True:
        raise ValueError('closed isolation result required: '+str(root))
    performance = json.loads((diagnostic/'performance.json').read_bytes())
    categories = performance['categories']
    steps = int(report['prediction_mj_step_calls'])
    step_cost = categories.get('mj_step', {}).get('total_sec', 0.)
    response = report['response']; lift = response.get('lift_evidence') or {}
    held = response.get('post_lift_hold_measurements')
    result = dict(run_id=report['run_id'], result=reference(report_path),
        supervisor_result=reference(root/'results.json'), model=report.get('prediction_model'),
        real_mj_step_calls=steps, simulation_time_sec=report['simulation_time_sec'],
        first_failure=report['first_failure'], component_lift_success=response.get('lift_success'),
        object_lift_mm=1000*lift['object_lift_m'] if 'object_lift_m' in lift else None,
        actual_tool_lift_mm=1000*lift['actual_tool_lift_m'] if 'actual_tool_lift_m' in lift else None,
        lost_contact_samples=lift.get('lost_contact_samples'),
        hold_measurements=held, full_task_success=None, complete_task_trials=0,
        numerical_model_qualified=False, hardware_calibrated=False,
        performance=dict(step_p50_us=categories.get('mj_step', {}).get('p50_sec', 0.)*1e6,
            step_p95_us=categories.get('mj_step', {}).get('p95_sec', 0.)*1e6,
            step_wall_sec=step_cost, physics_only_rtf=report['simulation_time_sec']/step_cost if step_cost else None,
            controller_sec=categories.get('controller', {}).get('total_sec'),
            serialization_sec=categories.get('serialization', {}).get('total_sec'),
            publication_sec=categories.get('display_state_publication', {}).get('total_sec'),
            state_measurement_sec=categories.get('state_measurement', {}).get('total_sec'),
            evaluation_wall_sec=performance['evaluation_wall_sec'],
            wait_wall_sec=performance.get('wait_wall_sec'),
            wait_reason=performance.get('wait_reason'),
            display_fps_used_as_physics_performance=False),
        raw_trajectory=report['trace'], final_state=report['final_state'])
    last_closing = None; first_lift = None; curve = []; last = None; rows = 0
    with gzip.open(diagnostic/'steps.jsonl.gz', 'rt') as stream:
        for line in stream:
            row = json.loads(line); rows += 1; last = row
            if row['phase'] == 'closing':
                last_closing = row
            if row['phase'] in ('lift', 'lift_hold'):
                if first_lift is None:
                    first_lift = row
                if rows % 20 == 0 or row is first_lift:
                    curve.append([row['simulation_time_sec'], row['object_position_m'][2],
                                  row['tool_pose'][2][3], row['phase']])
    if rows != steps:
        raise ValueError('trace step count differs')
    result['verified_trace_rows'] = rows
    if last is not None:
        result['terminal_measured_support_normal_force_n'] = last['support_normal_force_n']
        result['terminal_finger_mimic_residual_m'] = last['qpos'][6]+last['qpos'][7]
    if first_lift is not None and last_closing is not None:
        if not curve or curve[-1][0] != last['simulation_time_sec']:
            curve.append([last['simulation_time_sec'], last['object_position_m'][2], last['tool_pose'][2][3], last['phase']])
        origin = last_closing['simulation_time_sec']; z = last_closing['object_position_m'][2]
        result['plot_reference'] = dict(source='last actual closing state', simulation_time_sec=origin, object_z_m=z)
        curve = [[t-origin, 1000*(height-z), 1000*(tool-last_closing['tool_pose'][2][3]), phase]
                 for t,height,tool,phase in curve]
    if held is not None:
        result['hold_object_drop_mm'] = 1000*(held['initial_object_position_m'][2]-held['final_object_position_m'][2])
    return result, curve


def markdown(name, value):
    p = value['performance']
    return '\n'.join([
        '# '+name+'：已读取的物理实验结果', '',
        '范围：真实 MuJoCo 3.2.3 请求级物理诊断；不是完整自主抓取或实机验收。', '',
        '- run_id：`'+value['run_id']+'`',
        '- 真实步数：'+str(value['real_mj_step_calls'])+'；仿真时间：'+str(value['simulation_time_sec'])+' 秒。',
        '- 首次失败：`'+json.dumps(value['first_failure'],ensure_ascii=False)+'`',
        '- 原抬升判据结果：'+str(value['component_lift_success'])+'；目标抬升毫米：'+str(value['object_lift_mm'])+'。',
        '- 保持数据：'+json.dumps(value.get('hold_measurements'),ensure_ascii=False),
        '- 物理步 P50/P95：'+str(p['step_p50_us'])+'/'+str(p['step_p95_us'])+' 微秒；physics-only RTF：'+str(p['physics_only_rtf'])+'。',
        '- 控制器/序列化/发布耗时秒：'+str(p['controller_sec'])+'/'+str(p['serialization_sec'])+'/'+str(p['publication_sec'])+'。',
        '- 等待耗时没有独立测量，保留 null；分类计时存在嵌套，不能相加成总耗时。Windows 显示 Hz 未用于性能计算。',
        '- 轨迹：`'+value['raw_trajectory']['path']+'`；SHA256：`'+value['raw_trajectory']['sha256']+'`。',
        '- 完整任务次数：0；完整任务成功、硬件标定和数值模型资格均未宣称通过。', ''])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', type=Path, required=True)
    args = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('read-only isolated analysis required')
    out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    cases = {}; curves = {}
    for name, relative in CASES:
        cases[name], curves[name] = read_case(args.session/relative)
        write_new(out/(name+'.json'), cases[name])
        (out/(name+'.md')).write_text(markdown(name, cases[name]))
    repeated = cases['multiccd']['final_state']['sha256'] == cases['repeat']['final_state']['sha256']
    result = dict(schema=1, cases=cases, repeated_final_state_identical=repeated,
        new_physical_steps_since_r188=sum(v['real_mj_step_calls'] for k,v in cases.items() if k!='baseline'),
        complete_task_trials=0, full_task_success=None, production_deployed=False,
        blockers=['multiccd-only hold slipped 12.43 mm in five seconds',
            'NoSlip3 rejected by unchanged 0.5 mm finger mimic contract',
            'isolated learned GraspNet dependency unavailable; original task promotion blocked',
            'supplemental observation task loop and broad robustness not accepted'],
        assumptions=['A original CAD, material, drive, gravity, timestep and limits preserved',
                     'numerical contact variants remain explicit diagnostics, not calibrated models'],
        references=['https://mujoco.readthedocs.io/en/3.2.3/XMLreference.html#option-flag-multiccd',
                    'https://mujoco.readthedocs.io/en/3.2.3/modeling.html#solver-settings'])
    write_new(out/'results.json',result)
    lines=['# 隔离接触物理实验审阅', '',
        '本次分析实际读取每轮结果与原始轨迹。所有轮次保持真实失败，没有修改生产源码、安全门控或物理材料参数。', '',
        '| 对照 | 真实步数 | 目标抬升 mm | 抬升结果 | 首次失败 |',
        '|---|---:|---:|---|---|']
    for name,value in cases.items():
        lines.append('| '+name+' | '+str(value['real_mj_step_calls'])+' | '+str(value['object_lift_mm'])+' | '+str(value['component_lift_success'])+' | '+str((value['first_failure'] or {}).get('code','无'))+' |')
    lines.extend(['', '重复末态 SHA256 完全一致：'+str(repeated)+'。', '',
        '多点接触使两份原失败输入达到原抬升判据，但保持 5 秒仍下滑约 12.43 mm。NoSlip3 在第 52611 步触发 0.5 mm 夹指同步检查，未进入保持阶段；不采用该配置。', '',
        '旧碰撞反例在原模型下仍于目标穿入桌面约 4.064 mm 时拒绝；启用多点接触后不再出现此数值路径，说明它不足以单独作为几何碰撞负例。另行构造并明确标记的 Link1/目标重叠反例，在原路径碰撞检查处、零物理步时正确拒绝。', '',
        '完整自主抓取次数仍为 0。当前生产图确实复用原感知、局部候选、规划及门控，但独立物理预测不等于原任务状态机已执行。隔离环境缺少可用的真实 GraspNet 依赖；原代码保留 WSL_PREDICT_FAILED 阻断，未用空候选或历史预测伪造依赖成功。', '',
        '不继续自动改变求解参数或重跑同一失败。下一步需要解决真实夹指耦合/接触模型依据和隔离学习预测依赖，才可推进完整补视闭环验收。', '',
        '逐轮性能与来源哈希见对应 JSON；等待耗时未测得的字段保留 null。'])
    (out/'analysis_summary.md').write_text('\n'.join(lines)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 5))
    for name,label in [('baseline','Original single contact'),('multiccd','Multiple contacts: lift'),
                       ('hold','Multiple contacts: lift + hold'),('noslip3','NoSlip3: stopped by guard')]:
        points=curves[name]
        if points:ax.plot([x[0] for x in points],[x[1] for x in points],label=label)
    ax.axhline(15.,color='gray',linestyle='--',label='Original lift threshold (15 mm)')
    hold=cases['hold']['hold_measurements'];origin=cases['hold']['plot_reference']['simulation_time_sec']
    ax.axvspan(hold['initial_simulation_time_sec']-origin,hold['final_simulation_time_sec']-origin,color='gray',alpha=.10)
    ax.set(xlabel='Simulation seconds after closing',ylabel='Object rise from settled support (mm)',
           title='Measured MuJoCo trajectories — component diagnostics only')
    ax.legend(fontsize=8);ax.grid(alpha=.25);fig.tight_layout();fig.savefig(out/'object_lift_and_hold.png',dpi=150);plt.close(fig)
    write_new(out/'plot_source.json',dict(data=reference(out/'results.json'),
        plot=reference(out/'object_lift_and_hold.png'),display_sampling='every 20 actual steps plus endpoints; no interpolated physical states'))
    print(json.dumps(dict(cases=len(cases),physical_steps=result['new_physical_steps_since_r188'],
        repeat_identical=repeated,full_task_trials=0,summary=str(out/'analysis_summary.md'))))


if __name__ == '__main__':
    main()
