"""Annotate a finished real state with its persisted diagnostic outcome.

No model, trajectory, sequence, clock or integration-state value is changed.
The GET-only viewer can distinguish a rejected experiment from a live hold.
"""
from copy import deepcopy
import json
from pathlib import Path

from .evidence import reference
from .experiment_capture import atomic_json


def terminal_state(frame, report):
    if frame.get('mode') != 'finished_mj_step':
        raise ValueError('only an already finished physical state may be annotated')
    if (frame.get('run_id') != report.get('run_id')
            or frame.get('model_sha256') != report.get('prediction_model', {}).get('sha256')
            or frame.get('real_mj_step_calls') != report.get('prediction_mj_step_calls')
            or frame.get('simulation_time_sec') != report.get('simulation_time_sec')):
        raise ValueError('terminal report belongs to a different physical state')
    result = deepcopy(frame)
    task = result.setdefault('telemetry', {}).setdefault('task', {})
    failure = report.get('first_failure')
    if failure:
        task.update(summary='诊断已停止：'+failure['code'],
            terminal_reason=failure['reason'], last_physical_phase=failure['phase'],
            blockers=[failure['reason'], '完整自主抓取未验证；此末帧不再推进'])
    elif report.get('evaluation_scope') == 'through_closure':
        task.update(summary='本阶段接触闭合诊断完成；抬升未测试',
            terminal_reason='requested loaded opposed closure boundary reached',
            evaluation_scope='through_closure', lift_tested=False, lift_success=None,
            blockers=['补视及完整任务状态机尚未验收；抬升阶段按用户要求延期'])
    else:
        task.update(summary='本轮物理诊断已结束；完整自主抓取未验证',
            terminal_reason='bounded diagnostic completed',
            blockers=['抬升及保持数据须按记录分析；完整视觉／补视／任务闭环未验证'])
    task.update(full_task_success=None, autonomous_grasp_started=False,
                terminal_result_scope='request-derived physical diagnostic only')
    result['terminal_outcome'] = dict(first_failure=failure,
        component_lift_success=report.get('response', {}).get('lift_success'),
        full_task_success=None)
    return result


def annotate(capture):
    root = Path(capture)
    report_path = root/'result.json'
    report = json.loads(report_path.read_bytes())
    frame = json.loads((root/'latest.json').read_bytes())
    value = terminal_state(frame, report)
    value['terminal_outcome']['result'] = reference(report_path)
    atomic_json(root/'latest.json', value)
    return dict(run_id=frame['run_id'], sequence=frame['sequence'],
                real_mj_step_calls=frame['real_mj_step_calls'], result=reference(report_path),
                physical_progress_unchanged=True, final_mode='finished_mj_step')
