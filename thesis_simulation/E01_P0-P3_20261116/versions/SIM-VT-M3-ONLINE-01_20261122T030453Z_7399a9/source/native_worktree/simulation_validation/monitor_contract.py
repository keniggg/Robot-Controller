"""Display-only interpretation of measured telemetry; never motion authority."""
import math

PHASE_LABELS = {
    'initialized': '初始化', 'gravity_hold': '重力／持位检查',
    'settle_before_pregrasp': '预抓取前稳定', 'pregrasp_motion': '移动至预抓取位',
    'pregrasp_hold': '预抓取终点稳定', 'gripper_open_motion': '开夹至原配置开口',
    'gripper_open_hold': '开夹反馈确认', 'contact_descent_motion': '补偿下降',
    'contact_descent_hold': '下降终点确认', 'close_support_preparation': '闭合前支撑检查',
    'finger_closing': '闭合夹爪', 'contact_hold': '双侧接触保持',
    'between_rounds': '轮次间歇', 'finished': '本轮已结束',
    'production_sensor_and_planning_integration': '感知与规划',
    'IDLE': '任务待命', 'SEARCH_OBJECT': '搜索目标', 'PLAN_PREGRASP': '规划预抓取',
    'MOVE_PREGRASP': '移动至预抓取位', 'APPROACH_TARGET': '接近目标',
    'COMPLIANT_CLOSE': '闭合夹爪', 'LIFT_OBJECT': '抬升目标', 'HOLDING': '保持目标',
    'SUCCESS': '原任务状态机报告成功', 'FAILED': '原任务状态机报告失败',
    'EMERGENCY_STOP': '任务停止',
}
ROUTE_LABELS = {
    'not_evaluated': '尚未判定是否需要补视',
    'direct_candidate_available': '初始视角已有候选，继续抓取检查',
    'supplement_required': '需要补充观察',
    'supplement_in_progress': '正在补充观察',
    'blocked': '当前决策受阻',
}


def observation_decision(preflight=None, *, current=False, source=None):
    """Report the observed source-policy outcome, not guessed task feasibility."""
    state = 'not_evaluated'
    reason = '本轮为物理阶段测试，尚未重新运行完整补视决策。'
    stamp = None
    if preflight:
        stamp = preflight.get('source_stamp_ns')
        if preflight.get('returned') is True:
            state = 'supplement_required'
            reason = '原补视策略返回需要新增观察；观察位与路径仍需单独检查。'
        elif (preflight.get('returned') is False and preflight.get('geometry_ok') is True
              and type(preflight.get('tabletop_candidate_count')) is int
              and preflight['tabletop_candidate_count'] > 0):
            state = 'direct_candidate_available'
            reason = '原初始视角生成了 %d 个接触候选，未在此处触发补视；不代表完整抓取已获准。' % preflight['tabletop_candidate_count']
        elif preflight.get('exception'):
            state = 'blocked'; reason = str(preflight['exception'])
        else:
            reason = '已有局部检查不足以判定单视角可抓；继续等待原策略结果。'
    evaluated = bool(current and preflight)
    return dict(schema=1, state=state, label=ROUTE_LABELS[state], reason=reason,
                evidence_scope='current_algorithm_decision' if evaluated else 'recorded_source_decision' if preflight else 'not_evaluated',
                reevaluated_in_current_run=evaluated, source_stamp_ns=stamp, source=source,
                motion_authorized=False, grasp_success=None)


def physical_fidelity(context):
    model = context['model']
    measured=bool(context.get('measured_camera'))
    return dict(schema=1, engine='MuJoCo '+context['mj'].__version__,
        physics_source='Ubuntu real mj_step', qpos_prescribed_during_stepping=False,
        target_freejoint=True, object_attachment=False, support_moved=False,
        hardware_calibrated=False, fidelity_level='CAD 与物理方程仿真；尚未完成实机一致性标定',
        timestep_sec=float(model.opt.timestep), gravity_m_s2=model.opt.gravity.tolist(),
        driver='现有位置伺服参数；尚未对 A 型硬件做动态辨识',
        contact='原模型质量、惯量和接触数值；物体材料摩擦尚无实测证书',
        camera=('已按记录的实测手眼调整安装姿态；镜头及深度噪声仍为理想模型' if measured else
                'CAD 名义针孔 RGB-D；不是已验收的真实相机噪声／手眼模型'),
        camera_mount_from_recorded_measurement=measured,
        uncalibrated=['驱动动态响应', '目标及指垫接触材料',
                     '相机深度噪声及当前安装复验' if measured else '名义相机与实测手眼差异'],
        full_real_world_equivalence_verified=False)


def format_value(value, factor=1., digits=3):
    return f'{value*factor:.{digits}f}' if type(value) in (int, float) and math.isfinite(value) else '—'


def monitor_view(frame, manifest, *, age=0., streaming=True, error='', paused=False):
    """Produce a bounded presentation model without altering input state."""
    if (frame.get('run_id') != manifest['run_id'] or
            frame.get('model_sha256') != manifest['model_sha256']):
        raise ValueError('监视数据与模型会话不一致')
    mode = frame.get('mode')
    live = bool(streaming and mode == 'live_mj_step' and age < 2. and not error and not paused)
    status = ('显示已暂停' if paused else '真实物理推进中' if live else
              '本轮已结束 · 保留实测末帧' if mode == 'finished_mj_step' else
              '已记录物理状态回放' if not streaming else '等待推进／状态已过期')
    telemetry = frame.get('telemetry') or {}
    task = telemetry.get('task') or {}
    decision = telemetry.get('observation_decision') or observation_decision()
    scope = '本轮实际决策' if decision.get('reevaluated_in_current_run') else '历史计划依据，本轮未重判'
    joints = []
    for row in telemetry.get('joints', []):
        slide = row.get('kind') == 'slide'; factor = 1000. if slide else 180./math.pi
        joints.append([row.get('name', '?'), format_value(row.get('position'), factor),
            format_value(row.get('velocity'), factor), format_value(row.get('command'), factor),
            format_value(row.get('effort')), 'mm / mm·s⁻¹ / N' if slide else '° / °·s⁻¹ / N·m'])
    camera = telemetry.get('rgbd')
    camera_note = '本会话没有发布虚拟 RGB-D'
    if camera:
        if (camera.get('run_id') != frame['run_id'] or camera.get('model_sha256') != frame['model_sha256']
                or camera.get('cycle') != frame.get('cycle')):
            raise ValueError('RGB-D 与关节状态会话或轮次不一致')
        delta = frame['simulation_time_sec']-camera['simulation_time_sec']
        if delta < -1e-9:
            raise ValueError('RGB-D 时间晚于物理状态')
        camera_note = ('虚拟相机实测帧 %s · 图像时间 %.3f s · 与关节相差 %.3f s%s' %
            (camera['frame_index'], camera['simulation_time_sec'], delta,
             ' · 图像已过期' if delta > .5 else ' · 末帧' if not live else ''))
    phase = frame.get('phase', '?')
    return dict(status=status, live=live, phase=PHASE_LABELS.get(phase, phase),
        simulation_time_sec=frame.get('simulation_time_sec'), sequence=frame.get('sequence'),
        cycle=frame.get('cycle'), physical_steps=frame.get('real_mj_step_calls'),
        contact_count=frame.get('contact_count'), task=task, joints=joints, camera=camera,
        camera_note=camera_note, decision=decision, decision_scope=scope,
        fidelity=telemetry.get('physical_fidelity') or dict(fidelity_level='本会话未提供实机一致性证据'),
        run_id=frame['run_id'], model_sha256=frame['model_sha256'])
