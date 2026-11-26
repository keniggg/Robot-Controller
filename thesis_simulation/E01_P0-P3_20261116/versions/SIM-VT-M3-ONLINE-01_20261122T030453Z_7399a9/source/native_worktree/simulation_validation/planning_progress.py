"""Human-readable status from real calls, separate from motion/success."""
LABELS={'/supervisor/check_contact_sequence':'接触轨迹检查',
        '/supervisor/check_pose_sequence_strict':'严格路径规划'}


def planning_progress(diagnostics, twin, active):
    row=diagnostics.progress() if diagnostics else dict(pending=[],completed={})
    worker=getattr(twin,'worker',None)
    predicting=bool(worker is not None and worker.lock.locked())
    row.update(prediction_in_progress=predicting,
               actual_prediction_requests=getattr(twin,'count',0),motion_active=bool(active))
    if active:label='原任务正在执行；以实际关节反馈确认运动'
    elif predicting:label='保持当前姿态，等待独立 MuJoCo 预测；预测运动不等于主场景执行'
    elif row['pending']:
        item=row['pending'][0]
        label='保持当前姿态，等待%s（本次 %.1f 秒）'%(LABELS.get(item['call'],item['call']),item['elapsed_wall_sec'])
    else:label='保持当前姿态，等待原规划状态机给出有效执行计划'
    row['label']=label
    return row
