from types import SimpleNamespace
import threading
from simulation_validation.planning_progress import planning_progress


def test_progress_distinguishes_pending_checks_prediction_and_execution():
    diagnostic=SimpleNamespace(progress=lambda:dict(pending=[dict(call='/supervisor/check_contact_sequence',
        elapsed_wall_sec=3.5,sequence=123)],completed={'/supervisor/check_pose_sequence_strict':2}))
    twin=SimpleNamespace(count=1,worker=SimpleNamespace(lock=threading.Lock()))
    state=planning_progress(diagnostic,twin,False)
    assert '接触轨迹检查' in state['label'] and not state['motion_active']
    twin.worker.lock.acquire()
    assert '独立 MuJoCo 预测' in planning_progress(diagnostic,twin,False)['label']
    assert '原任务正在执行' in planning_progress(diagnostic,twin,True)['label']
    twin.worker.lock.release()
