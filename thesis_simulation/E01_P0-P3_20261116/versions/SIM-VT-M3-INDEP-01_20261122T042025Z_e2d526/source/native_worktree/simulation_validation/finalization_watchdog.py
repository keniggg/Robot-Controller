"""Finite record-sealing grace after the physical owner has stopped stepping."""
import math


def closing_reserve(process_rgbd, wall_sec):
    if (type(process_rgbd) is not bool or type(wall_sec) not in (int,float)
            or not math.isfinite(wall_sec) or wall_sec <= 0):
        raise ValueError('explicit finite finalization resource budget required')
    if process_rgbd:
        if wall_sec <= 60.: raise ValueError('process RGB-D needs room for its 60-second sealing reserve')
        return 60.
    return min(10., wall_sec*.2)


def validate_completion(marker,run_id,last_real_steps,now_ns,grace_sec):
    if (marker.get('kind')!='mujoco_physical_stepping_finished' or marker.get('run_id')!=run_id
            or type(marker.get('real_steps')) is not int or marker['real_steps']<last_real_steps
            or type(marker.get('finished_monotonic_ns')) is not int
            or not 0<marker['finished_monotonic_ns']<=now_ns
            or type(grace_sec) not in (int,float) or not math.isfinite(grace_sec) or not 0<grace_sec<=10.):
        raise ValueError('invalid physical-owner completion record')
    if now_ns-marker['finished_monotonic_ns']>round(grace_sec*1e9):
        raise TimeoutError('worker_finalization_timeout')
    return True
