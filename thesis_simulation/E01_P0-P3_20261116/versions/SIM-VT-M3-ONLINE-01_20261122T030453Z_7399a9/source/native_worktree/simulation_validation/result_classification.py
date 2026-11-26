"""Classify saved outcomes without changing verdicts or historical evidence."""


def classify(error, returncode, isolation, worker):
    expected_host_timeout=(isinstance(error,dict) and error.get('type')=='TimeoutError'
                           and error.get('message')=='overall_wall_budget')
    if ((error and not expected_host_timeout) or returncode or not isolation
            or not isolation.get('passed') or not worker):
        return 'infrastructure_error'
    terms = [row.get('termination', '') for row in worker.get('rounds', [])]
    if worker.get('completed_without_numeric_or_limit_failure'):
        return 'infrastructure_error' if expected_host_timeout else 'completed_component_measurement'
    if any(term in ('NONFINITE_STATE', 'CONTROL_LIMIT', 'NUMERICAL_INSTABILITY',
                    'MUJOCO_NUMERICAL_INSTABILITY','CONTROLLER_REWROTE_DYNAMIC_STATE',
                    'SIMULATION_CLOCK_RESET','STEP_WATCHDOG','PHYSICAL_APERTURE_LIMIT',
                    'PHYSICAL_JOINT_LIMIT','ACTUATOR_FORCE_LIMIT','FORBIDDEN_SUPPORT_OR_EXTERNAL_FORCE',
                    'ARM_SPEED_DIVERGENCE','ARM_TRACKING_ERROR','FINGER_TRACKING_ERROR',
                    'FINGER_MIMIC_RESIDUAL') for term in terms):
        return 'baseline_limit_or_numeric_stop'
    if any(term.startswith(('A_DYNAMIC_TWIN_GATE_UNIMPLEMENTED',
                            'VIRTUAL_TRAJECTORY_CONTROLLER_NOT_IMPLEMENTED',
                            'PROCESS_LOCAL_MOVEIT_PATH_BACKEND_NOT_IMPLEMENTED')) for term in terms):
        return 'blocked_unimplemented_simulation_boundary'
    if any(term.startswith('ORIGINAL_PLANNING_RETURNED_WITHOUT_EXECUTABLE_PLAN') for term in terms):
        return 'production_planning_rejected'
    if any(term=='PRODUCTION_TARGET_RETIRED_REQUIRES_NEW_GENERATION' for term in terms):
        return 'production_perception_rejected'
    if any(term.startswith('ORIGINAL_TASK_RETURNED:') for term in terms):
        return 'production_task_returned'  # The original response is recorded separately; no physical success inference.
    if any(term.startswith('ASYNC_CALLBACK_FAILED:') for term in terms):
        return 'production_callback_failed'
    if any(term in ('WALL_BUDGET', 'ORIGINAL_PREVIEW_WAIT_TIMEOUT') for term in terms):
        return 'bounded_timeout'
    if expected_host_timeout:
        return 'infrastructure_error'  # Missing cooperative timeout evidence.
    return 'run_stopped_unclassified'
