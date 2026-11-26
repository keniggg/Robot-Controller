"""First rendering of closed, checked physical states, without prior image claims.

The baseline uses the existing physics worker's fixed targets, controller and
every per-step check. This module neither steps nor renders. Its source epoch
is the initial capture's recorded UTC time; all requested stamps are frozen
before the first GPU render and are never replaced with rendering time.
"""
import json
import math
from pathlib import Path

from .evidence import canonical,checked_path,reference,write_new


def validate_baseline(args):
    required=('headless','qualify_stability','mimic_solver_contrast','initial_scene',
        'world_object','nominal_camera_registration','measured_camera_configuration')
    forbidden=('production_graph_config','virtual_execution','telemetry_rgbd','render_session',
        'pipelined_rgbd','process_rgbd','record_sensor_stream','export_sensor_packet','audit_only',
        'trajectory_component','motion_stage','initial_checkpoint','closure_phase_study',
        'closure_phase_qualification','twin_qualification','twin_scene_manifest','gpu_inference_channel',
        'complete_task_study','observation_task_study','observation_sensor_continuity',
        'observation_sensor_stress','sensor_fault','pace','diagnostic_rgbd_hz',
        'pixel_dedup_compute','observation_search_process','parallel_observation_directions',
        'exact_prefix_derivative_proof','graph_direct_pipe','graph_connection_delivery','graph_source_speed_profiles')
    if (not all(getattr(args,k,None) for k in required)
            or any(getattr(args,k,None) for k in forbidden)
            or args.rounds!=1 or args.time_scale!=1. or args.task_clock!='wall'
            or args.profile!='mimic_adjacent_implicit' or args.opening_m!=.045
            or args.graph_thread_switch_ms!=0 or args.idle_planning_delay_ms!=0.
            or args.private_memory_policy!='default'
            or type(args.round_sim_sec) not in (int,float) or not 0.<args.round_sim_sec<=8.
            or type(args.max_wall_sec) not in (int,float) or not 0.<args.max_wall_sec<=90.):
        raise ValueError('state baseline requires one <=8s fixed-target checked headless run; no task, images or motion component')


def build_inputs(source):
    source=Path(source).resolve(strict=True)
    refs={name:reference(source/path) for name,path in (
        ('manifest','scene/manifest.json'),('trace','round_00/trajectory.jsonl'),
        ('initial_capture','scene/frames.json'),('worker_result','worker_results.json'),
        ('isolation_result','isolation_result.json'),('configuration','configuration_criteria.json'))}
    read=lambda name:json.loads(checked_path(refs[name]).read_bytes())
    cfg=read('configuration');result=read('worker_result');isolated=read('isolation_result')
    manifest=read('manifest');initial=read('initial_capture')
    if (cfg.get('render_state_baseline') is not True or cfg.get('telemetry_rgbd') is not False
            or cfg.get('virtual_execution') is not False or cfg.get('production_graph_config')
            or not 0.<cfg.get('round_sim_sec',0)<=8. or not cfg.get('qualification_enabled')
            or isolated.get('passed') is not True or isolated.get('returncode')!=0
            or isolated.get('source_changed') or isolated.get('boundary_attempts') or isolated.get('import_violations')):
        raise ValueError('completed isolated fixed-target state baseline required')
    if len(result.get('rounds',[]))!=1:raise ValueError('one completed physical round required')
    outcome=result['rounds'][0]
    if (outcome.get('termination')!='completed' or outcome.get('numeric_and_limits_completed') is not True
            or outcome.get('stability_qualified') is not True or outcome.get('qpos_written_after_reset') is not False):
        raise ValueError('original physical and stability checks must pass')
    if (len(initial)!=1 or initial[0].get('real_mj_step_calls')!=0
            or initial[0].get('simulation_time_sec')!=0. or initial[0].get('state',[None])[0]!=0.
            or initial[0].get('run_id')!=manifest['run_id']):
        raise ValueError('exact original initial capture required')
    epoch=initial[0].get('producer_utc_ns')
    if type(epoch) is not int or epoch<=0:raise ValueError('recorded positive initial epoch required')
    rows=[];previous=0.
    with checked_path(refs['trace']).open() as stream:
        for index,line in enumerate(stream,1):
            row=json.loads(line);state=row.get('state',[]);seconds=row.get('simulation_time_sec')
            if (row.get('run_id')!=manifest['run_id'] or row.get('model_sha256')!=manifest['model_sha256']
                    or row.get('real_mj_step_calls')!=index or row.get('round_step')!=index
                    or row.get('cycle')!=0 or row.get('phase')!='gravity_hold' or row.get('mode')!='live_mj_step'
                    or row.get('hardware_connected') is not False or len(state)!=manifest['state_size']
                    or any(type(x) not in (int,float) or not math.isfinite(x) for x in state)
                    or state[0]!=seconds or not previous<seconds<=cfg['round_sim_sec']+1e-8):
                raise ValueError('historical physical trace identity/order/scope differs')
            previous=seconds;rows.append(row)
    if len(rows)<120 or len(rows)!=result.get('total_physical_steps'):
        raise ValueError('at least 120 distinct checked physical states required')
    captures=[]
    for number in range(120):
        index=round(number*(len(rows)-1)/119);row=rows[index]
        captures.append(dict(original_frame_index=row['real_mj_step_calls'],sequence=row['sequence'],
            cycle=0,simulation_time_sec=row['simulation_time_sec'],epoch_ns=epoch,
            stamp_ns=epoch+round(row['simulation_time_sec']*1e9),state=row['state'],
            source_trace_line=index+1,source_producer_utc_ns=row['producer_utc_ns'],
            source_producer_monotonic_ns=row['producer_monotonic_ns']))
    return dict(schema=1,kind='historical_state_gpu_render_qualification',capture_source='actual_physics_states',
        prior_images_available=False,captures=captures,**refs,selected_count=120,
        selection='120 evenly indexed distinct actual states from one closed fixed-target physical baseline',
        source_clock='recorded initial capture UTC epoch + actual MuJoCo state time; frozen before rendering; no prior image headers exist',
        original_capture_hz=None,complete_task_trials=0,new_physics_steps=0)


def prepare(source,output):
    value=build_inputs(source);write_new(output,value);return value


def validate_inputs(inputs):
    source=checked_path(inputs['trace']).parent.parent
    expected=build_inputs(source)
    if canonical(inputs)!=canonical(expected):
        raise ValueError('frozen state-history fields differ from actual source records')
