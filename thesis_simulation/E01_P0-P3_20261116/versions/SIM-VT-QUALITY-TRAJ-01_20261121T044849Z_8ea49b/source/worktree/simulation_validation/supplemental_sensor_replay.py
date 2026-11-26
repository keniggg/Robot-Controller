"""Replay real simulated RGB-D through original perception/registration components.

This does not emulate the task state machine, station arrival qualification,
lease renewal or the node's recovery branches. Source timestamps are retained;
offline wall cost is measured separately. No world truth or execution authority.
"""
import argparse
from dataclasses import fields
import json
import os
from pathlib import Path
import time
from types import SimpleNamespace

from .evidence import plain, reference, write_new, read_json
from .sensor_stream import load_stream
from .unknown_consumer import install_private_world_guard


def consume(meta, arrays, settings, tracker, previous_axes):
    """Transport adapter only: all spatial decisions are source functions."""
    import numpy as np
    from alicia_grasp_modes.tabletop import segment_with_support_fallback
    from alicia_grasp_modes.rgb_instance import refine_candidate
    from alicia_flexible_grasp.vision.object_geometry import estimate_object_geometry
    camera=meta['camera'];intrinsics=[camera[n] for n in ('fx','fy','cx','cy')]
    depth=arrays['depth_raw'].astype(float)*camera['depth_scale']
    stages={};stage='segmentation';began=time.perf_counter()
    try:
        segmented=segment_with_support_fallback(depth,intrinsics,arrays['T_base_camera_link'],
            tracker.config,anchor=tracker.anchor,last=tracker.last,reference_plane_base=tracker.plane_base)
        stages[stage]=dict(candidate_count=len(segmented.candidates),metrics=plain(segmented.metrics),
            wall_sec=time.perf_counter()-began)
        stage='target_tracking';candidate,status=tracker.choose(segmented,depth.shape)
        stages[stage]=dict(status=status)
        if candidate is None:raise ValueError(status)
        stage='rgb_instance_refinement';began=time.perf_counter()
        if settings['unknown_perception'].get('rgb_instance_refinement',True):
            candidate=refine_candidate(arrays['color_bgr'],depth,intrinsics,arrays['T_base_camera_link'],
                                       candidate,tracker.config)
        stages[stage]=dict(wall_sec=time.perf_counter()-began,metrics=plain(candidate.metrics))
        stage='object_geometry';began=time.perf_counter()
        mask=np.asarray(candidate.mask,dtype=np.uint8)
        optical_to_link=np.eye(4);optical_to_link[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]]
        geometry=estimate_object_geometry(depth_raw=arrays['depth_raw'],
            target_depth_raw=np.where(mask>0,arrays['depth_raw'],0).astype(np.uint16),
            object_mask=mask,bbox=candidate.bbox,intrinsics=SimpleNamespace(**camera),
            depth_scale=camera['depth_scale'],T_base_camera=arrays['T_base_camera_link']@optical_to_link,
            source_mode='instance_mask',previous_axes_base=previous_axes,**settings['geometry'])
        stages[stage]=dict(ok=bool(geometry.ok),wall_sec=time.perf_counter()-began)
        if not geometry.ok:raise ValueError(geometry.failure_code+': '+geometry.failure_reason)
        y,x=np.nonzero(mask)
        clearance=int(min(x.min(),y.min(),mask.shape[1]-1-x.max(),mask.shape[0]-1-y.max()))
        return dict(stages=stages,first_failure_stage=None),geometry,clearance
    except ValueError as exc:
        return dict(stages=stages,first_failure_stage=stage,failure_reason=str(exc)),None,None


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for n in ('stream','config','private-root'):p.add_argument('--'+n,type=Path,required=True)
    p.add_argument('--reference-after-sec',type=float,required=True)
    p.add_argument('--arrival-after-sec',type=float,required=True)
    p.add_argument('--max-frames',type=int,default=256)
    args=p.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('isolated replay required')
    if not 0<=args.reference_after_sec<args.arrival_after_sec or not 1<=args.max_frames<=256:
        raise ValueError('bounded source-derived diagnostic phase times required')
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    reads=install_private_world_guard(args.private_root,args.stream,args.config,output)
    settings=json.loads(args.config.read_bytes())
    if set(settings)!={'unknown_perception','geometry','configuration_source'}:
        raise ValueError('unexpected consumer configuration fields')
    from alicia_grasp_modes.tabletop import Config,TargetTracker
    from alicia_flexible_grasp.vision.multiview_surface import (
        SurfaceView,fused_surface_from_view,append_registered_view,surface_provenance_audit)
    from alicia_flexible_grasp.vision.target_observation import TargetTrackIdentity
    from .replay import original_module
    from .transport import parameter_tree
    original=original_module('_simulation_sequence_original_remote','src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py')
    params=read_json(settings['configuration_source']['record'])['parameters']
    policy=original.load_multiview_registration_config(parameter_tree(params)['grasp_6d']['remote'])
    config=Config(**{f.name:settings['unknown_perception'][f.name] for f in fields(Config)
                    if f.name in settings['unknown_perception']})
    tracker=TargetTracker(config);previous_axes=None;first=None;surface=None;rows=[];registrations=[]
    identity=None;run_id=None;first_failure=None;count=0;begin=time.perf_counter()
    write_new(output/'configuration_criteria.json',dict(configuration=reference(args.config),
        sensor_stream=reference(args.stream/'frames.jsonl'),reference_after_sec=args.reference_after_sec,
        arrival_after_sec=args.arrival_after_sec,max_frames=args.max_frames,
        registration_policy=plain(policy),original_source=reference(Path(original.__file__)),
        fail_fast=True,success=None,task_state_machine_tested=False,
        node_recovery_branches_tested=False,live_sensor_cadence_tested=False))
    with (output/'events.jsonl').open('x',buffering=1) as events:
        for recorded,meta,arrays in load_stream(args.stream):
            count+=1
            if count>args.max_frames:raise ValueError('recorded frame budget exceeded')
            run_id=meta['run_id']
            if meta['simulation_time_sec']+1e-9<args.reference_after_sec:continue
            if identity is None:identity=TargetTrackIdentity(epoch=meta['stamp_ns'],track_id=run_id)
            row,geometry,clearance=consume(meta,arrays,settings,tracker,previous_axes)
            row.update(frame_index=recorded['frame_index'],source_stamp_ns=meta['stamp_ns'],
                       simulation_time_sec=meta['simulation_time_sec'],packet=recorded['packet'])
            rows.append(row)
            if row['first_failure_stage']:
                first_failure=dict(frame_index=recorded['frame_index'],stage=row['first_failure_stage'],
                                   reason=row['failure_reason']);events.write(json.dumps(row,allow_nan=False)+'\n');break
            previous_axes=geometry.axes_base
            row['measured_geometry']=dict(center_base=plain(geometry.center_base),
                size_xyz_m=plain(geometry.size_xyz_m),support_normal_base=plain(geometry.support_normal_base),
                support_offset_m=geometry.support_offset_m,points=len(geometry.object_points_base),edge_clearance_px=clearance)
            view=SurfaceView(identity,meta['stamp_ns'],geometry.object_points_base,geometry.support_normal_base,
                             float(geometry.support_offset_m),clearance)
            if first is None:
                first=view;surface=fused_surface_from_view(view)
                write_new(output/'reference_geometry.json',plain(geometry))
            elif meta['simulation_time_sec']+1e-9>=args.arrival_after_sec:
                tick=time.perf_counter();registration,surface=append_registered_view(surface,first,view,policy)
                audit=plain(registration);audit['wall_sec']=time.perf_counter()-tick
                audit['source_stamp_ns']=meta['stamp_ns'];audit['frame_index']=recorded['frame_index']
                registrations.append(audit);row['registration']=audit
                write_new(output/('arrival_geometry_%06d.json'%recorded['frame_index']),plain(geometry))
                if not registration.ok:
                    first_failure=dict(frame_index=recorded['frame_index'],stage='surface_registration',reason=registration.code)
                    events.write(json.dumps(row,allow_nan=False)+'\n');break
            events.write(json.dumps(row,allow_nan=False)+'\n')
    if first_failure is None and not registrations:
        first_failure=dict(stage='arrival_not_evaluated',reason='no qualified arrival frame reached')
    result=dict(schema=1,kind='original_spatial_components_on_actual_simulated_sensor_stream',run_id=run_id,
        frames_read=count,frames_evaluated=len(rows),rows=rows,registrations=registrations,
        first_failure=first_failure,wall_sec=time.perf_counter()-begin,
        surface_provenance=surface_provenance_audit(surface) if surface is not None else None,
        private_record_reads=sorted(set(reads)),source_stamps_preserved=True,
        task_state_machine_tested=False,node_recovery_branches_tested=False,live_sensor_cadence_tested=False,
        hardware_connected=False,scene_truth_received=False,full_task_trials=0,success=None)
    write_new(output/'results.json',result)
    (output/'trajectory.jsonl').touch(exist_ok=False)
    (output/'analysis_summary.md').write_text('真实虚拟 RGB-D 的原算法空间组件回放；完整任务和实时交接未验收。\n\n'+
        json.dumps({k:v for k,v in result.items() if k not in ('rows','private_record_reads')},ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(run_id=run_id,frames_evaluated=len(rows),first_failure=first_failure,
                         arrivals=len(registrations)),ensure_ascii=False))


if __name__=='__main__':main()
