"""Separate unknown-object consumer: sensors in, production perception out.

No world builder, MJCF, object dimensions, object pose or simulator mask may be
read here. This is a perception component entry, not a fabricated task runner.
"""
import argparse
from dataclasses import fields
import json
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace

from .evidence import plain, reference, write_new
from .unknown_packet import load_packet


def install_private_world_guard(private_root, packet, config, output):
    root=private_root.resolve();allowed=[packet.resolve(),config.resolve(),output.resolve(),
        Path(os.environ['INTEGRATED_SOURCE_MANIFEST']).resolve()]
    private_sources={'regular_box_scenarios.py','virtual_rgbd.py'}
    reads=[]
    def audit(event,args):
        if event!='open' or not args or not isinstance(args[0],(str,bytes,os.PathLike)):return
        path=Path(os.fsdecode(args[0])).resolve()
        if path.name in private_sources and path.parent.name=='simulation_validation':
            raise PermissionError('unknown algorithm cannot read private scene-generation code')
        if path==root or root in path.parents:
            if not any(path==a or a in path.parents for a in allowed):
                raise PermissionError('unknown algorithm cannot read private world or evaluation artifacts: '+str(path))
            reads.append(str(path))
    sys.addaudithook(audit)
    return reads


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--packet',type=Path,required=True)
    parser.add_argument('--config',type=Path,required=True)
    parser.add_argument('--private-root',type=Path,required=True)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('isolated sensor consumer required')
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    reads=install_private_world_guard(args.private_root,args.packet,args.config,output)
    meta,arrays=load_packet(args.packet)
    cfg=json.loads(args.config.read_bytes())
    if set(cfg)!={'unknown_perception','geometry','configuration_source'}:
        raise ValueError('unexpected consumer configuration fields')
    import numpy as np
    from alicia_grasp_modes.tabletop import Config,TargetTracker,segment_with_support_fallback
    from alicia_grasp_modes.rgb_instance import refine_candidate
    from alicia_flexible_grasp.vision.object_geometry import estimate_object_geometry
    config=Config(**{f.name:cfg['unknown_perception'][f.name] for f in fields(Config) if f.name in cfg['unknown_perception']})
    camera=meta['camera'];k=[camera[n] for n in ('fx','fy','cx','cy')]
    depth=arrays['depth_raw'].astype(float)*camera['depth_scale']
    result=dict(schema=1,run_id=meta['run_id'],kind='production_unknown_perception_on_virtual_rgbd',
        object_known_to_algorithm=False,scene_truth_received=False,grasp_executed=False,
        lift_tested=False,full_task_end_to_end=False,first_failure_stage=None,
        sensor_packet=reference(args.packet/'sensor.json'),algorithm_input_keys=sorted(arrays),
        source_stamp_ns=meta['stamp_ns'],simulation_time_sec=meta['simulation_time_sec'],
        production_configuration=reference(args.config),stages={})
    stage='segmentation';begun=time.perf_counter()
    try:
        segmented=segment_with_support_fallback(depth,k,arrays['T_base_camera_link'],config)
        result['stages'][stage]=dict(candidate_count=len(segmented.candidates),metrics=plain(segmented.metrics),
            estimated_support_plane_base=segmented.plane_base.tolist(),wall_sec=time.perf_counter()-begun)
        stage='initial_target_selection';tracker=TargetTracker(config)
        candidate,status=tracker.choose(segmented,depth.shape)
        result['stages'][stage]=dict(status=status)
        if candidate is None:raise ValueError(status)
        stage='rgb_instance_refinement';started=time.perf_counter()
        if cfg['unknown_perception'].get('rgb_instance_refinement',True):
            candidate=refine_candidate(arrays['color_bgr'],depth,k,arrays['T_base_camera_link'],candidate,config)
        result['stages'][stage]=dict(wall_sec=time.perf_counter()-started,metrics=plain(candidate.metrics))
        mask=np.asarray(candidate.mask,dtype=np.uint8)
        np.savez_compressed(output/'estimated_instance.npz',mask=mask)
        stage='object_geometry';started=time.perf_counter()
        optical_to_link=np.eye(4);optical_to_link[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]]
        geometry=estimate_object_geometry(depth_raw=arrays['depth_raw'],
            target_depth_raw=np.where(mask>0,arrays['depth_raw'],0).astype(np.uint16),
            object_mask=mask,bbox=candidate.bbox,intrinsics=SimpleNamespace(**camera),depth_scale=camera['depth_scale'],
            T_base_camera=arrays['T_base_camera_link']@optical_to_link,source_mode='instance_mask',
            previous_axes_base=None,**cfg['geometry'])
        write_new(output/'estimated_geometry.json',plain(geometry))
        result['stages'][stage]=dict(ok=bool(geometry.ok),wall_sec=time.perf_counter()-started)
        if not geometry.ok:raise ValueError(geometry.failure_code+': '+geometry.failure_reason)
        stage='local_grasp_proposals';started=time.perf_counter()
        from .replay import original_module
        from .transport import parameter_tree
        from .evidence import read_json
        from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry,ANALYTICAL_SUPPORT_CLEARANCE_M
        from alicia_flexible_grasp.grasp.tabletop_geometry_candidates import generate_tabletop_proposals,materialize_tabletop_candidates
        original=original_module('_simulation_original_remote','src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py')
        remote=parameter_tree(read_json(cfg['configuration_source']['record'])['parameters'])['grasp_6d']['remote'];g=remote['gripper_geometry']
        gripper=GripperGeometry(max_inner_gap_m=g['max_inner_gap_m'],jaw_clearance_each_side_m=g['width_safety_margin_per_side_m'],
            finger_size_xyz_m=np.asarray(g['finger_box_xyz_m']),palm_size_xyz_m=np.asarray(g['palm_box_xyz_m']),
            support_clearance_m=g.get('support_clearance_m',ANALYTICAL_SUPPORT_CLEARANCE_M))
        opening=original.load_opening_fit_clearance_config(g,gripper)
        enabled,proposal_config,merge=original.load_tabletop_geometry_config(remote,gripper,opening)
        normal=geometry.support_normal_base;point=-geometry.support_offset_m*normal/float(normal@normal)
        generated=generate_tabletop_proposals(object_points_base=geometry.object_points_base,
            obb_center_base=geometry.center_base,R_base_obb=geometry.axes_base,obb_size_xyz_m=geometry.size_xyz_m,
            support_point_base=point,support_normal_base=normal,config=proposal_config)
        candidates=[]
        if enabled and generated.ok:
            for proposal in generated.proposals:
                candidates.extend(materialize_tabletop_candidates(proposal,point,normal,gripper,
                    approach_tilt_degrees=proposal_config.approach_tilt_degrees))
        write_new(output/'estimated_candidates.json',dict(generation=plain(generated),
            candidates=plain(candidates),gripper=plain(gripper),configuration=plain(proposal_config),
            sensor_stamp_ns=meta['stamp_ns'],scope='original local geometry proposals only; no motion authority',
            collision_and_supplemental_paths_validated=False))
        result['stages'][stage]=dict(enabled=enabled,proposal_count=len(generated.proposals),candidate_count=len(candidates),
            failure_code=generated.failure_code,wall_sec=time.perf_counter()-started)
        if not generated.ok:raise ValueError(generated.failure_code+': '+generated.failure_reason)
        result['next_unimplemented_stage']='isolated_complete_task_state_machine_and_MoveIt'
    except ValueError as exc:
        result.update(first_failure_stage=stage,failure_reason=str(exc))
    result['wall_sec']=time.perf_counter()-begun
    result['private_record_reads']=sorted(set(reads))
    write_new(output/'results.json',result)
    (output/'events.jsonl').write_text(json.dumps(dict(run_id=meta['run_id'],event='perception_finished',
        monotonic_ns=time.monotonic_ns(),first_failure_stage=result['first_failure_stage']))+'\n')
    (output/'trajectory.jsonl').touch(exist_ok=False)
    (output/'analysis_summary.md').write_text('未知物体算法仅接收虚拟传感器输入；未执行抓取或抬升。\n\n'
        +json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(run_id=meta['run_id'],first_failure_stage=result['first_failure_stage'],
        grasp_executed=False,full_task_end_to_end=False),ensure_ascii=False))


if __name__=='__main__':main()
