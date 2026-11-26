"""Exact recorded RGB-D window replay with a derived missing-background fault.

Reuses the existing offline RGB-D reconstruction and production fusion/geometry.
This tests image input failure, not a rendered camera or a physics simulator.
"""
import argparse
import ast
from copy import deepcopy
import hashlib
import io
import json
import os
from pathlib import Path
from types import SimpleNamespace
from functools import partial

from .catalog import load_catalog
from .evidence import checked_path, read_json, reference, write_new, digest, plain
from .transport import parameter_tree


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--catalog',type=Path,required=True)
    parser.add_argument('--case',required=True)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('isolated entry required')
    import numpy as np
    import rosbag
    from cv_bridge import CvBridge
    from alicia_flexible_grasp.vision.target_observation import TargetTrackIdentity
    import replay_grasp_registration_bag as production_replay
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    case=next(c for c in load_catalog(args.catalog)['cases'] if c['id']==args.case)
    audit=read_json(case['replay_geometry_ref'])
    stamps=audit['pipeline_funnel']['snapshot_evidence']['source_stamp_ns']
    bag_path=checked_path(case['bag_ref'])
    track_ids=set();metadata=[]
    with rosbag.Bag(str(bag_path),'r') as bag:
        for topic,message,received in bag.read_messages(topics=['/grasp_6d/object_geometry','/grasp_record/camera_runtime_metadata']):
            if topic=='/grasp_record/camera_runtime_metadata':
                value=json.loads(message.data)
                if value.get('status')=='available' and value.get('read_error') is None:
                    stream=io.BytesIO();message.serialize(stream)
                    metadata.append(dict(bag_receive_ns=received.to_nsec(),value=value,
                        serialized_sha256=hashlib.sha256(stream.getvalue()).hexdigest()))
            elif message.header.stamp.to_nsec()==stamps[-1]:
                track_ids.add(message.target_track_id)
    if len(track_ids)!=1 or not next(iter(track_ids)):
        raise ValueError('exact recorded target identity unavailable')
    identity=TargetTrackIdentity(audit['target_epoch'],next(iter(track_ids)))
    frames,joints,buffer,files=production_replay.read_sources(bag_path,stamps)
    tree=parameter_tree(read_json(case['params_ref'])['parameters'])
    before=[m for m in metadata if m['value']['parameter_read_interval']['finished']['ros_time_ns']<=stamps[0]]
    after=[m for m in metadata if m['value']['parameter_read_interval']['started']['ros_time_ns']>=stamps[-1]]
    if not before or not after:
        raise ValueError('runtime camera parameter snapshots do not bracket the source window')
    first=max(before,key=lambda m:m['bag_receive_ns']);last=min(after,key=lambda m:m['bag_receive_ns'])
    fields=('width','height','fx','fy','cx','cy','depth_scale')
    camera=first['value']['parameters']
    effective={key:camera[key] for key in fields}
    bracket=[m for m in metadata if first['bag_receive_ns']<=m['bag_receive_ns']<=last['bag_receive_ns']]
    for m in bracket:
        value=m['value']['parameters']
        if {key:value[key] for key in fields}!=effective:
            raise ValueError('runtime intrinsics changed within source-window bracket')
        activation=int(value['runtime_profile']['geometry_activation_stamp_ns'])
        if activation>stamps[0]:
            raise ValueError('runtime geometry activation is newer than source frames')
    camera_binding=write_new(output/'camera_parameter_binding.json',dict(
        before=first,after=last,effective_intrinsics=effective,
        startup_intrinsics={key:tree['camera'][key] for key in fields},
        restored_from_recorded_runtime_parameters=True,
        image_resized=False,depth_rescaled=False,
        evidence_limit='bracketing parameter snapshots and activation stamp; not per-exposure SDK association'))
    params=dict(remote=tree['grasp_6d']['remote'],camera=camera,perception=tree['perception'])
    # The old replay tool predates the production footprint argument. Reuse
    # the exact current call expression rather than its legacy default or a
    # copied numerical footprint. No production file/function is changed.
    from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry, ANALYTICAL_SUPPORT_CLEARANCE_M
    g=params['remote']['gripper_geometry']
    gripper=GripperGeometry(g['max_inner_gap_m'],g['width_safety_margin_per_side_m'],
        np.asarray(g['finger_box_xyz_m']),np.asarray(g['palm_box_xyz_m']),
        g.get('support_clearance_m',ANALYTICAL_SUPPORT_CLEARANCE_M))
    production_path=Path(__file__).resolve().parents[1]/'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py'
    source_text=production_path.read_text();tree_ast=ast.parse(source_text,filename=str(production_path))
    expressions=[kw.value for node in ast.walk(tree_ast) if isinstance(node,ast.Call)
        and isinstance(node.func,ast.Name) and node.func.id=='estimate_object_geometry'
        for kw in node.keywords if kw.arg=='support_minimum_span_m']
    if len(expressions)!=1:raise ValueError('production support-span call is ambiguous')
    expression=expressions[0]
    support_span=eval(compile(ast.Expression(expression),str(production_path),'eval'),
        {'__builtins__':{},'max':max,'float':float},{'self':SimpleNamespace(gripper_geometry=gripper)})
    original_estimator=production_replay.estimate_object_geometry
    production_replay.estimate_object_geometry=partial(original_estimator,support_minimum_span_m=support_span)
    call_binding=dict(production_source=reference(production_path),line=expression.lineno,
        original_expression=ast.get_source_segment(source_text,expression),support_minimum_span_m=support_span,
        legacy_tool_omitted_this_keyword=True,original_estimator_reused=True)
    fault_frames=deepcopy(frames)
    bridge=CvBridge();edits=[];sources=[]
    for stamp in stamps:
        messages=frames[stamp]
        for topic,message in messages.items():
            stream=io.BytesIO();message.serialize(stream)
            sources.append(dict(source_stamp_ns=message.header.stamp.to_nsec(),topic=topic,
                payload_sha256=hashlib.sha256(stream.getvalue()).hexdigest()))
        depth=bridge.imgmsg_to_cv2(messages[production_replay.DEPTH],'passthrough')
        mask=bridge.imgmsg_to_cv2(messages[production_replay.MASK],'mono8')
        changed=depth.copy();changed[mask==0]=0
        if not np.array_equal(changed[mask!=0],depth[mask!=0]):
            raise ValueError('fault changed target depth pixels')
        derived=bridge.cv2_to_imgmsg(changed,encoding=messages[production_replay.DEPTH].encoding)
        derived.header=deepcopy(messages[production_replay.DEPTH].header)
        fault_frames[stamp][production_replay.DEPTH]=derived
        path=output/('support_missing_depth_%d.npy'%stamp)
        with path.open('xb') as stream:np.save(stream,changed,allow_pickle=False)
        edits.append(dict(stamp_ns=stamp,operation='set recorded depth outside original instance mask to zero',
            changed_pixel_count=int(np.count_nonzero((mask==0)&(depth!=0))),
            target_pixels_preserved=True,original_depth_sha256=hashlib.sha256(depth.tobytes()).hexdigest(),
            injected_depth=reference(path),original_depth_dtype=str(depth.dtype),shape=list(depth.shape)))
    def rebuild(value):
        try:
            view,details=production_replay.rebuild_fused_view(stamps,value,joints,buffer,params,identity)
            return dict(ok=True,view=plain(view),details=plain(details))
        except ValueError as exc:
            return dict(ok=False,reason=str(exc))
    baseline=[rebuild(frames) for _ in range(2)]
    fault=[rebuild(fault_frames) for _ in range(2)]
    baseline_repeat=digest(baseline[0])==digest(baseline[1])
    fault_repeat=digest(fault[0])==digest(fault[1])
    support_rejected=not fault[0]['ok'] and 'SUPPORT' in fault[0].get('reason','').upper()
    result=dict(schema=1,case_id=case['id'],kind='recorded_rgbd_production_fusion_geometry_fault',
        passed=baseline[0]['ok'] and baseline_repeat and fault_repeat and support_rejected,
        bag_ref=case['bag_ref'],params_ref=case['params_ref'],audit_ref=case['replay_geometry_ref'],
        camera_parameter_binding=camera_binding,
        production_geometry_call_binding=call_binding,
        source_window_stamps_ns=stamps,identity=plain(identity),source_payloads=sources,edits=edits,
        baseline_deterministic=baseline_repeat,fault_deterministic=fault_repeat,
        baseline=baseline[0],support_missing=fault[0],support_missing_rejected=support_rejected,
        source_timestamps_rewritten=False,physics_rendered=False,task_end_to_end=False,
        limitation='previous OBB axes not reconstructed; this is the recorded source window, not every historically rejected frame')
    write_new(output/'rgbd_fault_result.json',result)
    print(json.dumps(dict(case=case['id'],passed=result['passed'],baseline_ok=baseline[0]['ok'],
        fault=fault[0] if not fault[0]['ok'] else dict(ok=True)),ensure_ascii=False))
    return 0 if result['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
