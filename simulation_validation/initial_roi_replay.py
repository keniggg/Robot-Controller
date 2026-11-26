"""Compare initial search domains on an immutable real virtual-camera packet."""
import argparse
from dataclasses import fields
import json
import os
from pathlib import Path
import time

import numpy as np

from .evidence import digest, plain, reference, write_new
from .initial_acquisition_roi import make_variant
from .initial_target_selection import tracker_class
from .perception_configuration import extract
from .unknown_consumer import install_private_world_guard
from .unknown_packet import load_packet


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--packet',type=Path,required=True)
    parser.add_argument('--configuration',type=Path,required=True)
    parser.add_argument('--private-root',type=Path,required=True)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    reads=install_private_world_guard(args.private_root,args.packet,args.configuration,output)
    from alicia_grasp_modes.tabletop import Config,TargetTracker,segment_with_support_fallback
    meta,arrays=load_packet(args.packet);settings=extract(args.configuration)['unknown_perception']
    config=Config(**{f.name:settings[f.name] for f in fields(Config) if f.name in settings})
    camera=meta['camera'];depth=arrays['depth_raw'].astype(float)*camera['depth_scale']
    arguments=(depth,[camera[k] for k in ('fx','fy','cx','cy')],arrays['T_base_camera_link'],config)
    variant,audit=make_variant(segment_with_support_fallback)
    results={};selected={};segmented={}
    for name,fn in [('original',segment_with_support_fallback),('full_frame_initial',variant)]:
        tick=time.perf_counter()
        try:
            value=fn(*arguments);segmented[name]=value
            chosen,reason=tracker_class(TargetTracker)(config).choose(value,depth.shape)
            selected[name]=chosen
            results[name]=dict(candidate_count=len(value.candidates),selection_reason=reason,
                selected=chosen is not None,complete_output_sha256=digest(plain(value)),
                support_plane_base=value.plane_base.tolist(),metrics=plain(value.metrics),
                candidates=[dict(bbox=list(c.bbox),center_uv=c.center_uv.tolist(),quality=c.quality,
                    mask_sha256=digest(c.mask.tolist()),measured_position_base=c.position_base.tolist()) for c in value.candidates])
        except ValueError as exc:results[name]=dict(error=str(exc),selected=False)
        results[name]['wall_sec']=time.perf_counter()-tick
    locked_equal=None
    anchor=selected.get('full_frame_initial')
    if anchor is not None:
        kw=dict(anchor=anchor,last=anchor,reference_plane_base=segmented['full_frame_initial'].plane_base)
        locked_equal=digest(plain(segment_with_support_fallback(*arguments,**kw)))==digest(plain(variant(*arguments,**kw)))
        if not locked_equal:raise ValueError('locked target result changed')
    report=dict(schema=1,kind='immutable_virtual_sensor_segmentation_comparison',
        packet=reference(args.packet/'sensor.json'),configuration=reference(args.configuration),
        source_stamp_ns=meta['stamp_ns'],run_id=meta['run_id'],simulation_time_sec=meta['simulation_time_sec'],
        source_times_rewritten=False,real_mj_step_calls=0,full_task_success=None,
        original_and_variant=results,original_locked_output_identical=locked_equal,
        variant_audit=audit,private_record_reads=sorted(set(reads)),object_truth_used=False)
    write_new(output/'results.json',report)
    print(json.dumps({k:report[k] for k in ['kind','original_and_variant','original_locked_output_identical']},ensure_ascii=False))


if __name__=='__main__':main()
