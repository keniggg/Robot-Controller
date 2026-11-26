"""Read actual recorded A physics states for private world visibility diagnostics.

No mj_step, task authority, hidden-truth algorithm input, or display publication.
The finite seeded common-view search is scene eligibility only, not a planner.
"""
import argparse
import itertools
import json
import os
from pathlib import Path

from .a_dynamic_model import load_engine
from .centered_scene_catalog import intrinsics
from .evidence import checked_path, reference, write_new


def interior(np, camera_position, camera_rotation, points, k, margin=.10,near_clip_m=0.):
    local=(points-camera_position)@camera_rotation
    z=-local[...,2]
    safe_z=np.where(z>1e-12,z,1.)
    pixels=np.stack([k['fx']*local[...,0]/safe_z+k['cx'],k['cy']-k['fy']*local[...,1]/safe_z],axis=-1)
    visible=(np.all(z>near_clip_m,axis=-1)&np.all(pixels[...,0]>=margin*k['width'],axis=-1)
        &np.all(pixels[...,0]<(1-margin)*k['width'],axis=-1)
        &np.all(pixels[...,1]>=margin*k['height'],axis=-1)
        &np.all(pixels[...,1]<(1-margin)*k['height'],axis=-1))
    return visible,pixels,z


def run(args):
    mj,np,_=load_engine();root=args.experiment.resolve(strict=True)
    result_ref=reference(root/'results.json');result=json.loads(checked_path(result_ref).read_bytes())
    if result.get('total_physical_steps',0)<=0:raise ValueError('actual physical trajectory required')
    rounds=result.get('physical_rounds',[])
    if len(rounds)!=1:raise ValueError('one completed historical round required')
    trace_ref=rounds[0]['raw_trajectory'];trace=checked_path(trace_ref)
    scene=root/'physics/scene';manifest_ref=reference(scene/'manifest.json')
    manifest=json.loads(checked_path(manifest_ref).read_bytes())
    for name,digest in manifest['files'].items():
        if name=='model.xml' or name.startswith('assets/'):
            checked_path(dict(path=str(scene/name),sha256=digest))
    if manifest['model_sha256']!=reference(scene/'model.xml')['sha256']:raise ValueError('model digest differs')
    model=mj.MjModel.from_xml_path(str(scene/'model.xml'));data=mj.MjData(model);k=intrinsics(scene)
    near_clip_m=float(model.vis.map.znear*model.stat.extent)
    camera=mj.mj_name2id(model,mj.mjtObj.mjOBJ_CAMERA,'unknown_rgbd')
    target=mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,'diagnostic_target')
    geom=mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM,'target_obb')
    if min(camera,target,geom)<0:raise ValueError('confirmed A sensor/target missing')
    corners=np.array(list(itertools.product((-1.,1.),repeat=3)))*model.geom_size[geom]
    sampled=[];next_time=-1.;last=None;count=0
    with trace.open() as stream:
        for line in stream:
            row=json.loads(line);count+=1
            if row['run_id']!=manifest['run_id'] or row['model_sha256']!=manifest['model_sha256']:
                raise ValueError('foreign recorded state')
            if row['round_step']!=count:raise ValueError('noncontinuous actual physical record')
            last=row
            if row['simulation_time_sec']>=next_time:
                sampled.append(row);next_time=row['simulation_time_sec']+.5
    if not last or count!=result['total_physical_steps']:raise ValueError('physical record length differs')
    if sampled[-1]['round_step']!=last['round_step']:sampled.append(last)
    checked_path(trace_ref)
    samples=[];transforms=[];orientation=None
    for row in sampled:
        # This is a recorded-state geometry reconstruction, explicitly not live
        # integration. Each exact state remains attached to its original stamp.
        mj.mj_setState(model,data,np.asarray(row['state'],dtype=float),manifest['state_spec']);mj.mj_forward(model,data)
        cp=data.cam_xpos[camera].copy();cr=data.cam_xmat[camera].reshape(3,3).copy()
        rotation=data.xmat[target].reshape(3,3);points=corners@rotation.T+data.xpos[target]
        if orientation is None:orientation=rotation.copy()
        visible,pixels,z=interior(np,cp,cr,points,k,near_clip_m=near_clip_m)
        samples.append(dict(physical_step=row['round_step'],sequence=row['sequence'],
            simulation_time_sec=row['simulation_time_sec'],recorded_utc_ns=row['producer_utc_ns'],
            phase=row['phase'],full_object_inside_reserve=bool(visible),
            bbox_px=[pixels.min(axis=0).tolist(),pixels.max(axis=0).tolist()],
            target_axial_range_m=[float(z.min()),float(z.max())]))
        transforms.append((cp,cr))
    rng=np.random.default_rng(args.seed)
    centers=np.column_stack([rng.uniform(-.45,.45,args.samples),rng.uniform(-.45,.45,args.samples),
        np.full(args.samples,float(np.max(np.abs(corners@orientation.T)[:,2])))])
    points=centers[:,None,:]+(corners@orientation.T)[None,:,:]
    common=np.ones(args.samples,dtype=bool);endpoint=np.ones(args.samples,dtype=bool)
    for i,(cp,cr) in enumerate(transforms):
        ok,_,_=interior(np,cp,cr,points,k,near_clip_m=near_clip_m);common&=ok
        if i in (0,len(transforms)-1):endpoint&=ok
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    write_new(out/'visibility_samples.json',dict(samples=samples))
    indices=np.flatnonzero(common)
    write_new(out/'private_common_view_samples.json',dict(seed=args.seed,object_truth_to_algorithm=False,
        candidates=[dict(sample_index=int(i),position_m=centers[i].tolist()) for i in indices],
        scope='geometric projection only; collision, optics, planning and physical acceptance not evaluated'))
    first=next((s for s in samples if not s['full_object_inside_reserve']),None)
    summary=dict(schema=1,kind='recorded_state_geometric_visibility_audit',historical_result=result_ref,
        historical_trace=trace_ref,manifest=manifest_ref,model_sha256=manifest['model_sha256'],
        actual_source_physical_steps=count,new_mj_step_calls=0,full_task_trials=0,
        sampled_states=len(samples),sampling_sim_sec=.5,first_reserve_failure=first,near_clip_m=near_clip_m,
        full_object_interior_fraction=sum(s['full_object_inside_reserve'] for s in samples)/len(samples),
        initial=samples[0],final=samples[-1],seed=args.seed,placement_sample_count=args.samples,
        endpoint_common_projection_count=int(endpoint.sum()),all_sampled_views_common_projection_count=int(common.sum()),
        search_bounds_xy_m=[-.45,.45],physical_parameters_changed=False,hidden_truth_to_algorithm=False,
        limitations=['projection does not establish unoccluded RGB-D or collision-free motion',
            'finite sample admission is not continuous visibility proof',
            'old command is not a fresh autonomous supplemental-view decision'])
    write_new(out/'results.json',summary)
    (out/'analysis_summary.md').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:summary[k] for k in ['sampled_states','full_object_interior_fraction',
        'endpoint_common_projection_count','all_sampled_views_common_projection_count','new_mj_step_calls']}))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--experiment',type=Path,required=True)
    parser.add_argument('--seed',type=int,default=20261107)
    parser.add_argument('--samples',type=int,choices=range(1,10001),default=4096)
    run(parser.parse_args())
