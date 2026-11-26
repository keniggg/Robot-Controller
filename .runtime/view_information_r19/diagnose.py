#!/usr/bin/env python3
"""Read sealed view evidence in a private namespace; never connects to ROS."""
import gzip
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace
import math
import numpy as np
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry, _bilateral_surface_measurement_details, _MEASURED_SURFACE_TRIM_FRACTION
from alicia_flexible_grasp.vision.multiview_surface import FusedTargetSurface
from alicia_flexible_grasp.vision.target_observation import TargetTrackIdentity
from alicia_grasp_modes.active_observation_policy import registered_information_gain

ROOT = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller')
RECORD = ROOT/'grasp_records/20261027T063621.347872Z_643671ef9ebf4ad1863a74450508153a'
OUT = ROOT/'maintenance/planning_view_repair_20261027T071214Z/view_geometry'
FILES = ('09c622303a73d4623c1692ac2573b908e93d25f44ff6a0b90617ccfcc708c43c',
         '83bca061cea2946c49c8026ab42c260e2b47fc211be6d92980cd58019b56cb14')
audits = [json.loads((RECORD/'keyframes_audits'/f'{name}.json').read_bytes()) for name in FILES]
a,b=audits
gaps=a['observe_return']['measured_missing_sides']
references=b['multiview_surface']['fused_scene_geometry']['surface_replay']['references']
refs={}
for key, value in references.items():
    raw=(Path(value['store_root'])/value['relative_path']).read_bytes()
    assert hashlib.sha256(raw).hexdigest()==value['gzip_sha256']
    refs[key]=json.loads(gzip.decompress(raw))
def surface(data):
    return FusedTargetSurface(TargetTrackIdentity(**data['identity']), np.array(data['points_base']),
        np.array(data['view_indices']), tuple(data['view_stamps_ns']),
        tuple(tuple(x) for x in data['view_sources']))
current=surface(refs['reference']); previous=surface(refs['before_registration_reference'])
ref=refs['reference']['reference']
initial=FusedTargetSurface(current.identity,np.array(ref['points_base']),
    np.zeros(len(ref['points_base']),dtype=int),(ref['stamp_ns'],))
gripper=GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
normal=np.array(ref['support_normal_base']);center=np.array(gaps[0]['target_center_base_m'])
output=dict(diagnostic_only=True, execution_authorized=False, real_grasp_success=False,
    record_id=RECORD.name, input_audits={str(RECORD/'keyframes_audits'/f'{name}.json'):
        hashlib.sha256((RECORD/'keyframes_audits'/f'{name}.json').read_bytes()).hexdigest() for name in FILES},
    replay_references=references, viewpoints={}, measured_jaw_bands=[],
    scope='Original missing-side directions evaluated in unchanged phase-reference coordinates')
selected=a['selected']['observation_view']
for label,cam in [('initial',np.array(gaps[0]['initial_camera_origin_base_m'])),
                  ('planned',np.array(selected['proposal']['T_base_camera_link'])),
                  ('actual',np.array(b['snapshot_transform']['T_base_camera_link']))]:
    xyz=cam if cam.shape==(3,) else cam[:3,3]
    ray=xyz-center;length=np.linalg.norm(ray);height=normal@ray
    row=dict(origin_base_m=xyz.tolist(), target_ray_angle_from_support_normal_deg=
        math.degrees(math.acos(np.clip(height/length,-1,1))),height_above_center_m=float(height),
        tangent_distance_m=float(np.linalg.norm(ray-height*normal)),gaps=[])
    if cam.shape==(4,4):
        row['optical_axis_angle_from_downward_normal_deg']=math.degrees(math.acos(np.clip(-normal@cam[:3,0],-1,1)))
    for gap in gaps:
        jaw=np.array(gap['jaw_axis_base']);span=gap['positive_measured_height_m'];half=.5*gap['whole_obb_width_m']
        side_ray=ray+half*jaw
        row['gaps'].append(dict(angle_deg=gap['angle_deg'], side_sign=-1,
            center_ray_predicted_exposure_m=float(span*max(0.,-jaw@ray/length)),
            face_ray_predicted_exposure_m=float(span*max(0.,-jaw@side_ray/np.linalg.norm(side_ray))),
            camera_beyond_missing_side_plane_m=float(-jaw@ray-half)))
    output['viewpoints'][label]=row
for gap in gaps:
    jaw=np.array(gap['jaw_axis_base']);row=dict(angle_deg=gap['angle_deg'])
    for label,cloud in [('initial',initial),('fused',current)]:
        counts, lower, upper, _, masks=_bilateral_surface_measurement_details(cloud,center,jaw,-normal,gripper,12,normal)
        heights=(cloud.points_base-center)@normal
        sides=[]
        for mask in masks:
            vals=heights[mask];bounds=np.quantile(vals,[_MEASURED_SURFACE_TRIM_FRACTION,1.-_MEASURED_SURFACE_TRIM_FRACTION]) if len(vals) else [0.,0.]
            sides.append(dict(point_count=int(sum(mask)),height_q05_q95_m=[float(v) for v in bounds],
                height_span_m=float(bounds[1]-bounds[0]),
                newest_source_representatives=int(np.count_nonzero(mask & (cloud.view_indices>0)))))
        row[label]=dict(sides=sides,common_height_bounds_m=[lower,upper],contact_counts=counts)
    output['measured_jaw_bands'].append(row)
output['latest_registration']=b['multiview_surface']['latest_registration']
output['incremental_latest_registration_novelty']=registered_information_gain(previous,current,SimpleNamespace(ok=True),depth_uncertainty_m=.003)
output['initial_to_fused_nearest_distance']=dict()
for index in (1,2):
    new=current.points_base[current.view_indices==index]
    nearest=np.sqrt(np.min(np.sum((new[:,None,:]-initial.points_base[None,:,:])**2,axis=2),axis=1))
    output['initial_to_fused_nearest_distance'][str(index)]=dict(count=len(new),
        point_count_beyond_3mm=int(np.count_nonzero(nearest>.003)),
        quantiles_m=np.quantile(nearest,[0,.5,.9,1]).tolist())
output['selected_predicted_gain']=selected['observe_return_missing_side_gain']
output['selected_utility']=selected['information_utility']
output['selected_search']={k:v for k,v in a['selected']['observation_orientation_search'].items() if k not in ('variant_results','scheduling')}
(OUT/'diagnosis.json').write_text(json.dumps(output,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
print(json.dumps(dict(path=str(OUT/'diagnosis.json'),viewpoints=output['viewpoints'], measured_jaw_bands=output['measured_jaw_bands'],novelty=output['incremental_latest_registration_novelty']),ensure_ascii=False))
