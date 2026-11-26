"""Read-only check of frozen screenshots, calibrated wrist optics and preview output."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


def read(path):
    return json.loads(path.read_bytes())


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(version):
    base = version / 'raw/preview/vision'
    source = version / 'evidence/observed_start.json'
    head = read(source)
    frame, = [json.loads(l) for l in (base/'frames.jsonl').read_bytes().splitlines()]
    pred, = [json.loads(l) for l in (base/'detections.jsonl').read_bytes().splitlines()]
    summary = read(base/'vision_summary.json')
    hand_manifest = version/'evidence/control_handoff_screenshots_manifest.json'
    past = read(hand_manifest)
    shot, = [i for i in past['images'] if i['figure_id'].endswith('end-wrist_unknown_rgbd')]
    compare = shot['camera_config']
    model = version/'models/frozen_scene/model.xml'
    model_ref = sha(model)
    assert model_ref==head['model_sha256']==past['model']['sha256']==frame['capture_model_sha256']
    assert np.array_equal(frame['camera_pose']['position_m'],compare['world_pos_m'])
    assert np.array_equal(frame['camera_pose']['R_world_from_optical'],
                          np.asarray(compare['world_rotation_3x3']) @ np.diag([1,-1,-1]))
    assert frame['source_step']==228==head['source_step']
    assert frame['source_time_s']==.45600000000000035==head['simulation_time_s']
    assert summary['new_mj_steps']==0 and summary['frame_count']==1 and summary['yolo_scheduled']==1
    assert not summary['inference_error_count'] and pred['input_sha256']==frame['rgb_sha256']==sha(base/frame['rgb_path'])
    depth_path=base/frame['depth_path']
    assert frame['depth_sha256']==sha(depth_path)
    depth=np.load(depth_path,allow_pickle=False)
    assert depth.shape==(489,653) and depth.dtype==np.float32
    xml=ET.parse(model).getroot()
    body, = [b for b in xml.iter('body') if b.find('camera[@name="unknown_rgbd"]') is not None]
    camera=body.find('camera[@name="unknown_rgbd"]')
    groups={tag: xml.find(query).get('group') for tag,query in (
        ('side','./worldbody/body/geom[@name="carton_side_proxy"]'),
        ('print','./asset/skin[@name="carton_top_skin"]'),
        ('collider','./worldbody/body/geom[@name="target_obb"]'))}
    assert groups=={'side':'4','print':'3','collider':'5'}
    assert summary['implemented_display_groups']=={'carton_side_geom':4,'carton_top_skin':3,'pure_collision_hidden':5}
    return {
        'status':'PREVIEW_SENSOR_IDENTITY_PASS',
        'model_sha256':model_ref,'source_state_sha256':sha(source),'source_state_step':head['source_step'],
        'source_state_time_s':head['simulation_time_s'],'formal_rgbd_frame_id':frame['frame_id'],
        'camera_numeric_id':frame['camera_numeric_id'],'camera_mount_body':body.get('name'),
        'camera_mount_attributes_from_model':camera.attrib,'camera_pose_matches_archive_wrist_exactly':True,
        'pose_convention_conversion':'R_world_from_OpenGL @ diag(1,-1,-1)',
        'display_groups':groups,'camera_intrinsics':frame['camera_intrinsics'],
        'model_directional_lights':[l.attrib for l in xml.iter('light')],
        'carton_material':xml.find('./asset/material[@name="carton_surface_material"]').attrib,
        'carton_texture_sha256':sha(model.parent/'source_rgb_texture.png'),
        'RGB_scope':'untitled lossless full-raster PNG, checksummed before frozen BGR decoder',
        'raw_rgb_sha256':frame['rgb_sha256'],'raw_depth_sha256':frame['depth_sha256'],
        'depth_scope':'RGB-aligned 32-bit ideal axial m; raw far-background kept; diagnostic finite/model-supported 0.03–2.0 m only',
        'depth_valid_diagnostic_pixels':int(np.count_nonzero(np.isfinite(depth)&(depth>=.03)&(depth<=2.))),
        'depth_raw_finite_pixels':int(np.count_nonzero(np.isfinite(depth))),
        'depth_m_min':float(np.min(depth)),'depth_m_max':float(np.max(depth)),
        'frozen_yolo_diagnosis':pred['status'],'result_counts':pred['model_output_counts'],
        'inference_did_not_receive_any_scene_or_truth_fields':True,
        'historical_screenshot_manifest_sha256':sha(hand_manifest),
        'wall_duration_scope':'cold synchronous RGB-D/inference demonstration; detailed clock stages inside vision_summary.json'
    }


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('version',type=Path)
    print(json.dumps(run(p.parse_args().version),ensure_ascii=False,indent=2,allow_nan=False))
