"""Freeze three archived historical optic configurations before candidate screening."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

MODEL_LOCAL='models/SIM_E02_B/carton_proxy/model.xml'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def locate(root, rel, manifest):
    path=root/rel
    sha=digest(path)
    if sha!=manifest[str(rel)]:
        raise ValueError('Historical sealed digest differs: '+str(rel))
    return dict(path=str(path),sha256=sha)


def row(path,index):
    matches=[]
    with Path(path).open('r',encoding='utf-8') as file:
        for line in file:
            item=json.loads(line)
            if item.get('frame_id')==index:
                matches.append(item)
    if len(matches)!=1:
        raise ValueError('Historical frame not unique: '+str(path))
    return matches[0]


def build(old,current):
    hashes={}
    for line in (old/'SHA256SUMS').read_text().splitlines():
        sha,name=line.split('  ',1)
        hashes[name]=sha
    old_model=locate(old,MODEL_LOCAL,hashes)
    old_tree=ET.parse(old_model['path'])
    current_model=current/'models/frozen_scene/model.xml'
    new_tree=ET.parse(current_model)
    object_attrs=[]
    for tree in (old_tree,new_tree):
        camera=tree.find('.//camera[@name="unknown_rgbd"]')
        scope=next((b.get('name') for b in tree.findall('.//body') if b.find('./camera[@name="unknown_rgbd"]') is not None),None)
        if scope!='Link6' or camera is None:
            raise ValueError('Source measurement camera mount is not present')
        object_attrs.append((scope,camera.attrib))
    if object_attrs[0]!=object_attrs[1]:
        raise ValueError('Source and current measurement camera differ')
    historical_carton=old_tree.find('.//body[@name="diagnostic_target"]/geom[@name="target_obb"]')
    active_carton=new_tree.find('.//body[@name="diagnostic_target"]/geom[@name="target_obb"]')
    for k in ('size','type','group'):
        if historical_carton.get(k)!=active_carton.get(k):
            raise ValueError('Source carton proxy differs: '+k)
    texture=old_tree.find('.//texture[@name="carton_observed_texture"]').get('file')
    current_texture=new_tree.find('.//texture[@name="carton_observed_texture"]').get('file')
    old_texture=locate(old,str(Path(MODEL_LOCAL).parent/texture),hashes)
    new_texture=current_model.parent/current_texture
    if old_texture['sha256']!=digest(new_texture):
        raise ValueError('Historical nominal appearance texture differs')

    historical=[('view_a_01',0),('view_contact_01',95),('view_a_01',47)]
    sources=[]
    for order,(trial,i) in enumerate(historical,1):
        r=Path('datasets/SIM_E02_B')
        seal={
            'state_table':locate(old,r/'physics_truth'/trial/'sampled_steps.jsonl',hashes),
            'state_array':locate(old,r/'physics_truth'/trial/'sample_states.npz',hashes),
            'annotation':locate(old,r/'annotations'/trial/'frames.jsonl',hashes),
            'inference_history':locate(old,Path('results/SIM_E02_B/vision')/(trial+'_frames.jsonl'),hashes),
        }
        s=row(seal['state_table']['path'],i)
        a=row(seal['annotation']['path'],i)
        p=row(seal['inference_history']['path'],i)
        if not (s['step']==a['step']==p['step'] and s['timestamp_sim']==a['timestamp_sim']==p['time_s']
                and s['object_pose_gt']==a['object_pose_gt'] and p['prediction_scheduled']
                and p['detection_status']=='detected' and p['target_prediction_agrees']
                and p['confidence']>=.5 and p['prediction_depth_valid_ratio']>=.5 and p['prediction_visible_iou']>=.5
                and a['regular_sample'] and not a['camera_mount_changed_for_render'] and not a['physics_changed_for_render']):
            raise ValueError('Historical geometry and positive provenance not aligned')
        seal.update(rgb=locate(old,a['rgb_path'],hashes),depth=locate(old,a['depth_path'],hashes),
                    support=locate(old,a['depth_support_path'],hashes))
        sources.append(dict(candidate_id='candidate_%02d'%order,order=order,trial_id=trial,frame_id=i,
            source_step=s['step'],source_time_s=s['timestamp_sim'],source_run_id=s['run_id'],
            appearance_condition=a['appearance_condition'],historical_display_support_rgba=a['used_support_rgba'],
            historical_detection_confidence=p['confidence'],historical_prediction_visible_iou=p['prediction_visible_iou'],
            historical_fov_truncated=a['fov_truncated'],source_state_condition=s['contact_state_gt'],references=seal))
    return dict(schema=1,kind='finite_archived_pose_transfer_sources',candidate_max=3,candidates=sources,
        rule='prespecified order, stop on first native and offline preview qualified result, never retry detection parameter changes',
        nominal_frozen_target_obb_mjcf=historical_carton.get('size'),
        historical_measured_camera_model=old_model,exact_measured_camera_parent_and_parameters=object_attrs[0],
        historical_texture=old_texture,nominal_current_texture_sha256=digest(new_texture),
        history='carton scenes used black-support appearance variant; current support retains frozen current rendering',
        camera_target_transform_convention='column vectors, W_T_C maps +x right +y down +z forward optical camera into world')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--history',type=Path,required=True)
    p.add_argument('--current',type=Path,required=True)
    a=p.parse_args()
    print(json.dumps(build(a.history,a.current),indent=2,ensure_ascii=False))
