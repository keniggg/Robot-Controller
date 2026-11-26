"""Read the actual frozen camera scene at the RGB draw boundary without stepping."""
import argparse
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

from simulation_validation import observation_pilot_vision as vision
from simulation_validation.appearance_support import WORKTOP, require, sha, geometry_readback, scene_readback


def arrays(obj, names):
    result = {}
    for name in names:
        if hasattr(obj,name):
            value = getattr(obj,name)
            result[name] = value.tolist() if hasattr(value,'tolist') else value
    return result


def xml_declarations(model, camera):
    root = ET.parse(model).getroot()
    worktop = root.find('.//geom[@name="%s"]'%WORKTOP)
    cam = root.find('.//camera[@name="%s"]'%camera)
    require(worktop is not None and cam is not None,'FROZEN_XML_WORKTOP_OR_CAMERA_MISSING')
    result = {
        'worktop':dict(worktop.attrib), 'worktop_rgba':[float(x) for x in worktop.attrib['rgba'].split()],
        'camera':dict(cam.attrib),
        'headlight': [dict(x.attrib) for x in root.findall('.//headlight')],
        'lights':[dict(x.attrib) for x in root.findall('.//light')],
        'carton_textures':[dict(x.attrib) for x in root.findall('.//texture')],
        'carton_skins':[dict(x.attrib) for x in root.findall('.//skin')],
    }
    return result


def historical(path):
    manifest = json.loads(path.read_bytes())
    matches = []
    for row in manifest['comparisons']:
        if row['kind'] != 'hist_positive':
            continue
        ref = row['receipts']['sensor_sources']
        file = Path(ref['path'])
        require(sha(file)==ref['sha256'],'HISTORICAL_CAMERA_ANNOTATION_SHA_MISMATCH')
        with file.open(encoding='utf-8') as source:
            for i,line in enumerate(source,1):
                if i==ref['line']:
                    record=json.loads(line)
                    break
            else:
                raise RuntimeError('HISTORICAL_CAMERA_ANNOTATION_LINE_MISSING')
        require(record['used_support_rgba']==row['historical_appearance']['used_support_rgba']
                ==[0.,0.,0.,1.],'HISTORICAL_BLACK_OPAQUE_APPEARANCE_NOT_BOUND')
        matches.append({**ref,'frame_id':row['frame_id'], 'raw_frame_path':row['assets']['rgb']['path'],
                        'raw_frame_sha256':row['assets']['rgb']['sha256'],
                        'used_support_rgba':record['used_support_rgba'],
                        'original_support_rgba':record['original_support_rgba'],
                        'appearance_condition':record.get('appearance_condition'),
                        'appearance_config_path':record.get('appearance_config_path'),
                        'appearance_config_sha256':record.get('appearance_config_sha256')})
    require(len(matches)==2,'PINNED_HISTORICAL_POSITIVE_COUNT')
    return matches


def capture_boundary(capture, renderer, np):
    mj, model, data = capture.mj,capture.m,capture.d
    groups = model.geom_group[capture.display_marker_ids].copy()
    try:
        model.geom_group[capture.display_marker_ids] = 5
        capture.r.update_scene(data,camera=renderer.WRIST,scene_option=capture.actual)
        result = scene_readback(capture)
        scene = capture.r.scene
        cam = int(capture.cam_id)
        head = model.vis.headlight
        n = int(scene.nlight)
        result.update(
            camera_name=renderer.WRIST,camera_id=cam,camera_resolution_wh=[renderer.W,renderer.H],
            camera_body_id=int(model.cam_bodyid[cam]),camera_body=model.body(int(model.cam_bodyid[cam])).name,
            camera_mount_pos_m=model.cam_pos[cam].tolist(),camera_mount_quat_wxyz=model.cam_quat[cam].tolist(),
            camera_intrinsics=renderer.camera_intrinsics(scene.camera[0],renderer.W,renderer.H),
            camera_position_m=data.cam_xpos[cam].tolist(),
            camera_R_world_from_optical=(data.cam_xmat[cam].reshape(3,3)@np.diag([1,-1,-1])).tolist(),
            camera_near_window_m=capture.near_scope,
            geomgroup_visibility=capture.actual.geomgroup.tolist(),skingroup_visibility=capture.actual.skingroup.tolist(),
            vis_flags={name:bool(capture.actual.flags[getattr(mj.mjtVisFlag,name)]) for name in
                       ('mjVIS_TRANSPARENT','mjVIS_SKIN') if hasattr(mj.mjtVisFlag,name)},
            scene_flags={name:bool(scene.flags[getattr(mj.mjtRndFlag,name)]) for name in
                         ('mjRND_SHADOW','mjRND_REFLECTION','mjRND_SEGMENT','mjRND_IDCOLOR','mjRND_ADDITIVE') if hasattr(mj.mjtRndFlag,name)},
            headlight=arrays(head,('active','ambient','diffuse','specular')),
            model_light_attributes=arrays(model,('light_bodyid','light_pos','light_dir','light_directional',
                                                 'light_castshadow','light_active','light_ambient','light_diffuse','light_specular')),
            active_scene_lights=[arrays(light,('pos','dir','attenuation','ambient','diffuse','specular','headlight',
                                              'directional','castshadow','cutoff','exponent')) for light in scene.lights[:n]],
            carton_skin_id=int(capture.target_skin_id), carton_skin_name=renderer.TARGET_SKIN,
            carton_skin_group=int(model.skin_group[capture.target_skin_id]),
            carton_skin_matid=(int(model.skin_matid[capture.target_skin_id]) if hasattr(model,'skin_matid') else None),
            carton_visual_geom_id=int(capture.target_geom_id),carton_visual_geom_name=renderer.TARGET_GEOM,
            carton_visual_geom_group=int(model.geom_group[capture.target_geom_id]),
            carton_proxy_geom_group=int(model.geom_group[model.geom('target_obb').id]),
            materials=[{'id':i,'name':model.material(i).name,
                        'texid':np.asarray(model.mat_texid[i]).tolist(),
                        'rgba':model.mat_rgba[i].tolist()} for i in range(model.nmat)],
            textures=[{'id':i,'name':model.texture(i).name,'width':int(model.tex_width[i]),
                       'height':int(model.tex_height[i]),'type':int(model.tex_type[i])}
                      for i in range(model.ntex)])
        return result
    finally:
        model.geom_group[capture.display_marker_ids] = groups


def execute(a):
    cfg = vision.prepare_vision_runtime(a.config)
    import cv2
    import mujoco as mj
    import numpy as np
    from OpenGL import GL
    pin = cfg['dependencies']['renderer']
    renderer = vision.load_frozen('appearance01_frozen_e02b_capture',pin)
    root = a.model.resolve().parent
    require(sha(a.model)==cfg['model_sha256'] and mj.__version__==cfg['mujoco_version'],
            'EFFECTIVE_RENDER_MODEL_OR_RUNTIME_MISMATCH')
    snapshot = json.loads(a.snapshot.read_bytes())
    assert snapshot.get('source_step')==228 and abs(float(snapshot['simulation_time_s'])-.456)<1e-12
    model = mj.MjModel.from_xml_path(str(a.model))
    data = mj.MjData(model)
    state0 = np.asarray(snapshot['state'],dtype=np.float64)
    spec = mj.mjtState.mjSTATE_INTEGRATION
    require(state0.shape==(mj.mj_stateSize(model,spec),),'INVALID_PINNED_INTEGRATION_STATE')
    before = {'support_geom_name':WORKTOP,'support_geom_id':int(model.geom(WORKTOP).id)}
    gi=before['support_geom_id']
    before.update(model_worktop_rgba=model.geom_rgba[gi].tolist(),geom_matid=int(model.geom_matid[gi]),
                  geom_group=int(model.geom_group[gi]))
    require(before['geom_matid']==-1,'WORKTOP_MATERIAL_OVERRIDE_NOT_SUPPORTED')
    camera = renderer.Capture(mj,model,data,cv2)
    try:
        initialized=geometry_readback(camera)
        mj.mj_setState(model,data,state0,spec)
        mj.mj_kinematics(model,data)
        mj.mj_comPos(model,data)
        mj.mj_camlight(model,data)
        final=capture_boundary(camera,renderer,np)
        state1=np.empty_like(state0)
        mj.mj_getState(model,data,state1,spec)
        require(state0.tobytes()==state1.tobytes(),'EFFECTIVE_RENDER_PREFLIGHT_CHANGED_PHYSICAL_STATE')
        backend=GL.glGetString(GL.GL_RENDERER)
        backend=backend.decode('ascii') if backend is not None else 'unknown'
    finally:
        camera.close()
    controls = historical(a.anchor_contrasts)
    historical_impl=Path(pin['path']).with_name('render_appearance_b.py')
    historical_index=historical_impl.parents[1]/'SHA256SUMS'
    expected=dict((loc, h) for h,loc in (x.split(maxsplit=1) for x in historical_index.read_text().splitlines()))
    impl_digest=sha(historical_impl)
    require(expected['scripts/render_appearance_b.py']==impl_digest,'HISTORICAL_APPEARANCE_SOURCE_MISMATCH')
    xml=xml_declarations(a.model,cfg['camera_name'])
    textures=[]
    for name in ('source_rgb_texture.png',):
        p=root/name
        require(p.is_file(),'CARTON_TEXTURE_SOURCE_MISSING')
        textures.append({'path':str(p),'sha256':sha(p)})
    report = dict(schema=1,status='EFFECTIVE_RENDER_CONFIG_MEASURED',
        xml=xml, after_compile=before, after_capture_init=initialized, actual_capture=final,
        historical_target_rgba=[0.,0.,0.,1.],historical_positive_controls=controls,
        historical_appearance_wrapper=dict(path=str(historical_impl),sha256=impl_digest,
            applied_where='MatteCapture.__init__, before the frozen Capture constructor; captured used_support_rgba attested'),
        readback_boundary='Original PILOT-02 _sample update_scene, before RGB and depth draws',
        source_snapshot_sha256=sha(a.snapshot),source_step=int(snapshot['source_step']),
        source_time_s=float(data.time),physical_model_sha256=cfg['model_sha256'],
        visual_model_source_sha256=cfg['model_sha256'], renderer_source=pin,
        vision_config_sha256=sha(a.config), historical_contrasts_sha256=sha(a.anchor_contrasts),
        frozen_carton_texture_files=textures, opengl_renderer=backend, mujoco_version=mj.__version__,
        original_capture_override_scope=(
            'Capture adjusts near clipping, offscreen dimensions/sampling and vis group options. '
            'PILOT-02 temporarily excludes exactly the nonphysical TCP display marker. '
            'Neither replaces the support RGBA after XML compilation. '
            'The per-frame draw-scene readback is recorded above.'),
        mj_steps=0,control_writes=0,rgb_renders=0,inference_calls=0)
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve()
    with (out/'effective_render_config.json').open('x',encoding='utf-8') as stream:
        json.dump(report,stream,ensure_ascii=False,indent=2,allow_nan=False)
        stream.write('\n')
    print(json.dumps({k:report[k] for k in ('status','historical_target_rgba','mj_steps','rgb_renders')},
                     ensure_ascii=False))
    print('Scene worktop RGBA',final['scene_worktop_rgba'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('config','model','snapshot','anchor-contrasts'):
        p.add_argument('--'+name,type=Path,required=True)
    execute(p.parse_args())
