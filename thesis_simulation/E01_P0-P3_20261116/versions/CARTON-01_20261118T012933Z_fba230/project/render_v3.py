#!/usr/bin/env python3
"""Finite CARTON-01 static G0 visual diagnostics; no mj_step, devices or YOLO.

Creates a new SSD dataset only. A recorded visible top plane becomes a two
triangle visual skin (plus an OBJ evidence file), with no thickness, geom,
collision, inertia or freejoint. Frozen production-derived wrist camera stays
unchanged. Source RGB texture reuse and unverified historical TF are explicit.
"""
import argparse
import copy
import hashlib
import json
import math
import os
import pathlib
import shutil
import sys
import time
import traceback
import xml.etree.ElementTree as ET


PIN = '2f7b9f6f3d5226adaa7f3b6eb83c9042592a870ecafd141da13bc647f7a808ea'
PARENT = pathlib.Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116')
SCENE = pathlib.Path('/home/zhuyupei/alicia_wa_full/picture/rgbd_upstream_sessions/scene_20261024T013402Z_c524f8be')
SESSIONS = {'A':'A_20261024T021137Z_c8104cea','B':'B_20261024T021643Z_9c020ce9',
            'repeat':'repeat_20261024T021057Z_01566dd6'}


def sha(p):
    h = hashlib.sha256()
    with pathlib.Path(p).open('rb') as f:
        for b in iter(lambda:f.read(1024*1024), b''):
            h.update(b)
    return h.hexdigest()


def save(p, value):
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(value, ensure_ascii=False, indent=2)+'\n')


def nums(x):
    return ' '.join('%.12g' % float(a) for a in x)


def frame(view):
    return SCENE/SESSIONS[view]/'frames'/'000000'


def metadata(view):
    return json.loads((frame(view)/'metadata.json').read_text())


def transform(j):
    return np.asarray(j['T_base_from_color_optical']['rgb']['T_base_from_optical'], float)


def project(vertices, T, K):
    xyz = np.c_[vertices,np.ones(len(vertices))] @ np.linalg.inv(T).T
    uvw = xyz[:,:3] @ K.T
    return uvw[:,:2]/uvw[:,2,None], xyz[:,2]


def set_recorded_arm(m, d, j, mj):
    values = j['joint_feedback']['values']
    q = dict(zip(values['name'], values['position']))
    for k in range(1,7):
        name = 'Joint%d' % k
        jid = mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,name)
        d.qpos[m.jnt_qposadr[jid]] = q[name]
    # The historical raw right_finger representation is NOT assumed to be a
    # calibrated per-finger displacement. Static fingers use the existing P2
    # verified max50mm opening display; no contact or physical replay claim.
    for name, pos in [('left_finger',-.025),('right_finger',.025)]:
        jid = mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,name)
        d.qpos[m.jnt_qposadr[jid]] = pos
    mj.mj_forward(m,d)


def build_xml(source, modelpath, vertices, uv, texturepath, cond, meshdir):
    tree = ET.parse(str(source)); x = tree.getroot()
    compiler = x.find('compiler'); compiler.set('meshdir', str(meshdir))
    world = x.find('worldbody')
    removed = []
    for name in ['diagnostic_target','detected_support']:
        element = next((q for q in list(world) if q.tag=='body' and q.get('name')==name),None)
        if element is not None:
            world.remove(element); removed.append(name)
    lights = world.findall('light')
    for light in lights:
        world.remove(light)
    # Fixed neutral background; source red CHIEFS mat is deliberately not
    # invented. This remaining domain difference must accompany every result.
    ET.SubElement(world,'light',name='carton_fixed_light',pos='0 0 1.3',dir='0 0 -1',
                  directional='true',diffuse=nums([.6*cond['light']]*3),
                  ambient=nums([.3*cond['light']]*3),specular='0 0 0')
    visual=x.find('visual')
    if visual is None: visual=ET.SubElement(x,'visual')
    g=visual.find('global')
    if g is None:g=ET.SubElement(visual,'global')
    g.set('offwidth','653');g.set('offheight','489')
    rgba=visual.find('rgba')
    if rgba is None:rgba=ET.SubElement(visual,'rgba')
    rgba.set('haze','.2 .2 .2 1')
    asset=x.find('asset')
    if asset is None:asset=ET.SubElement(x,'asset')
    mat={'name':'carton_surface_material','rgba':nums(cond['rgba']),
         'specular':'0','shininess':'0','reflectance':'0'}
    if cond['texture']:
        ET.SubElement(asset,'texture',name='carton_observed_texture',type='2d',file=str(texturepath))
        mat.update(texture='carton_observed_texture',texuniform='false',texrepeat='1 1')
    ET.SubElement(asset,'material',**mat)
    # Skin is a visual mesh only. It avoids assigning any volume, inertial or
    # collision surrogate to a zero-thickness observed surface.
    # Faces are oriented toward the recorded source camera by the caller.
    skin=ET.SubElement(asset,'skin',name='carton_observed_surface',material='carton_surface_material',
                       vertex=nums(vertices.ravel()),texcoord=nums(uv.ravel()),
                       face=cond['faces'],group='3')
    ET.SubElement(skin,'bone',body='world',bindpos='0 0 0',bindquat='1 0 0 0',
                  vertid='0 1 2 3',vertweight='1 1 1 1')
    tree.write(str(modelpath),encoding='utf-8')
    return {'removed_from_new_static_scene_only':removed,
            'original_robot_camera_or_collisions_modified':False,
            'background':'fixed neutral empty scene; real printed mat not reconstructed',
            'skin_has_no_collision_inertia_thickness':True}


def run(a):
    root=a.root.resolve()
    if os.path.commonpath([str(root),str(PARENT/'versions')]) != str(PARENT/'versions'):
        raise ValueError('a new authorized SSD version root is required')
    if not root.name.startswith('CARTON-01_'):
        raise ValueError('CARTON-01 new version required')
    if os.stat(root).st_dev!=os.stat('/home/zhuyupei/ssd_data').st_dev:
        raise ValueError('SSD identity mismatch; no fallback')
    if os.statvfs(str(root)).f_bavail*os.statvfs(str(root)).f_frsize < 1024**3:
        raise ValueError('less than1GiB free; no fallback')
    out=root/'datasets'/('carton_sim_'+a.run_suffix)
    if out.exists():raise FileExistsError('carton_sim already exists: never overwrite a prior run')
    out.mkdir(parents=True)
    cwd=root/'logs'/'CARTON-01_static_render';cwd.mkdir(parents=True,exist_ok=True)
    os.chdir(str(cwd))
    os.environ.update(MUJOCO_GL='egl',PYOPENGL_PLATFORM='egl',LIBGL_ALWAYS_SOFTWARE='1',LP_NUM_THREADS='2')
    sys.path[:0]=[str(PARENT/'project/vendor/pyopengl_3_1_7'),str(PARENT/'project/vendor/mujoco-3.2.3')]
    global np
    import numpy as np
    import mujoco as mj
    import cv2
    if mj.__version__!='3.2.3':raise ValueError('frozen MuJoCo3.2.3 required')
    if sha(a.model)!=PIN:raise ValueError('source A model SHA mismatch')
    project_dir=root/'project'/('carton_static_render_'+a.run_suffix)
    project_dir.mkdir(parents=True,exist_ok=False)
    frozen=project_dir/'source_inputs';frozen.mkdir()
    shutil.copytree(str(a.model.parent),str(frozen/'robot_reference'))
    for src in [a.geometry_results,a.geometry_config,pathlib.Path(__file__)]:
        shutil.copyfile(str(src),str(frozen/src.name))
    geometry=json.loads(a.geometry_results.read_text())
    config=json.loads(a.geometry_config.read_text())
    row=next(r for r in geometry['rows'] if r['view']==a.geometry_view and r['frame']=='000000'
             and r['depth_source']=='depth_rectified_unfiltered.npy')
    source=metadata(a.geometry_view);source_T=transform(source)
    source_corners=np.asarray(row['corners_camera_m'],float).reshape(4,3)
    vertices=(np.c_[source_corners,np.ones(4)]@source_T.T)[:,:3]
    texturemeta=metadata(a.texture_view)
    texuv,ztex=project_points=project(vertices,transform(texturemeta),np.asarray(texturemeta['geometry']['K']).reshape(3,3))
    W=texturemeta['rgb']['width'];H=texturemeta['rgb']['height']
    uv=np.c_[(texuv[:,0]+.5)/W,(texuv[:,1]+.5)/H]
    if np.any(ztex<=0):raise ValueError('texture source behind camera')
    # No clipping or refitting if correspondence disagrees. OOB is retained in
    # diagnostics; texture clamp will be explicitly reported.
    texturepath=frozen/'source_rgb_texture.png'
    shutil.copyfile(str(frame(a.texture_view)/'rgb.png'),str(texturepath))
    for view in ['A','repeat','B']:
        shutil.copyfile(str(frame(view)/'metadata.json'),str(frozen/('metadata_'+view+'.json')))
    normal=np.cross(vertices[1]-vertices[0],vertices[2]-vertices[0])
    toward=source_T[:3,3]-vertices.mean(axis=0)
    faces=[(0,1,2),(0,2,3)] if normal@toward>0 else [(0,2,1),(0,3,2)]
    face_text=' '.join(str(i) for f in faces for i in f)
    obj=['# G0 observed top only, no thickness/collision/inertia']
    obj += ['v '+nums(r) for r in vertices]
    obj += ['vt '+nums(r) for r in uv]
    obj += ['f '+' '.join('%d/%d'%(k+1,k+1) for k in f) for f in faces]
    (project_dir/'visible_surface.obj').write_text('\n'.join(obj)+'\n')
    np.savez_compressed(str(project_dir/'surface_evidence.npz'),vertices_base_m=vertices,
                        vertices_source_optical_m=source_corners,uv_texture=uv,
                        source_geometry_corners_xy=np.asarray(config['views'][a.geometry_view]['corners_xy']),
                        texture_projection_xy_px=texuv)
    conditions=[
      {'sample_id':'B_static_A_texture','group':'B_static','view':'A','texture':True,'light':1.,'rgba':[1,1,1,1]},
      {'sample_id':'C_light_low_A','group':'C_light','view':'A','texture':True,'light':.5,'rgba':[1,1,1,1]},
      {'sample_id':'C_light_high_A','group':'C_light','view':'A','texture':True,'light':1.5,'rgba':[1,1,1,1]},
      {'sample_id':'D_uniform_gray_A','group':'D_texture','view':'A','texture':False,'light':1.,'rgba':[.55,.55,.55,1]},
      {'sample_id':'D_uniform_green_A','group':'D_texture','view':'A','texture':False,'light':1.,'rgba':[.24,.55,.24,1]},
      {'sample_id':'E_recorded_B_texture','group':'E_view','view':'B','texture':True,'light':1.,'rgba':[1,1,1,1]},
      {'sample_id':'E_recorded_repeat_texture','group':'E_view','view':'repeat','texture':True,'light':1.,'rgba':[1,1,1,1]}]
    for c in conditions:c['faces']=face_text
    save(project_dir/'frozen_conditions.json',conditions)
    provenance={'kind':'finite_static_G0_visual_surface_diagnostic','new_mj_step':0,'dynamic_allowed':False,
      'grade':'G0_appearance_proxy; conditional metric surface from G1 evidence',
      'source_geometry_view':a.geometry_view,'source_texture_view':a.texture_view,
      'source_model_path':str(a.model),'source_model_sha256':PIN,
      'geometry_results_sha256':sha(a.geometry_results),'geometry_config_sha256':sha(a.geometry_config),
      'script_sha256':sha(pathlib.Path(__file__)),'source_texture_sha256':sha(texturepath),
      'sources':{v:{'frame':str(frame(v)),'metadata_sha256':sha(frame(v)/'metadata.json'),
         'rgb_sha256':sha(frame(v)/'rgb.png')} for v in ['A','repeat','B']},
      'source_view_texture_reuse':'source RGB directly reused; same-view prediction is reconstruction/self-reprojection diagnostic and cannot establish independent sim-domain generalization',
      'calibration_status':'all historical handeye not_independently_verified; registration_verified=false',
      'unproven':['true carton SKU and dimensions','full object6D ground truth','hidden sides and bottom',
        'thickness/mass/inertia/friction','cross-burst object stationarity','dynamic contact or grasp performance'],
      'scene_confounds':['neutral background vs real printed CHIEFS mat','two-triangle plane omits visible sides',
        'renderer lighting differs from acquisition','historical calibration not independently checked',
        'printed appearance comes directly from source frame'],
      'finger_display':'fixed existing P2 max50mm opening +/-25mm; raw right_finger feedback preserved but not treated as calibrated per-finger displacement',
      'texture_projected_uv_xy_px':texuv.tolist(),'texture_uv_outside_source_canvas':bool(np.any((texuv[:,0]<0)|(texuv[:,0]>=W)|(texuv[:,1]<0)|(texuv[:,1]>=H))),
      'uv_validation_required':'four directional source patches quantified with source RGB agreement; flipped UV invalidates texture claims',
      'UV_convention':'MuJoCo PNG skin uv v uses top-row source coordinates without 1-v inversion; v1/v2 failed attempts preserved',
      'conditions':conditions}
    save(project_dir/'provenance.json',provenance)
    records=[]
    baseline_mask=None
    texture_rgb=cv2.cvtColor(cv2.imread(str(texturepath)),cv2.COLOR_BGR2RGB)
    start=time.monotonic()
    for cond in conditions:
        folder=out/cond['sample_id'];folder.mkdir()
        modelpath=folder/'model.xml'
        scenechanges=build_xml(frozen/'robot_reference'/'model.xml',modelpath,vertices,uv,texturepath,
                              cond,frozen/'robot_reference'/'assets')
        try:
            m=mj.MjModel.from_xml_path(str(modelpath));d=mj.MjData(m)
            j=metadata(cond['view']);set_recorded_arm(m,d,j,mj)
            cid=mj.mj_name2id(m,mj.mjtObj.mjOBJ_CAMERA,'unknown_rgbd')
            if cid<0:raise ValueError('frozen wrist camera missing')
            Rgl=d.cam_xmat[cid].reshape(3,3).copy();position=d.cam_xpos[cid].copy()
            Tmj=np.eye(4);Tmj[:3,:3]=Rgl@np.diag([1,-1,-1]);Tmj[:3,3]=position
            Thist=transform(j);K=np.asarray(j['geometry']['K']).reshape(3,3)
            rdelta=Tmj[:3,:3].T@Thist[:3,:3]
            angle=math.degrees(math.acos(float(np.clip((np.trace(rdelta)-1)/2,-1,1))))
            projected,z=project(vertices,Tmj,K)
            historical_projection,hz=project(vertices,Thist,K)
            manual=config['views'].get(cond['view'],{}).get('corners_xy')
            manual_errors=None if manual is None else np.linalg.norm(projected-np.asarray(manual),axis=1).tolist()
            # Match old ideal renderer near clip; documented optical window
            # assumes front glass, without altering any camera housing mesh.
            near_before=float(m.vis.map.znear*m.stat.extent)
            m.vis.map.znear=max(float(m.vis.map.znear),.019361/float(m.stat.extent))
            near_after=float(m.vis.map.znear*m.stat.extent)
            m.vis.quality.offsamples=0
            r=mj.Renderer(m,489,653)
            option=mj.MjvOption()
            option.flags[mj.mjtVisFlag.mjVIS_SKIN]=True
            option.skingroup[:]=1
            r.update_scene(d,camera='unknown_rgbd',scene_option=option)
            rgb=r.render().copy()
            cv2.imwrite(str(folder/'rgb.png'),cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR))
            r.enable_depth_rendering()
            depth=r.render().copy().astype(np.float32)
            r.disable_depth_rendering()
            np.save(str(folder/'depth.npy'),depth)
            r.enable_segmentation_rendering()
            seg=r.render().copy()
            r.disable_segmentation_rendering()
            skinid=mj.mj_name2id(m,mj.mjtObj.mjOBJ_SKIN,'carton_observed_surface')
            target=(seg[:,:,0]==skinid)&(seg[:,:,1]==int(mj.mjtObj.mjOBJ_SKIN))
            np.save(str(folder/'ideal_target_mask.npy'),target)
            cv2.imwrite(str(folder/'ideal_target_mask.png'),target.astype(np.uint8)*255)
            r.close()
            if baseline_mask is None:
                baseline_mask=target.copy()
            union=np.count_nonzero(target|baseline_mask)
            shape_iou=None if cond['view']!='A' or not union else float(np.count_nonzero(target&baseline_mask)/union)
            texture_check=None
            if cond['texture']:
                M=cv2.getPerspectiveTransform(texuv.astype(np.float32),projected.astype(np.float32))
                expected=cv2.warpPerspective(texture_rgb,M,(653,489),flags=cv2.INTER_LINEAR)
                wrong_y=cv2.warpPerspective(texture_rgb[::-1].copy(),M,(653,489),flags=cv2.INTER_LINEAR)
                interior=cv2.erode(target.astype(np.uint8),np.ones((5,5),np.uint8)).astype(bool)
                def corr(x,y,mask):
                    a=x[mask].astype(float).ravel();b=y[mask].astype(float).ravel()
                    return None if len(a)<30 or np.std(a)<1e-6 or np.std(b)<1e-6 else float(np.corrcoef(a,b)[0,1])
                source_chroma=expected.astype(float)/(expected.sum(axis=2,keepdims=True)+1e-8)
                render_chroma=rgb.astype(float)/(rgb.sum(axis=2,keepdims=True)+1e-8)
                chroma_mae=None if not interior.any() else float(np.abs(source_chroma-render_chroma)[interior].mean())
                # Four source-coordinate regions provide a directional feature
                # check. They are observation patches, not semantic mask GT.
                invM=np.linalg.inv(M);yy,xx=np.indices(target.shape)
                sourcexy=np.c_[xx.ravel(),yy.ravel(),np.ones(xx.size)]@invM.T
                sourcexy=sourcexy[:,:2]/sourcexy[:,2,None]
                srcpoly=texuv.astype(np.float32)
                local=cv2.getPerspectiveTransform(srcpoly,np.array([[0,0],[1,0],[1,1],[0,1]],np.float32))
                localuv=np.c_[sourcexy,np.ones(len(sourcexy))]@local.T
                localuv=localuv[:,:2]/localuv[:,2,None]
                feature=[]
                for cellid,(lo,hi) in enumerate([([.1,.1],[.45,.45]),([.55,.1],[.9,.45]),([.1,.55],[.45,.9]),([.55,.55],[.9,.9])]):
                    cm=((localuv[:,0]>=lo[0])&(localuv[:,0]<=hi[0])&(localuv[:,1]>=lo[1])&(localuv[:,1]<=hi[1])).reshape(target.shape)&interior
                    feature.append({'source_top_face_cell':cellid,'source_local_bounds':[lo,hi],'pixels':int(cm.sum()),
                                    'correct_source_rgb_correlation':corr(rgb,expected,cm),
                                    'wrong_vertical_source_correlation':corr(rgb,wrong_y,cm)})
                texture_check={'scope':'same-source RGB self-reprojection diagnostic only; NOT independent sim generalization',
                    'UV_convention':'MuJoCo PNG skin UV v=(source_pixel_y+0.5)/height; no vertical inversion',
                    'interior_pixels':int(interior.sum()),'correct_source_rgb_correlation':corr(rgb,expected,interior),
                    'wrong_vertical_source_correlation':corr(rgb,wrong_y,interior),
                    'chromaticity_mean_absolute_error':chroma_mae,'four_directional_source_patches':feature,
                    'expected_image_method':'source RGB plane homography from source and rendered projected corners',
                    'remaining_error_sources':['rasterization','lighting','two-triangle perspective texture interpolation']}
            diag={'camera':'unknown_rgbd','unchanged_wrist_installation':True,'joint_state_source':j['joint_feedback'],
              'T_base_from_optical_mujoco':Tmj.tolist(),'T_base_from_optical_historical':Thist.tolist(),
              'camera_tf_translation_difference_m':float(np.linalg.norm(Tmj[:3,3]-Thist[:3,3])),
              'camera_tf_rotation_difference_deg':angle,'historical_TF_is_not_independent_GT':True,
              'predicted_polygon_xy_px':projected.tolist(),'predicted_axial_depth_m':z.tolist(),
              'historical_TF_polygon_xy_px':historical_projection.tolist(),'historical_axial_depth_m':hz.tolist(),
              'manual_candidate_corners_xy_px':manual,'corner_reprojection_errors_px':manual_errors,
              'corner_annotation_not_semantic_ground_truth':True,'target_pixels':int(target.sum()),
              'near_clip_before_m':near_before,'near_clip_m':near_after,
              'near_clip_basis':'existing documented optical-window idealization; no camera installation or collision changes',
              'depth_semantics':'ideal axial float32 metres; not D405 performance',
              'visible_skin_groups':option.skingroup.tolist(),
              'A_fixed_shape_mask_iou_to_baseline':shape_iou,
              'texture_source_agreement':texture_check,
              'rgb_nonzero_values':int(np.count_nonzero(rgb)),
              'raw_segmentation_unique_pairs':np.unique(seg.reshape(-1,2),axis=0).tolist(),
              'scene_changes':scenechanges,'new_mj_step':0}
            save(folder/'diagnostics.json',diag)
            record={'sample_id':cond['sample_id'],'group':cond['group'],
              'rgb_path':str((folder/'rgb.png').relative_to(root)),
              'depth_path':str((folder/'depth.npy').relative_to(root)),'depth_scale_m':1.,
              'target_mask_path':str((folder/'ideal_target_mask.npy').relative_to(root)),
              'model_path':str(modelpath.relative_to(root)),'diagnostics_path':str((folder/'diagnostics.json').relative_to(root)),
              'condition':cond,'view':cond['view'],'model_grade':'G0_visual_surface',
              'new_mj_step':0,'target_pixels':int(target.sum()),'status':'rendered' if target.any() else 'rendered_no_target_pixels',
              'provenance_path':str((project_dir/'provenance.json').relative_to(root)),
              'rgb_sha256':sha(folder/'rgb.png'),'depth_sha256':sha(folder/'depth.npy'),
              'target_mask_sha256':sha(folder/'ideal_target_mask.npy')}
            records.append(record)
        except Exception as exc:
            failure={'sample_id':cond['sample_id'],'group':cond['group'],'status':'failed',
                     'error':str(exc),'traceback':traceback.format_exc(),'new_mj_step':0,
                     'model_path':str(modelpath.relative_to(root))}
            save(folder/'failure.json',failure);records.append(failure)
        save(out/'index.json',records)
    save(out/'run_summary.json',{'new_mj_step':0,'samples_requested':len(conditions),
        'samples_rendered':sum(r['status'].startswith('rendered') for r in records),
        'failures':sum(r['status']=='failed' for r in records),'elapsed_sec':time.monotonic()-start,
        'hardware_connected':False,'formal_E01_or_E02_started':False,
        'index_path':str((out/'index.json').relative_to(root))})
    print(json.dumps({'output':str(out),'samples':len(records),'rendered':sum(r['status'].startswith('rendered') for r in records)},ensure_ascii=False))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=pathlib.Path,required=True)
    p.add_argument('--run-suffix',default='v3',help='new immutable attempt suffix; no overwrite')
    p.add_argument('--model',type=pathlib.Path,default=PARENT/'project/simulation/reference_scene/model.xml')
    p.add_argument('--geometry-results',type=pathlib.Path,default=pathlib.Path('/tmp/carton01_geometry/geometry_results.json'))
    p.add_argument('--geometry-config',type=pathlib.Path,default=pathlib.Path('/tmp/carton01_geometry/geometry_config.json'))
    p.add_argument('--geometry-view',choices=['A','B'],default='A')
    p.add_argument('--texture-view',choices=['A','B'],default='A')
    args=p.parse_args()
    # Resolve input paths before chdir, including script provenance.
    args.model=args.model.resolve();args.geometry_results=args.geometry_results.resolve();args.geometry_config=args.geometry_config.resolve()
    __file__=str(pathlib.Path(__file__).resolve())
    run(args)
