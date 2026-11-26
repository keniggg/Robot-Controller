"""Create labelled views of sealed observation states, without physics or ctrl writes."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys

MODEL_SHA = 'f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57'
ASSET_SHA = {
    'base_link.STL': '32310d1b2a556da303235b6bb322cac9854ab942554993df50bc81dfc6e3751f',
    'Link1.STL': '00ebc589d18069853db01988083deddad2f8f4544df2c4cd10d5fc56da403cc8',
    'Link2.STL': '52720425532822c71f0c71c4372f3a198e21095b4238f2dac3cc75a4013ec740',
    'Link3.STL': 'ac7a05ab3b75e8f244a28d0ca886338e45acd30e992f5489ae033573f590b62f',
    'Link4.STL': 'd71631f2276387d6f096388edaabf2cf6b6ad081f78768ab72ad02cd31b33d07',
    'Link5.STL': 'd96dc8d494f05feac03b1f22f749f951542dd521b1c8a3234646a2c1035f9f2c',
    'Link6.STL': '4a27d9c31bce70799bda15268007741ef18b0f929aa3d5e810f90edc51e940ac',
    'Link7.STL': 'ff006151147d25c431d868fc6a0f46b96275690d30526d13c741ffe51ac6fcea',
    'Link8.STL': 'fd49b1a4c9ecf39854d0de1ee3645239aae2427cca6ce7a24b195bf041c6098e',
    'Grasp_base_measured_camera.STL': '07e4d4e1438f859511e38f6978e03347dda50ef204312dd1e5cfb4220f8036e7',
    'source_rgb_texture.png': 'ee26edc2818d59c889f1acd0efae2e7f7f16925573f973209c2a345a84cca1fd',
}
FLAGS = ('TIME','QPOS','QVEL','ACT','WARMSTART','CTRL','QFRC_APPLIED','XFRC_APPLIED',
         'EQ_ACTIVE','MOCAP_POS','MOCAP_QUAT','USERDATA','PLUGIN')
SCHEMA = 1


def need(ok, why):
    if not ok:
        raise ValueError(why)


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):
            h.update(b)
    return h.hexdigest()


def ref(path, root):
    p=path.resolve()
    key=str(p.relative_to(root)) if root == p or root in p.parents else str(p)
    return dict(path=key, sha256=digest(p), bytes=p.stat().st_size)


def state_time(archive):
    for name in ('simulation_time_s','simulated_seconds','simulation_time','source_simulated_seconds'):
        if name in archive:
            return float(archive[name])
    raise ValueError('Missing exact simulation time')


def populate_kinematics(mj,np,model,data,archive):
    full=np.asarray(archive['state'],dtype=np.float64)
    offset=0
    read={}
    for name in FLAGS:
        count=mj.mj_stateSize(model,getattr(mj.mjtState,'mjSTATE_'+name))
        read[name]=full[offset:offset+count]
        offset+=count
    need(offset==full.size==mj.mj_stateSize(model,mj.mjtState.mjSTATE_INTEGRATION)
         and int(archive['state_spec'])==int(mj.mjtState.mjSTATE_INTEGRATION),'WRONG_INTEGRATION_VECTOR')
    qpos=np.asarray(archive['qpos'],dtype=np.float64)
    need(qpos.shape==data.qpos.shape and qpos.tobytes()==read['QPOS'].tobytes() and np.isfinite(full).all(),
         'STORED_QPOS_DOES_NOT_MATCH_STATE')
    if 'qvel' in archive:
        need(np.asarray(archive['qvel'],dtype=np.float64).tobytes()==read['QVEL'].tobytes(),'STORED_QVEL_MISMATCH')
    if 'ctrl' in archive:
        need(np.asarray(archive['ctrl'],dtype=np.float64).tobytes()==read['CTRL'].tobytes(),'STORED_CTRL_MISMATCH')
    t=state_time(archive)
    need(read['TIME'].tolist()==[t],'STORED_CLOCK_MISMATCH')
    fresh_ctrl=data.ctrl.tobytes()
    data.time=t
    data.qpos[:]=qpos
    data.mocap_pos[:]=read['MOCAP_POS'].reshape(data.mocap_pos.shape)
    data.mocap_quat[:]=read['MOCAP_QUAT'].reshape(data.mocap_quat.shape)
    # Derived geometric pose and cameras only. No mj_step/mj_forward/mj_setState.
    mj.mj_kinematics(model,data)
    mj.mj_comPos(model,data)
    mj.mj_camlight(model,data)
    need(data.qpos.tobytes()==qpos.tobytes() and data.time==t and data.ctrl.tobytes()==fresh_ctrl,
         'RENDER_KINEMATICS_CHANGED_SOURCE_OR_CONTROL')
    return t,fresh_ctrl


def render(args):
    need(os.environ.get('INTEGRATED_SANDBOX')=='1','OFFLINE_ISOLATION_REQUIRED')
    os.environ.update(MUJOCO_GL='egl',PYOPENGL_PLATFORM='egl',LIBGL_ALWAYS_SOFTWARE='1',
                      LP_NUM_THREADS='2',EGL_PLATFORM='surfaceless')
    sys.path[:0]=[str(args.opengl_path),str(args.mujoco_path)]
    import mujoco as mj
    import numpy as np
    from PIL import Image,ImageDraw,ImageFont,PngImagePlugin
    from OpenGL import GL
    need(mj.__version__=='3.2.3' and digest(args.model)==MODEL_SHA,'WRONG_FROZEN_MODEL')
    for name,expected in ASSET_SHA.items():
        asset=args.model.parent/('assets' if name.endswith('.STL') else '')/name
        need(digest(asset)==expected,'WRONG_FROZEN_ASSET:'+name)
    root=args.root.resolve()
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    model=mj.MjModel.from_xml_path(str(args.model))
    need((model.nq,model.nv,model.nu,model.nmocap,model.opt.timestep)==(15,14,8,1,.002),'WRONG_DIMS')
    wrist='unknown_rgbd'
    wrist_id=int(mj.mj_name2id(model,mj.mjtObj.mjOBJ_CAMERA,wrist))
    need(wrist_id>=0,'FROZEN_WRIST_CAMERA_MISSING')
    wh=(int(model.vis.global_.offwidth),int(model.vis.global_.offheight))
    # Fixed free-camera parameters are explicitly excluded from visual observations.
    ext=dict(lookat_world_m=[-.06,-.16,.15],distance_m=.98,azimuth_deg=130.,
             elevation_deg=-30.)
    camera=mj.MjvCamera()
    camera.type=mj.mjtCamera.mjCAMERA_FREE
    camera.lookat[:]=ext['lookat_world_m']
    camera.distance=ext['distance_m'];camera.azimuth=ext['azimuth_deg'];camera.elevation=ext['elevation_deg']
    optical_scene=mj.MjvOption(); mj.mjv_defaultOption(optical_scene)
    # Visible CAD groups: 0 default, 1 original visuals, 2 + 4 current scene;
    # group 5 is the transparent collision proxy and remains disabled.
    optical_scene.geomgroup[4]=1
    optical_scene.geomgroup[5]=0
    optical_scene.skingroup[3]=1
    items=[]
    seen=set()
    # Explicit no hardware claim; EGL is software-lib context in sandbox.
    with mj.Renderer(model,height=wh[1],width=wh[0]) as renderer:
        def gl_string(name):
            v=GL.glGetString(name)
            return v.decode('ascii',errors='replace') if v else ''
        actual_gl=dict(vendor=gl_string(GL.GL_VENDOR),renderer=gl_string(GL.GL_RENDERER),
                       version=gl_string(GL.GL_VERSION))
        need(any(x in actual_gl['renderer'].lower() for x in ('llvmpipe','softpipe','swrast','software rasterizer')),
             'ISOLATED_SOFTWARE_OPENGL_NOT_ESTABLISHED:'+repr(actual_gl))
        for p in args.snapshot:
            archive=json.loads(p.read_bytes())
            need(archive['model_sha256']==MODEL_SHA,'SNAPSHOT_MODEL_WRONG')
            source=ref(p,root)
            d=mj.MjData(model)
            t,ctrl=populate_kinematics(mj,np,model,d,archive)
            step=int(archive.get('step',archive.get('source_step')))
            phase=p.stem.replace('_snapshot','')
            run=archive.get('run_id',archive.get('source_run_id'))
            need(run and '\n' not in run,'RUN_ID_MISSING')
            views=(('external_display',camera,'External display camera',ext),
                   ('wrist_unknown_rgbd',wrist,'Wrist camera: unknown_rgbd',
                    dict(camera_id=wrist_id,world_pos_m=d.cam_xpos[wrist_id].tolist(),
                         world_rotation_3x3=d.cam_xmat[wrist_id].reshape(3,3).tolist())))
            for tag,view,description,settings in views:
                renderer.update_scene(d,camera=view,scene_option=optical_scene)
                pic=renderer.render().copy()
                need(pic.dtype==np.uint8 and pic.shape==(wh[1],wh[0],3),'UNEXPECTED_RGB')
                require_range=int(pic.max())-int(pic.min())
                need(require_range>0,'EMPTY_RENDER')
                fname=f'{phase}_step_{step:04d}_{tag}.png'
                need(fname not in seen,'REPEATED_RENDER')
                seen.add(fname)
                observed=Image.fromarray(pic,mode='RGB')
                labelled=Image.new('RGB',(wh[0],wh[1]+55),'#121f2e')
                labelled.paste(observed,(0,0))
                draw=ImageDraw.Draw(labelled)
                font=ImageFont.load_default()
                draw.text((9,wh[1]+5),f'{description} | ID {wrist_id if tag=="wrist_unknown_rgbd" else "free_display"} | simulation-derived',
                          fill='#f4f7f8',font=font)
                draw.text((9,wh[1]+20),f'Run: {run}',fill='#dfe9ef',font=font)
                draw.text((9,wh[1]+35),f'Pilot step {step}; sim time {t:.17g} s; snapshot {source["sha256"][:12]}',
                          fill='#dfe9ef',font=font)
                imgpath=out/fname
                meta=PngImagePlugin.PngInfo()
                meta.add_text('run_id',str(run))
                meta.add_text('step',str(step))
                meta.add_text('simulation_time_s',repr(t))
                meta.add_text('camera',tag)
                meta.add_text('camera_id',str(wrist_id) if tag=='wrist_unknown_rgbd' else 'free_display')
                meta.add_text('snapshot_sha256',source['sha256'])
                meta.add_text('model_sha256',MODEL_SHA)
                with imgpath.open('xb') as f:
                    labelled.save(f,format='PNG',pnginfo=meta)
                with Image.open(imgpath) as check:
                    need(check.size==labelled.size and check.info['snapshot_sha256']==source['sha256'] and
                         np.array_equal(np.asarray(check)[:wh[1]],pic),'PNG_READBACK_DIFFERS')
                items.append(dict(figure_id=f'OBS-PILOT-01-screenshot-{phase}-{tag}',
                    output=ref(imgpath,root),snapshot=source,generator=ref(Path(__file__),root),
                    source_model_sha256=MODEL_SHA,run_id=run,step=step,simulation_time=t,
                    source_step=archive.get('source_step'), camera=tag,camera_id=wrist_id if tag=='wrist_unknown_rgbd' else 'free_display',camera_description=description,
                    camera_config=settings,raw_rgb_width=wh[0],raw_rgb_height=wh[1],
                    motion=False,integrations=0,ctrl_writes=0))
                need(d.ctrl.tobytes()==ctrl and d.time==t,'RENDERING_CHANGED_CLOCK_OR_CTRL')
    need(bool(items),'NO_SNAPSHOTS')
    with (out/'manifest.json').open('x',encoding='utf-8') as f:
        json.dump(dict(schema=SCHEMA,status='ACTUAL_SNAPSHOT_RENDER_PASS',images=items,
             model=ref(args.model,root),mujoco_version=mj.__version__, renderer='EGL software',actual_gl_context=actual_gl,
             no_physics=True,controls_written=0,sensor_capture_scope='offline depiction only; not a new RGB-D exposure',
             external_camera=ext, display_groups=dict(carton_side_geom_4=True, carton_top_skin_3=True,
             transparent_collision_geom_5=False)),f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('root','model','mujoco-path','opengl-path'):
        p.add_argument('--'+name,required=True,type=Path)
    p.add_argument('--snapshot',type=Path,action='append',required=True)
    render(p.parse_args())
