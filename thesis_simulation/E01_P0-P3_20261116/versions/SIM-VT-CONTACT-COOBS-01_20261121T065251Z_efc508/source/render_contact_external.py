"""Render an archived exposure state with a named external free camera only."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as handle:
        for block in iter(lambda:handle.read(1048576),b''):
            h.update(block)
    return h.hexdigest()


def main(root, output, request):
    work=root/'source/worktree'
    os.environ.update(MUJOCO_GL='egl',PYOPENGL_PLATFORM='egl',LIBGL_ALWAYS_SOFTWARE='1',LP_NUM_THREADS='2')
    sys.path[:0]=[str(work/'.runtime/mujoco-3.2.3'),str(work/'simulation_validation/vendor/pyopengl_3_1_7')]
    import mujoco as mj
    import numpy as np
    from PIL import Image
    expected='f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57'
    model_path=root/'models/frozen_scene/model.xml'
    if mj.__version__!='3.2.3' or sha(model_path)!=expected:
        raise ValueError('Contact external renderer model identity mismatch')

    def forbid(*args,**kwargs):
        raise RuntimeError('External render must not integrate')
    for name in ('mj_step','mj_step1','mj_step2','mj_Euler','mj_RungeKutta','mj_implicit'):
        if hasattr(mj,name):
            setattr(mj,name,forbid)
    model=mj.MjModel.from_xml_path(str(model_path))
    scene_config=json.loads((root/'configs/appearances/D.json').read_bytes())
    support=mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM,'carton_work_support_geom')
    if support!=23 or scene_config['rgba']!=[0,0,0,1] or int(model.geom_matid[support])!=-1:
        raise ValueError('Contact external renderer appearance identity mismatch')
    model.geom_rgba[support]=scene_config['rgba']
    data=mj.MjData(model)
    opt=mj.MjvOption()
    opt.geomgroup[3]=opt.geomgroup[4]=1
    opt.geomgroup[5]=0
    ids={name:mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,name)
         for name in ('diagnostic_target','Link7','Link8')}
    camera=mj.MjvCamera()
    camera.type=mj.mjtCamera.mjCAMERA_FREE
    camera.azimuth=118.0
    camera.elevation=-25.0
    spec=mj.mjtState.mjSTATE_INTEGRATION
    result=[]
    with mj.Renderer(model,height=480,width=640) as renderer:
        from OpenGL import GL
        backend=GL.glGetString(GL.GL_RENDERER).decode()
        for frame in request:
            state_path=(root/frame['state']['path']).resolve(strict=True)
            if root not in state_path.parents or sha(state_path)!=frame['state']['sha256']:
                raise ValueError('Contact external renderer state hash mismatch')
            exact=np.load(state_path,allow_pickle=False)
            if exact.shape!=(mj.mj_stateSize(model,spec),) or not np.isfinite(exact).all():
                raise ValueError('Contact external renderer invalid state vector')
            mj.mj_setState(model,data,exact,spec)
            q=data.qpos.copy()
            v=data.qvel.copy()
            ctrl=data.ctrl.copy()
            mj.mj_kinematics(model,data)
            mj.mj_comPos(model,data)
            mj.mj_camlight(model,data)
            if data.time!=frame['simulation_time_s'] or not all(
                    np.array_equal(before,after) for before,after in ((q,data.qpos),(v,data.qvel),(ctrl,data.ctrl))):
                raise ValueError('External render changed time/state identity')
            carton=data.xpos[ids['diagnostic_target']]
            hand=(data.xpos[ids['Link7']]+data.xpos[ids['Link8']])*.5
            camera.lookat[:]=.60*carton+.40*hand+[0.,0.,.015]
            camera.distance=.29+float(np.linalg.norm(carton-hand))*.75
            renderer.update_scene(data,camera=camera,scene_option=opt)
            file=output/f"{frame['name']}_external_raw.png"
            if file.exists():
                raise FileExistsError(file)
            Image.fromarray(renderer.render().copy()).save(file)
            result.append({**frame,'image':file.name,'sha256':sha(file),'backend':backend,
                'camera':'external free camera, simulation-derived; never observer input',
                'camera_values':{'lookat_m':camera.lookat.tolist(),'distance_m':float(camera.distance),
                                 'azimuth_deg':camera.azimuth,'elevation_deg':camera.elevation},
                'new_mj_steps':0,'physical_model_sha256':expected,
                'appearance_config_sha256':sha(root/'configs/appearances/D.json')})
    with (output/'external_render_receipt.json').open('x',encoding='utf-8') as stream:
        json.dump(result,stream,ensure_ascii=False,indent=2)
        stream.write('\n')


if __name__=='__main__':
    arg=argparse.ArgumentParser(description=__doc__)
    arg.add_argument('--root',type=Path,required=True)
    arg.add_argument('--request',type=Path,required=True)
    arg.add_argument('--output',type=Path)
    a=arg.parse_args()
    out=a.output or Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    main(a.root.resolve(strict=True),out,json.loads(a.request.read_bytes()))
