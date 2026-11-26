"""Native MuJoCo read-only viewer. No ROS, control RPCs or physics stepping."""
import argparse
import bisect
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import threading
import time
import urllib.request
import urllib.parse


def load_scene(root):
    import mujoco
    manifest=json.loads((root/'manifest.json').read_text(encoding='utf8'))
    if mujoco.__version__!=manifest['mujoco_version']:
        raise ValueError('MuJoCo must match '+manifest['mujoco_version'])
    for name,expected in manifest['files'].items():
        path=(root/name).resolve()
        if root.resolve() not in path.parents or hashlib.sha256(path.read_bytes()).hexdigest()!=expected:
            raise ValueError('Scene asset hash mismatch: '+name)
    model=mujoco.MjModel.from_xml_path(str(root/'model.xml'))
    if (model.nq,model.nv,model.nu)!=(manifest['nq'],manifest['nv'],manifest['nu']):
        raise ValueError('Model layout mismatch')
    if mujoco.mj_stateSize(model,manifest['state_spec'])!=manifest['state_size']:
        raise ValueError('State layout mismatch')
    return manifest,model


def display_mode(frame, streaming, received, age, error):
    if frame.get('mode') == 'static_model_inspection':
        return 'STATIC A model inspection / no physics or grasp'
    if not streaming:return 'RECORDED mj_step playback'
    if not received:return 'WAITING for Ubuntu state'
    if frame.get('mode')=='finished_mj_step':return 'Ubuntu physics finished / last state'
    if age>2. or error:return 'STALE Ubuntu state'
    if frame.get('mode')=='between_live_cycles':return 'Ubuntu between physics cycles'
    return 'LIVE Ubuntu mj_step' if frame.get('mode')=='live_mj_step' else 'WAITING for real physics progress'


def validate_frame(frame,manifest):
    if (frame.get('schema')!=1 or frame.get('run_id')!=manifest['run_id']
            or frame.get('model_sha256')!=manifest['model_sha256']
            or len(frame.get('state',[]))!=manifest['state_size']
            or any(type(v) not in (float,int) or not math.isfinite(v) for v in frame['state'])):
        raise ValueError('Frame/model identity or state mismatch')
    return frame


class Stream:
    def __init__(self,url,manifest):
        parsed=urllib.parse.urlparse(url)
        if parsed.scheme not in ('http','https') or parsed.username or parsed.password or parsed.query or parsed.fragment:
            raise ValueError('Expected explicit read-only display URL')
        self.url=url.rstrip('/')+'/state.json';self.manifest=manifest
        self.frame=None;self.error='waiting for Ubuntu';self.received=0.;self.stopped=threading.Event()
        self.lock=threading.Lock()
        self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
    def replace_manifest(self,manifest):
        with self.lock:
            self.manifest=manifest;self.frame=None;self.error='waiting for new task state';self.received=0.
    def run(self):
        # Ignore system proxies for a local VM connection; only GET this route.
        opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
        while not self.stopped.is_set():
            began=time.perf_counter()
            try:
                with opener.open(self.url,timeout=2.) as response:
                    raw=response.read(2*1024*1024+1)
                if len(raw)>2*1024*1024:raise ValueError('Oversized display state')
                with self.lock:
                    frame=validate_frame(json.loads(raw),self.manifest)
                    if self.frame is None or (frame['sequence'],frame['cycle'],frame['phase'])!=(self.frame['sequence'],self.frame['cycle'],self.frame['phase']):
                        self.received=time.monotonic()
                    self.frame=frame;self.error=''
            except Exception as exc:
                with self.lock:self.error=str(exc)
            self.stopped.wait(max(0.,1./30.-(time.perf_counter()-began)))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene',type=Path,default=Path(__file__).resolve().parent/'scene')
    parser.add_argument('--source',help='Ubuntu display relay URL; omitted = explicitly labelled local physics replay')
    parser.add_argument('--fixed-scene',action='store_true',
        help='disable resident cross-task scene following for a diagnostic display')
    parser.add_argument('--check-only',action='store_true')
    parser.add_argument('--rgbd-mode',choices=('local','source'),default='local',
        help='local: render fixed camera from received states; source: show Ubuntu diagnostic frames')
    parser.add_argument('--rgbd-hz',type=float,default=20.)
    parser.add_argument('--render-check-only',action='store_true',help='render frozen states once; no physics stepping')
    parser.add_argument('--state-json',type=Path,help='identity-bound local state for --render-check-only')
    args=parser.parse_args()
    if not math.isfinite(args.rgbd_hz) or not 1.<=args.rgbd_hz<=30.:
        raise ValueError('local RGB-D target rate must be between 1 and 30 Hz')
    if args.state_json and not args.render_check_only:
        raise ValueError('--state-json is only for a finite render check')
    import mujoco
    import numpy as np
    manifest,model=load_scene(args.scene)
    frames=json.loads((args.scene/'frames.json').read_text())
    for frame in frames:validate_frame(frame,manifest)
    if args.check_only:
        data=mujoco.MjData(model)
        for frame in frames:
            mujoco.mj_setState(model,data,np.asarray(frame['state']),manifest['state_spec'])
            mujoco.mj_forward(model,data)
        print(json.dumps(dict(model_loaded=True,frames=len(frames),version=mujoco.__version__,
            state_validated=True,renderer_tested=False,physics_stepped=False)))
        return 0
    try:
        from .local_rgbd import LocalRgbdRenderer
    except ImportError:
        from local_rgbd import LocalRgbdRenderer
    if args.render_check_only:
        renderer=LocalRgbdRenderer(model,manifest,validate_frame)
        try:
            selected=[json.loads(args.state_json.read_text(encoding='utf8'))] if args.state_json else frames
            for frame in selected:renderer.render(frame)
            result=renderer.diagnostics()
            result.update(kind='local_rgbd_finite_render_check',run_id=manifest['run_id'],
                model_sha256=manifest['model_sha256'],network_used=False,source='recorded state; not live')
            print(json.dumps(result,ensure_ascii=False,indent=2))
        finally:renderer.close()
        return 0
    import mujoco.viewer
    import glfw
    from OpenGL import GL
    import tkinter as tk
    from tkinter import ttk
    try:
        from .viewer_panel import TelemetryPanel
    except ImportError:
        from viewer_panel import TelemetryPanel
    dashboard=tk.Tk();panel=TelemetryPanel(dashboard,manifest)
    paused=False;reset=False;stopped=False
    def toggle():
        nonlocal paused
        paused=not paused
    def restart():
        nonlocal reset
        reset=True
    def stop():
        nonlocal stopped
        stopped=True
    controls=panel.controls
    ttk.Button(controls,text='Pause display',command=toggle).pack(side='left',padx=8,pady=8)
    ttk.Button(controls,text='Replay from start',command=restart,state='disabled' if args.source else 'normal').pack(side='left',padx=8)
    ttk.Button(controls,text='Close viewer',command=stop).pack(side='right',padx=8)
    dashboard.protocol('WM_DELETE_WINDOW',stop)
    stream=Stream(args.source,manifest) if args.source else None
    follower=None;reload_job=None;reload_scene=None
    if args.source and not args.fixed_scene:
        try:
            from .viewer_follow import SceneFollower,WindowReload
        except ImportError:
            from viewer_follow import SceneFollower,WindowReload
        follower=SceneFollower(args.source,args.scene,manifest,load_scene,validate_frame)
    data=mujoco.MjData(model);origin=time.monotonic();pause_at=None;frame=frames[0];draws=0;report_at=origin;fps=0.
    duration=max(.01,frames[-1]['simulation_time_sec']+2.)
    frame_from_stream=False;age=float('inf');panel_at=0.;camera_at=0.
    local_renderer=None;local_camera=None;local_error='';local_stats=None
    render_info={'platform':sys.platform,'python':sys.version,'mujoco':mujoco.__version__,'gpu_verified':False}
    if not glfw.init():raise RuntimeError('Windows OpenGL initialization failed')
    glfw.window_hint(glfw.VISIBLE,glfw.FALSE)
    probe=glfw.create_window(64,64,'MuJoCo renderer probe',None,None)
    if not probe:raise RuntimeError('Windows OpenGL context creation failed')
    glfw.make_context_current(probe)
    for key,constant in (('gl_vendor',GL.GL_VENDOR),('gl_renderer',GL.GL_RENDERER),('gl_version',GL.GL_VERSION)):
        value=GL.glGetString(constant);render_info[key]=value.decode(errors='replace') if value else None
    render_info['gpu_verified']=bool(render_info.get('gl_renderer') and '4070' in render_info['gl_renderer'])
    glfw.make_context_current(None);glfw.destroy_window(probe);glfw.default_window_hints();glfw.terminate()
    print(json.dumps(render_info,indent=2),flush=True)
    diagnostics=Path(__file__).resolve().parent/'viewer_diagnostics.json'
    diagnostics.write_text(json.dumps(render_info,indent=2))
    frame_times=[f['simulation_time_sec'] for f in frames]
    print('Camera controls: left drag rotate; right drag pan; wheel zoom. No robot control.',flush=True)
    with mujoco.viewer.launch_passive(model,data,show_left_ui=False,show_right_ui=False) as viewer:
        if args.rgbd_mode=='local':
            try:local_renderer=LocalRgbdRenderer(model,manifest,validate_frame)
            except Exception as exc:local_error=str(exc)
        viewer.cam.distance=1.05;viewer.cam.azimuth=135;viewer.cam.elevation=-25;viewer.cam.lookat[:]=[0.,-.12,.18]
        while viewer.is_running() and not stopped:
            start=time.perf_counter();now=time.monotonic();dashboard.update()
            if follower and reload_job is None:
                offered=follower.take()
                if offered:
                    next_manifest,next_model,next_frames,next_root=offered
                    next_data=mujoco.MjData(next_model)
                    mujoco.mj_setState(next_model,next_data,np.asarray(next_frames[0]['state']),next_manifest['state_spec'])
                    mujoco.mj_forward(next_model,next_data)
                    reload_scene=(next_manifest,next_model,next_data,next_frames)
                    try:reload_job=WindowReload(viewer,next_model,next_data)
                    except Exception as exc:
                        follower.error=str(exc);reload_scene=None
            if reload_job is not None and reload_job.done.is_set():
                if reload_job.error:
                    follower.error=reload_job.error
                else:
                    manifest,model,data,frames=reload_scene
                    frame=frames[0];frame_from_stream=False;age=float('inf')
                    stream.replace_manifest(manifest);panel.manifest=manifest
                    panel.clear_images('等待新任务图像')
                    if local_renderer:local_renderer.close()
                    local_renderer=None;local_camera=None;local_stats=None
                    if args.rgbd_mode=='local':
                        try:local_renderer=LocalRgbdRenderer(model,manifest,validate_frame)
                        except Exception as exc:local_error=str(exc)
                    follower.accepted(manifest)
                reload_job=None;reload_scene=None
            if reload_job is not None:
                panel.text['headline'].set('等待场景切换 · 原生显示窗口保持打开')
                time.sleep(.01)
                continue
            if reset:origin=now;reset=False
            if paused and pause_at is None:pause_at=now
            if not paused and pause_at is not None:origin+=now-pause_at;pause_at=None
            status=''
            if not paused:
                if stream:
                    with stream.lock:incoming=stream.frame;age=now-stream.received if stream.received else float('inf');status=stream.error
                    if follower and follower.error:status+=' / '+follower.error
                    if incoming:frame=incoming;frame_from_stream=True
                    if age>2. and frame.get('mode')!='static_model_inspection':
                        status='STALE / disconnected: holding last state. '+status
                else:
                    t=(now-origin)%duration
                    index=max(0,min(len(frames)-1,bisect.bisect_right(frame_times,t)-1))
                    frame=frames[index]
            with viewer.lock():
                mujoco.mj_setState(model,data,np.asarray(frame['state']),manifest['state_spec'])
                mujoco.mj_forward(model,data)
                viewer.perturb.active=0
            viewer.sync();draws+=1
            if local_renderer and now>=camera_at:
                try:
                    local_camera=local_renderer.render(frame);local_stats=local_renderer.diagnostics();local_error=''
                except Exception as exc:
                    local_camera=None;local_error=str(exc)
                camera_at=time.monotonic()+1./args.rgbd_hz
            if now-report_at>=1.:
                fps=draws/(now-report_at);draws=0;report_at=now
                mode=display_mode(frame,bool(stream),frame_from_stream,age,stream.error if stream else '')
                render_info.update(last_fps=fps,last_sequence=frame['sequence'],source=args.source,mode=mode,
                    resident_display=bool(follower),same_native_window_retained=True,
                    local_rgbd=local_stats,local_rgbd_error=local_error,rgbd_mode=args.rgbd_mode,
                    rgbd_target_hz=args.rgbd_hz,physics_steps_executed=0)
                diagnostics.write_text(json.dumps(render_info,indent=2))
            if now>=panel_at:
                try:
                    panel.update(frame,streaming=bool(stream),age=age,error=status,paused=paused,
                                 fps=fps,renderer=render_info.get('gl_renderer','unknown renderer'),
                                 local_camera=local_camera,local_mode=args.rgbd_mode=='local',
                                 local_error=local_error,local_stats=local_stats)
                except (ValueError,KeyError,TypeError) as exc:
                    render_info['panel_error']=str(exc)
                panel_at=now+(min(.1,1./args.rgbd_hz) if args.rgbd_mode=='local' else .1)
            remaining=1./60.-(time.perf_counter()-start)
            if remaining>0:time.sleep(remaining)
    if stream:stream.stopped.set()
    if follower:follower.close()
    if local_renderer:local_renderer.close()
    dashboard.destroy()
    (Path(__file__).resolve().parent/'viewer_diagnostics.json').write_text(json.dumps(render_info,indent=2))
    return 0


if __name__=='__main__':raise SystemExit(main())
