"""Render actual recorded A states, optionally draw Tk, never run mj_step."""
import argparse
from copy import deepcopy
import json
import os
from pathlib import Path
import time

from .evidence import reference,write_new


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene',type=Path,required=True)
    parser.add_argument('--state',type=Path,required=True)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--tk',action='store_true')
    args=parser.parse_args()
    output=args.output or Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    if args.output:args.output.mkdir()
    from .virtual_rgbd import graphics
    mj=graphics()
    import numpy as np
    from PIL import Image
    from .windows_viewer import load_scene,validate_frame
    from .local_rgbd import LocalRgbdRenderer
    manifest,model=load_scene(args.scene)
    def forbidden(*a,**kw):raise AssertionError('display attempted physics stepping')
    for name in ('mj_step','mj_step1','mj_step2','mj_Euler','mj_RungeKutta'):
        if hasattr(mj,name):setattr(mj,name,forbidden)
    frame=json.loads(args.state.read_bytes());before=deepcopy(frame)
    renderer=LocalRgbdRenderer(model,manifest,validate_frame)
    try:
        first=renderer.render(json.loads((args.scene/'frames.json').read_bytes())[0])
        camera=renderer.render(frame)
        count=renderer.render_count
        assert renderer.render(frame) is camera and renderer.render_count==count
        assert frame==before and camera['images_sent_to_algorithm'] is False
        Image.fromarray(camera['rgb_array']).save(output/'local_rgb.png')
        Image.fromarray(camera['depth_rgb_array']).save(output/'local_depth.png')
        np.save(output/'local_depth_m.npy',camera['depth_m'],allow_pickle=False)
        bad=dict(frame,run_id='wrong-session')
        try:renderer.render(bad)
        except ValueError:pass
        else:raise AssertionError('mixed session accepted')
        result=dict(kind='real_MuJoCo_recorded_state_local_render',state=reference(args.state),
            manifest=reference(args.scene/'manifest.json'),schema=1,run_id=manifest['run_id'],
            physical_steps_executed=0,windows_gpu_tested=False,source_state_unchanged=True,
            duplicate_frame_rendered_again=False,statistics=renderer.diagnostics(),
            images_differ_between_recorded_states=not np.array_equal(first['rgb_array'],camera['rgb_array']),
            width=camera['width'],height=camera['height'],fixed_depth_range_m=[.1,1.5])
        if args.tk:
            import tkinter as tk
            from .viewer_panel import TelemetryPanel
            root=tk.Tk();root.overrideredirect(True);root.geometry('1160x900+20+20')
            root.attributes('-topmost',True);panel=TelemetryPanel(root,manifest)
            panel.update(frame,streaming=False,age=0.,error='',paused=False,fps=0.,
                renderer=renderer.renderer_name,local_mode=True,local_camera=camera,local_stats=renderer.diagnostics())
            root.lift();root.update();time.sleep(.6);root.update()
            box=(root.winfo_rootx(),root.winfo_rooty(),root.winfo_rootx()+root.winfo_width(),root.winfo_rooty()+root.winfo_height())
            try:
                from PIL import ImageGrab
                ImageGrab.grab(xdisplay=root.winfo_screen()).crop(box).save(output/'panel.png')
                screenshot_backend='Pillow ImageGrab'
            except ImportError:
                # Ubuntu system Pillow may predate Linux ImageGrab support.
                # Use the existing GTK stack, without changing dependencies.
                import gi
                gi.require_version('Gdk','3.0')
                from gi.repository import Gdk
                pixbuf=Gdk.pixbuf_get_from_window(Gdk.get_default_root_window(),
                    box[0],box[1],box[2]-box[0],box[3]-box[1])
                if pixbuf is None:raise RuntimeError('local panel screenshot unavailable')
                pixbuf.savev(str(output/'panel.png'),'png',[],[])
                screenshot_backend='existing Ubuntu Gdk'
            with Image.open(output/'panel.png') as captured:
                if captured.convert('RGB').getpixel((5,5)) != (21,32,43):
                    raise AssertionError('desktop capture does not show the test panel')
            result.update(joint_rows=len(panel.joints.get_children()),panel_images=len(panel.images),
                headline=panel.text['headline'].get(),camera_note=panel.text['camera'].get(),
                screenshot_backend=screenshot_backend)
            assert result['joint_rows']==8 and result['panel_images']==2
            assert '已结束' in result['headline']
            root.destroy()
        write_new(output/'results.json',result);print(json.dumps(result,ensure_ascii=False))
    finally:renderer.close()


if __name__=='__main__':main()
