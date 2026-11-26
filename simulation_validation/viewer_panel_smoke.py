"""Finite offline Tk rendering check against one real recorded state."""
import argparse
import json
from pathlib import Path
import time
import tkinter as tk

from PIL import ImageGrab
from .evidence import reference, write_new
from .viewer_panel import TelemetryPanel
from .windows_viewer import validate_frame


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--state',type=Path,required=True)
    p.add_argument('--manifest',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();a.output.mkdir()
    raw=a.state.read_bytes();(a.output/'actual_state_input.json').write_bytes(raw)
    frame=json.loads(raw);manifest=json.loads(a.manifest.read_bytes());validate_frame(frame,manifest)
    root=tk.Tk();panel=TelemetryPanel(root,manifest)
    panel.update(frame,streaming=False,age=0.,error='',paused=False,fps=0.,renderer='Ubuntu offline Tk render test')
    root.update();time.sleep(.2);root.update()
    box=(root.winfo_rootx(),root.winfo_rooty(),root.winfo_rootx()+root.winfo_width(),root.winfo_rooty()+root.winfo_height())
    ImageGrab.grab(xdisplay=root.winfo_screen()).crop(box).save(a.output/'panel.png')
    result=dict(schema=1,kind='native_Tk_display_test_with_recorded_real_state',
        run_id=frame['run_id'],model_sha256=frame['model_sha256'],state=reference(a.output/'actual_state_input.json'),
        manifest=reference(a.manifest),joint_rows=len(panel.joints.get_children()),images=len(panel.images),
        headline=panel.text['headline'].get(),decision=panel.text['decision'].get(),
        task_text=panel.stage_text.get(),image=reference(a.output/'panel.png'),
        physics_steps_executed=0,windows_rendering_tested=False,network_used=False)
    assert result['joint_rows']==8 and result['images']==2
    assert '回放' in result['headline'] or '已结束' in result['headline']
    write_new(a.output/'results.json',result);root.destroy();print(json.dumps(result,ensure_ascii=False))


if __name__=='__main__':main()
