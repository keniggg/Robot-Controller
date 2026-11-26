"""Capture only newly launched SIM-E02-B MuJoCo native X11 client windows."""
import argparse
import json
import os
from pathlib import Path
import platform
import re
import subprocess
import sys
import time

import native_mujoco_replay_b as replay
from xwd_truecolor_b import decode
from vision_e02b import check_root

TITLE = re.compile(r'^\s*(0x[0-9a-f]+)\s+"MuJoCo : alicia_D_v5_5":', re.IGNORECASE)


def windows(cw):
    stat = subprocess.run(["xwininfo","-root","-tree"],cwd=str(cw),text=True,capture_output=True,check=True)
    return {m.group(1) for line in stat.stdout.splitlines() for m in [TITLE.search(line)] if m}


def owns(w, pid, cw):
    r=subprocess.run(["xprop","-id",w,"_NET_WM_PID"],cwd=str(cw),text=True,capture_output=True)
    m=re.search(r"=\s*(\d+)\s*$",r.stdout)
    return bool(m and int(m.group(1))==pid)


def snapshot(root,cw,output,name):
    runtime=cw/name
    runtime.mkdir()
    receipt=runtime/"replay_state.json"
    existing=windows(runtime)
    script=root/"scripts/native_mujoco_replay_b.py"
    command=[sys.executable,"-B",str(script),"--root",str(root),"--preset",name,
             "--hold-s","6","--receipt",str(receipt)]
    with (runtime/"gui.log").open("x",encoding="utf-8") as log:
        v=subprocess.Popen(command,cwd=str(runtime),stdout=log,stderr=log,env=dict(os.environ,MUJOCO_GL="glfw"))
        try:
            end=time.monotonic()+10
            matches=[]
            candidate_history=[]
            while time.monotonic()<end and v.poll() is None:
                candidates=windows(runtime)-existing
                matches=[id for id in candidates if owns(id,v.pid,runtime)]
                state=(sorted(candidates),sorted(matches),receipt.is_file())
                if not candidate_history or candidate_history[-1]!=state:
                    print("window-select",name,v.pid,state,flush=True)
                    candidate_history.append(state)
                if receipt.is_file() and len(matches)==1:
                    break
                time.sleep(.12)
            if len(matches)!=1 or not receipt.is_file():
                raise RuntimeError("isolated MuJoCo X11 window not uniquely identified")
            time.sleep(.40)
            raw_path=runtime/"native_client_window.xwd"
            subprocess.run(["xwd","-silent","-id",matches[0],"-out",str(raw_path)],cwd=str(runtime),check=True)
            raw=raw_path.read_bytes()
            dst=output/f"{name}_Ubuntu_native_MuJoCo.png"
            frame=decode(raw)
            with dst.open("xb") as f:
                frame.save(f,format="PNG")
            state=replay.read(receipt)
            state["screenshot_path"]=str(dst.relative_to(root))
            state["screenshot_sha256"]=replay.file_sha(dst)
            state["raw_x11_capture_path"]=str(raw_path.relative_to(root))
            state["raw_x11_capture_sha256"]=replay.file_sha(raw_path)
            state["image_dimensions_px"]=list(frame.size)
            state["GUI_client_window_limited_capture"]=True
            state["screenshot_backend"]="Ubuntu X11 client-window XWD + lossless PNG"
            state["Windows_GUI_capture"]=False
            state["source_replay_code_sha256"]=replay.file_sha(script)
            return state
        finally:
            try:
                v.wait(timeout=6)
            except subprocess.TimeoutExpired:
                v.terminate()
                v.wait(timeout=4)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,required=True)
    parser.add_argument("--preset",action="append",required=True)
    a=parser.parse_args()
    r=a.root.resolve(strict=True)
    check_root(r)
    if platform.system()!="Linux":
        raise RuntimeError("This capture wrapper is intended for native Linux verification.")
    cw=r/"logs/SIM_E02_B/native_gui_capture_lossless"
    cw.mkdir()
    out=r/"screenshots/SIM_E02_B/native_linux_mujoco"
    out.mkdir(exist_ok=True)
    rows=[]
    for p in a.preset:
        rows.append(snapshot(r,cw,out,p))
    m=out/"native_screenshot_manifest.json"
    with m.open("x",encoding="utf-8") as f:
        json.dump({"scope":"actual Ubuntu guest GUI screenshot; Windows screenshot pending",
                   "source_presets":str(replay.PRESETS),"presets_sha256":replay.file_sha(r/replay.PRESETS),
                   "implementation_sha256":replay.file_sha(Path(__file__).resolve()),"captures":rows},
                  f,ensure_ascii=False,indent=2)
        f.write("\n")
    print(f"Captured {len(rows)} native Ubuntu GUI screenshots.")
