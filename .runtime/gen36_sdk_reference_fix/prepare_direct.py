"""Bind the documented direct runner to the current launch and one recording."""
import ast
import hashlib
import json
from pathlib import Path

root=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log')
old=root/'gen36_d405_first_view_20261122_b01/physical_attempt_01/current_direct_attempt.py'
assert hashlib.sha256(old.read_bytes()).hexdigest()=='87fe1837bddca8530dcfa14ede081d044b344ff1d2be6eb6a22521da0b2dc328'
out=root/'gen36_direct_sdk_commit_20261122_a01'
pids=json.loads((out/'postrestart.json').read_text())['nodes']
instruction=json.loads((out/'switch_binding.json').read_text())['user_grasp']
s=old.read_text().replace("import base64","import subprocess\nimport base64",1)
old_startup=root/'full_latest_gen36_board_resume_20261122t071026z/core_dispatch.json'
s=s.replace(str(old_startup),str(out/'core_dispatch.json'))
s=s.replace("启动一次实物抓取，人员已离开",instruction)
a=s.index("        expected={");b=s.index("        current={}",a)
keys=('/alicia_d_driver_node','/bessica_d_hw_interface','/grasp_task_node','/grasp_mode_router','/alicia_supervisor_gui','/remote_grasp6d_node')
s=s[:a]+'        expected='+repr({k:pids[k]['pid'] for k in keys})+'\n'+s[b:]
s=s.replace("prewarm=load(W/'.runtime/prewarm_mode_grasp_runner_20261012.py','gen36_prewarm')","")
# Keep the exact live router acknowledgement checks, with the explicit direct
# strategy that the public mode-aware runner independently verifies at start.
src=Path('tools/run_recorded_manual_grasp.py').read_text()
node=next(n for n in ast.parse(src).body if isinstance(n,ast.FunctionDef) and n.name=='wait_selection_commit')
body=ast.get_source_segment(src,node)
assert body.count("'observe_return'")==1
body=body.replace("'observe_return'","'direct'").replace('timeout_sec=SELECTION_TIMEOUT_SEC','timeout_sec=original.SELECTION_TIMEOUT_SEC')
s=s.replace('class Attempt(original.Session):',body+'\n\nclass Attempt(original.Session):')
a=s.index('        elapsed=time.monotonic()');b=s.index('        self.prepare_publisher()',a)
s=s[:a]+s[b:]
s=s.replace("        require(time.monotonic()-elapsed < 15.,'prewarmed runner handoff budget exhausted')\n","")
s=s.replace("('unknown','observe_return')","('unknown','direct')")
s=s.replace("original.wait_selection_commit(self.rospy,before['selection'])","wait_selection_commit(self.rospy,before['selection'])")
s=s.replace("        self.was_released=True\n        return self.prepared.run_once(self.selected)",'''        command=[sys.executable,'-B','-u',str(W/'src/alicia_grasp_modes/scripts/mode_aware_grasp_runner.py'),
                 '--mode','unknown','--strategy','direct','--expected-selection-json',json.dumps(self.selected)]
        self.binding()
        self.report['command']=command
        self.save()
        self.runner_process=subprocess.Popen(command)
        self.was_released=True
        return self.runner_process.wait()''')
s=s.replace('a.prepared.process.poll()', 'a.runner_process.poll()')
s=s.replace("    if attempt.prepared is not None and (not attempt.was_released or attempt.prepared.process.poll() is not None):\n        attempt.prepared.close()\n","")
compile(s,'run_direct_once.py','exec')
with (out/'run_direct_once.py').open('x') as f:f.write(s)
print(out/'run_direct_once.py',hashlib.sha256(s.encode()).hexdigest())
