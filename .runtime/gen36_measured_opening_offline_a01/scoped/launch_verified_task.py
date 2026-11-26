"""Witness two module loads, then leave the original Catkin task entry in charge."""
import hashlib
import json
import os
from pathlib import Path
import runpy
import sys
import time

binding_path = Path(sys.argv[1])
receipt = binding_path.parent
binding = json.loads(binding_path.read_text())
targets = {r['path']: r['after'] for r in binding['files']}
seen = set()
wrapper = binding['wrapper']
sys.argv[:] = [wrapper] + sys.argv[2:]
sys.path[0] = str(Path(wrapper).parent)

def witness(frame, event, arg):
    if event != 'call':
        return
    code = frame.f_code
    name = code.co_filename
    if code.co_name != '<module>' or name not in targets or name in seen:
        return
    raw = Path(name).read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    if digest != targets[name] or code != compile(raw, name, 'exec', dont_inherit=True):
        raise RuntimeError('task module bytecode or source differs: ' + name)
    with (receipt / 'actual_modules.jsonl').open('a') as f:
        f.write(json.dumps(dict(pid=os.getpid(), path=name, sha256=digest, time_ns=time.time_ns()))+'\n')
    seen.add(name)
    if len(seen) == len(targets):
        sys.setprofile(None)

sys.setprofile(witness)
from alicia_flexible_grasp.vision import regular_box_inference
runpy.run_path(wrapper, run_name='__main__')
