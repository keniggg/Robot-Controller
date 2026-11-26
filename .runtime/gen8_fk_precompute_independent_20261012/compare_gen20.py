from pathlib import Path
import importlib.util,json,hashlib,time
from copy import deepcopy
import numpy as np
from test_observation_prism_centre_preference import gen20_source
from alicia_grasp_modes import reachable_observation_views as original
import alicia_grasp_modes
w=Path.cwd();stage=w/'.runtime/gen8_fk_context_precompute_20261012/src/alicia_grasp_modes/src/alicia_grasp_modes'
alicia_grasp_modes.__path__.insert(0,str(stage))
spec=importlib.util.spec_from_file_location('alicia_grasp_modes._independent_gen20_precomputed',stage/'reachable_observation_views.py')
candidate=importlib.util.module_from_spec(spec);spec.loader.exec_module(candidate)
args,error=gen20_source.__wrapped__()
serial=lambda r:json.dumps(r,sort_keys=True,default=lambda v:v.tolist() if isinstance(v,np.ndarray) else v.item())
results={}
for objective in ('centered','joint_only'):
 rows_by={}
 for name,module in [('original',original),('candidate',candidate)]:
  preference=module._arrival_center_preference
  if objective=='joint_only':module._arrival_center_preference=lambda *a,_p=preference,**kw:dict(_p(*a,**kw),cost=0.)
  try:result=module.generate_reachable_observation_views(**args,clock=lambda:0.)
  finally:module._arrival_center_preference=preference
  rows_by[name]=result
 assert serial(rows_by['original'])==serial(rows_by['candidate'])
 results[objective]=dict(exact_output=True,result=rows_by['candidate'])
out=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z/verification/gen8_fk_precompute_gen20_exact_equivalence.json')
receipt=dict(passed=True,clock='controlled zero for equation/candidate equivalence only; not performance or production budget',results=results,source_sha256={m.__file__:hashlib.sha256(Path(m.__file__).read_bytes()).hexdigest() for m in [original,candidate]},motion_commands_sent=False,temperature_queried=False)
with out.open('x') as stream:stream.write(serial(receipt)+'\n')
print(json.dumps(dict(passed=True,counts={k:len(v['result'][0]) for k,v in results.items()},path=str(out))))
