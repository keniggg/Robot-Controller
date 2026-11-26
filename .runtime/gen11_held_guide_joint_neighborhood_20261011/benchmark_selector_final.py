from pathlib import Path
import hashlib,importlib.util,json,math,statistics,time
import numpy as np
from alicia_flexible_grasp.robot import held_pregrasp_selection as current, held_axes_prediction as prediction
from alicia_flexible_grasp.robot.stationary_following import SerialUrdfFk, ARM_NAMES
s=Path(__file__).resolve().parent
out=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_no_skin_20261011T000625Z/verification/gen11_held_guide_joint_neighborhood/selector_api_benchmark_final_r2.json')
assert not out.exists()
def old_module(name):
 p=s/'source_before/src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot'/f'{name}.py'
 spec=importlib.util.spec_from_file_location('alicia_flexible_grasp.robot._baseline_'+name,p)
 m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
oldselect,oldguide=old_module('held_pregrasp_selection'),old_module('pregrasp_compensation')
newguide=prediction.remaining_budget_guide
source=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_no_skin_20261011T000625Z/gen11_analysis/independent_selector_soft_margins.json')
inputs=json.loads(source.read_text()); model=(s/'deployment/2026-10-08/runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf').read_text()
rows=[]
for index in (12,13):
 c=next(c for c in inputs['cases'] if c['index']==index)
 for mode,module,guide in [('baseline',oldselect,oldguide.remaining_budget_guide),('joint_neighbourhood_and_fallback',current,newguide)]:
  prediction.remaining_budget_guide=guide
  for repeat in range(1):
   fk=SerialUrdfFk(model,ARM_NAMES); started=time.monotonic();checks=[0]; deadline=started+15.
   def check():
    checks[0]+=1
    if time.monotonic()>=deadline:raise RuntimeError('original 15 second deadline consumed')
   try:
    command,evidence=module.select_held_pregrasp_endpoint(fk,c['source_sample'],*c['fixed_poses'],c['reconstructed_nominal_rad'],position_tolerance_m=.01,orientation_tolerance_rad=math.radians(5),deadline_check=check)
    result=dict(success=True,command_rad=command.tolist(),evidence=evidence)
   except prediction.HeldAxesPredictionError as exc: result=dict(success=False,code=str(exc),evidence=exc.evidence)
   result.update(index=index,plan_id=c['plan_id'],mode=mode,repeat=repeat,elapsed_sec=time.monotonic()-started,deadline_checks=checks[0]);rows.append(result)
prediction.remaining_budget_guide=newguide
summaries=[]
for i in (12,13):
 for mode in ('baseline','joint_neighbourhood_and_fallback'):
  same=[r for r in rows if r['index']==i and r['mode']==mode]
  summaries.append(dict(index=i,mode=mode,successes=sum(r['success'] for r in same),runs=len(same),median_sec=statistics.median(r['elapsed_sec'] for r in same),max_sec=max(r['elapsed_sec'] for r in same)))
report=dict(maximum_optimizer_attempts=3,scope='Offline GEN11 recorded source/goals plus reconstructed nominal; endpoint API only, not full path or physical success',source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),summaries=summaries,runs=rows)
out.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(dict(output=str(out),summaries=summaries),indent=2))
