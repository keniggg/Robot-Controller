import sys,json,time,importlib.util
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_session_service import stop_owned,unit_info,BROKER,DISPATCH
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'stop_data_r1122';s,b=_storage(o,'ssd');o.mkdir()
P=C/'link_r1114/experiments/gpu_render_task_r1116/physics';assert (P/'worker_results.json').exists() and (P/'render_channel/closed.json').exists()
helper=W/'.runtime/simulation_resume_r1017/render_stop_owned_r1092.py';spec=importlib.util.spec_from_file_location('owned_stop',helper);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
r=m.stop_render_owned('simulation-render-data-r1115.service',C/'render_task_r1115/session.json',C/'render_task_r1115/broker',timeout_sec=8.)
write_new(o/'render_stop.json',r)
errors=[]
for unit in [DISPATCH,BROKER]:
 try:stop_owned(unit,C/'link_r1114/session.json')
 except Exception as exc:errors.append(dict(unit=unit,type=type(exc).__name__,message=str(exc)))
write_new(o/'results.json',dict(render_stop=reference(o/'render_stop.json'),render_complete=r['complete'],cuda_stop_errors=errors,units={u:unit_info(u) for u in ['simulation-render-data-r1115.service',BROKER,DISPATCH,'simulation-gpu-render-task-r1116.service']},world_first_failure='CONTACT_PREGRASP_EXECUTION_REJECTED: PHYSICAL_TYPED_REJECTED REFERENCE_ARM_INVALID',physical_steps=53660,simulation_time_sec=107.31999999993128,full_phase_success=False,lift_tested=False))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(json.dumps(dict(render_complete=r['complete'],render_errors=r['errors'],cuda_stop_errors=errors),ensure_ascii=False))
