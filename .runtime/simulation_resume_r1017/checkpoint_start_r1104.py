import sys,json,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'checkpoint_start_r1104';s,b=_storage(o,'ssd');o.mkdir()
for name in ['history_probe_root_review_r1085.md','post_pregrasp_monitor_r1097.md','render_stop_owned_r1092_checks.json']:
 p=Path('/tmp')/name
 if p.exists():(o/name).write_bytes(p.read_bytes())
record=dict(at_ns=time.time_ns(),state='running_one_actual_world_task',authorization=reference(C/'resume_r1083/authorization.json'),
 trace_checks=reference(C/'render_phase_trace_checks_r1084/results.json'),prior_history=reference(C/'render_phase_history_r1085/results.json'),
 prior_history_outcome='40 frames validated and acked; stop of entire process group prevented broker/trace final summaries; overall fail retained',
 stop_plan=reference(C/'render_shutdown_plan_r1091/criteria.json'),stop_checks=reference(C/'render_shutdown_checks_r1094/results.json'),
 current_history=reference(C/'render_shutdown_history_r1095/results.json'),current_history_outcome='new 40 frames plus broker and complete trace and normal wrapper exit all passed; zero physics',
 runtime_plan=reference(C/'runtime_plan_r1097/criteria.json'),task_start=reference(C/'gpu_render_task_r1098/start.json'),workers=reference(C/'gpu_render_task_r1098/actual_worker.json'),
 manifest=reference(C/'source_manifest_r1094.json'),physics_path=str(C/'link_r1099/experiments/gpu_render_task_r1101/physics'),
 full_phase_success=False,lift_tested=False,new_user_deadline=None,automatic_retry=False,storage_binding=b)
write_new(o/'PROGRESS.json',record)
(o/'PROGRESS.md').write_text('恢复后已完成105项HTTP契约隔离检查、14项主机停止顺序隔离检查、新40帧传输与完整封口。原R1085保留整体失败。当前同一冻结场景的一次完整物理任务R1101运行中，真实CUDA与R3已注册并完成推理往返；完整补视至受力闭合尚未验收，不抬升。\n')
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(str(o))
