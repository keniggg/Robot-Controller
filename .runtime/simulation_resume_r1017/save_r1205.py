import json,sys,time,shutil
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());out=C/'checkpoint_r1205';s,b=_storage(out,'ssd');out.mkdir()
P=C/'link_r1199/experiments/gpu_render_task_r1201/physics';worker=json.loads((P/'worker_results.json').read_bytes());review=json.loads((C/'runtime_review_r1202/results.json').read_bytes());assert review['cleanup_complete']
refs={name:reference(C/rel) for name,rel in [('clearance','speed_clearance_r1191/results.json'),('speed_plan','simulation_speed_plan_r1192/criteria.json'),('parameters','simulation_speed_parameters_r1192/derived_parameters.json'),('checks','simulation_speed_checks_r1193/results.json'),('source_manifest','source_manifest_r1193.json'),('qualification','simulation_speed_requalification_r1194/results.json'),('tracking','main_motion_speed_r1196/results.json'),('runtime_plan','runtime_plan_r1197/criteria.json'),('review','runtime_review_r1202/results.json')]}
notes=[]
for name in ['r1201_chain.md','r1187_speed_clearance.md','ipc_receive_buffer_followup_r1203.md','perception_affinity_followup_r1204.md']:
 p=Path('/tmp')/name
 if p.exists():shutil.copyfile(p,out/name);notes.append(reference(out/name))
write_new(out/'PROGRESS.json',dict(schema=1,at_utc_ns=time.time_ns(),user_paused=False,work_continues=True,hardware_connected=False,lift_tested=False,production_source_unchanged=True,full_phase_success=False,physical_steps=worker['total_physical_steps'],physics_wall_sec=worker['physics_wall_sec'],completed=['three-speed original geometry counterfactual','168 targeted checks','seven fresh qualification cases','2x actual long-motion component','full-task supplemental motion and three-frame qualification','new CUDA reperception and replanning','actual 95.722542687sec main pregrasp motion completed'],first_failure='CONTACT_LINEAR_COMPENSATION_FAILED / PHYSICAL_TYPED_REJECTED: REFERENCE_ARM_INVALID',failure_evidence='hardware ARM passed; same-word100ms keepalive committed between driver QUERY and ARM; driver actual SDK receipt still previous stamp, pending_complete=false in ARM evidence',next='frozen minimal ARM handoff scheduling correction with negative controls, then a fresh complete task; no tolerance/physics/timeout relaxation',refs=refs,worker=reference(P/'worker_results.json'),notes=notes,owned_runtime_cleaned=True,resident_display_retained=True,storage_binding=b))
(out/'PROGRESS.md').write_text('''# 当前进度（继续工作，未暂停）

2 倍仿真速度已通过原几何/停止检查、168 项定向回归、7 项新资格与实际跟踪。生产源码保持原样。

R1201 完整入口已完成补视、三帧再感知资格、CUDA 再推理、重规划及 95.72 秒预抓取主运动。共 100,974 次物理步进，物理进程实际耗时 676.60 秒；下降未执行，闭合未通过，抬升未测试。

首个剩余故障：下降 ARM 时硬件接口已成功，驱动端被 REFERENCE_ARM_INVALID 拒绝。实际原始消息表明，同值 100 ms keepalive 在驱动 QUERY 与 ARM 之间提交；实际 SDK 订阅尚未收到新时戳，故原 pending_complete 为 false。不是轨迹容差旧故障，也不是本次窗口超时。

下一步固定此交接顺序做最小隔离修复及反例验证，再启动新完整任务。当前本轮物理和数据会话均已封口关闭；Windows 常驻查看器保留。此保存不表示用户暂停。
''',encoding='utf-8')
s.validate(out,expected=b);Path('/tmp/simulation_current_checkpoint_path').write_text(str(out)+'\n');print(str(out))
