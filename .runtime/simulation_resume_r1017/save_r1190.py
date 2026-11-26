import json,sys,time,shutil
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());o=C/'checkpoint_r1190';s,b=_storage(o,'ssd');o.mkdir();reports={}
for n in ['r1177_observation_failure.md','r1177_finalization.md','r1177_affinity_observation.md','r1177_affinity_observation_data.json','r1187_chain.md','ipc_acceleration_followup_r1171.md']:
 p=Path('/tmp')/n
 if p.exists():shutil.copyfile(p,o/n);reports[n]=reference(o/n)
write_new(o/'PROGRESS.json',dict(at_utc_ns=time.time_ns(),user_paused=False,new_deadline=None,status='fulltask passed supplemental view/reperception/replan; original stopping envelope rejects4x pregrasp before command',simulation_phase_success=False,lift_tested=False,hardware_connected=False,production_modified=False,source_manifest=reference(C/'source_manifest_r1170.json'),tracking_4x_component=reference(C/'main_motion_speed_r1171/results.json'),first_accelerated_task=reference(C/'runtime_review_r1178/results.json'),same_frame_depth_causal_component=reference(C/'paired_depth_r1180b/results.json'),fault_window=reference(C/'transient_depth_speed_plan_r1181/criteria.json'),second_accelerated_task=reference(C/'runtime_review_r1188/results.json'),next_bounded_diagnostic=reference(C/'speed_clearance_plan_r1190/criteria.json'),reports=reports,storage_binding=b))
(o/'PROGRESS.md').write_text('4倍主运动同路径SDK+MuJoCo组件已通过：191.445→47.958仿真秒，真实29981步；不等于完整任务可用。\n\nR1177三段补视运动成功，50.622–56.622秒测量窗口内34新源全部被RGB深度支持原门限拒绝；850帧都在900帧缺测窗口内。原始/受扰同一846帧对照复现：面积比6.27拒绝，恢复原深度2.19通过该深度阶段（后续appearance/三帧未在此组件评价）。\n\nR1187仅将人工缺测窗口900→450。补视目标与R1156相同；到位、三帧确认、身份关联及GPU再感知（5候选）成功。原预抓取/接近/抓取候选路径检查通过，但下发前更严格的跟踪/停止误差盒检查拒绝：4倍速度导致统一误差界0.060855rad，终点名义桌面净空35.625mm，误差盒找到-1.006mm反例；尚未下发预抓取，无下降/闭合/抬升。\n\n本轮44957步、89.914仿真秒、505.723物理墙钟秒；两次传感封口都完成，数据会话已按所有权关闭，显示常驻保留。抗掉电持久化证明范围限render spool，不将其当全实验不可变快照。\n\n下一步按预声明的原/.04/.08三点做原停止净空函数反事实，不放宽几何门限；判断2倍是否可行，必要时研究原统一stop reserve的保守性。用户未暂停，无新定时截止。\n',encoding='utf-8');s.validate(o,expected=b);print(str(o))
