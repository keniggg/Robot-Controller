import json,sys,time,shutil
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());out=C/'checkpoint_r1172';s,b=_storage(out,'ssd');out.mkdir()
refs={}
for name,relative in [('logic_checks','logic_speed_checks_r1165/results.json'),('worker_checks','main_motion_checks_r1167b/results.json'),('fresh_qualification','simulation_speed_requalification_r1166/results.json'),('tracking_component','main_motion_speed_r1171/results.json'),('speed_parameters','simulation_speed_parameters_r1165/derived_parameters.json'),('source_manifest','source_manifest_r1170.json')]:refs[name]=reference(C/relative)
reports={}
for n in ['r1156_motion_duration.md','r1156_arm_binding_contract.md','r1156_arm_binding_producer.md','speed_component_options_r1164.md','ipc_acceleration_followup_r1171.md']:
 p=Path('/tmp')/n
 if p.exists():shutil.copyfile(p,out/n);reports[n]=reference(out/n)
d=dict(schema=1,at_utc_ns=time.time_ns(),user_paused=False,new_deadline=None,status='accelerated main-path physical+SDK component passed; full-task integration pending',simulation_phase_passed=False,lift_tested=False,production_modified=False,hardware_connected=False,source=refs,reports=reports,storage_binding=b)
write_new(out/'PROGRESS.json',d)
(out/'PROGRESS.md').write_text('用户明确允许仿真提高限速，优先完整补视逻辑与交接，暂不追求轨迹最优。独立仿真主运动将scaling0.2→0.8、Joint3/4/6上限0.02→0.08rad/s，其余参数不变。\n\n523项逻辑/时钟/参数检查通过；主运动组件及worker针对检查202项通过（与前组有交叉，不相加作唯一总数）。新来源绑定的4物理+3协议共7例资格通过，31例旧模型仅作历史参考。\n\n同一路径实际重定时191.445→47.958秒，真实MuJoCo+SDK组件通过：29981步，59.962仿真秒，物理阶段48.293真实秒，最大关节误差0.014734rad，终点停止通过。独立组件去掉了感知与渲染，因此不能直接用其墙钟速度比冒充完整任务提速比。\n\n下降接口0.12rad发送配置与原接收器<=0.09rad的不一致已由69项原typed/native测试复现；独立候选取两方容差交集，未改生产。传感封口先取时钟后读进展的竞态修正已通过定向检查。\n\n下一步：一轮新CUDA/R4会话，采用新速度资格和容差候选完成补视至闭合。尚未运行新完整任务，不记补视闭合成功。无抬升、无真机、无自动重试。\n',encoding='utf-8');s.validate(out,expected=b);print(str(out))
