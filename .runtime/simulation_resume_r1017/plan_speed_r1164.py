import sys,json,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());o=C/'simulation_speed_plan_r1164';s,b=_storage(o,'ssd');o.mkdir()
a=dict(schema=1,at_utc_ns=time.time_ns(),user_instruction='在仿真环境中可以提高速度上限，虽然真机代码中规定了限速，但是仿真环境中可以提高，我们要先验证各环节的逻辑和交接以及算法的优劣，能否完成补充视角抓取',priority='优化时间提升速度；暂不花大量时间追求初始到补视及补视到预抓取的路径最优',scope='independent simulation only; no production source/configuration or hardware deployment',pause_revoked=True,new_pause_deadline=None)
write_new(o/'authorization.json',a)
changes=[dict(path='/robot/strict_execution_velocity_scaling',before=.2,after=.8)]+[dict(path='/robot/strict_execution_joint_velocity_limits_rad_s.'+n,before=.02,after=.08) for n in ['Joint3','Joint4','Joint6']]
write_new(o/'criteria.json',dict(schema=1,authorization=reference(o/'authorization.json'),baseline_parameters=reference(C/'measured_contact_policy_r370/derived_parameters.json'),policy='arm_main_speed_4x_v1',changes=changes,simulation_parameter_derivative_only=True,retained=['native joint limits and acceleration limits','main other-joint global0.08rad/s cap','observation timing/profile','gripper speed and50mm aperture','mass inertia friction CAD timestep2ms','every-step checks realfeedback command ownership andsourceclock','support/clearance/contact/closure predicates'],no_uniform_all_stage_4x_claim=True,nominal_long_main_trajectory_old_duration_sec=191.445085375,new_duration_sec=None,physical_tracking_component_required_before_fulltask=True,qualification=dict(new_parameter_and_validator_binding=True,fresh_physical_and_protocol_cases=7,prior_model_control_cases=31,reuse_only_if_dependencies_unchanged=True,new_speed_not_qualified_by_old_cases=True),speed_candidate_variants=1,maximum_complete_task_entries=0,automatic_tuning=False,automatic_retry=False,hardware_connected=False,lift_tested=False,storage_binding=b))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(str(o))
