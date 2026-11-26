import sys,time,json
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'graph_wait_contract_r1107';s,b=_storage(o,'ssd');o.mkdir()
for n in ['r1101_graph_pipe_analysis.md','r1101_graph_pipe_timing.json']:(o/n).write_bytes((Path('/tmp')/n).read_bytes())
write_new(o/'criteria.json',dict(created_utc_ns=time.time_ns(),parent_plan=reference(C/'graph_ipc_budget_plan_r1106/criteria.json'),discovered_coupling='a_physics_run fixed5sec no-physical-progress watchdog would preempt a selected30sec synchronous IPC wait; old worker also lacks stop/outer recheck after late next_command or commit_written',
 factor='one explicit qualified physics-clock adapter wait contract: selected step IPC budget, supervisor margin and post-RPC boundary recheck',
 default_ipc_sec=3.,default_no_progress_sec=5.,selected_ipc_sec=30.,selected_no_progress_sec=32.,
 no_progress_formula='max(5, selected_ipc_sec+2); two seconds supervision margin over the bounded RPC wait',
 only_qualified_direct_graph_physics_clock=True,default_flags_and_normal_run_behavior_preserved=True,
 no_fabricated_progress_no_per_rpc_fsync=True,unknown_nonprogress_also_finitely_bounded_32sec_and_must_be_reported=True,
 post_rpc_checks=['after next_command before applying targets/ctrl: original run-bound stop-file and physical deadline','after commit_written before mj_step: original run-bound stop-file and physical deadline'],
 unchanged=['startup120sec','close15sec','outer1700sec','physical1640sec','sealing60sec','render first120/warm2/socket5','production source clock limits','response identity/sequence/error','physics/model/speed/controller and original per-step checks','Windows code and viewer'],
 maximum_complete_task_entries=1,automatic_retry=False,old_failure_retained=True,hardware=False,lift_tested=False,simulation_phase_success=False,
 reused_physical_closure_qualification=True,storage_binding=b))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(str(o))
