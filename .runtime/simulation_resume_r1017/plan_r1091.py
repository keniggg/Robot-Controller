import sys,time,json
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'render_shutdown_plan_r1091';s,b=_storage(o,'ssd');o.mkdir()
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
p=C/'render_phase_history_r1085';prior=json.loads((p/'results.json').read_bytes());probe=json.loads((p/'experiments/probe/physics/history_trace_probe_results.json').read_bytes())
assert prior['transport_diagnostic_passed'] is False and prior['trace_status'] is None
assert probe['transport_probe_passed'] and probe['frames']==40 and probe['physical_steps']==0
value=json.loads((C/'render_phase_trace_plan_r1080/criteria.json').read_bytes())
value.update(created_utc_ns=time.time_ns(),purpose='one new zero-step 40-frame controlled comparison of owned render-server shutdown order; retain R1085 as transmission-component-pass/sealing-fail',previous=reference(p/'results.json'),previous_probe=reference(p/'experiments/probe/physics/history_trace_probe_results.json'),prior_termination=reference(p/'broker/launcher_result.json'),parent_plan=reference(C/'render_phase_trace_plan_r1080/criteria.json'),factor='host only: SIGTERM via pidfd to uniquely verified serve PID in this unit cgroup, wait <=8s for normal wrapper exit and both summaries; systemctl stop only as separately reported fallback',broker_trace_and_windows_sources_unchanged=True,frame_deadlines_protocol_state_model_source_stamps_unchanged=True,maximum_history_sessions=1,maximum_full_tasks=0,no_old_session_retry=True,automatic_retry=False,expected=dict(frames=40,broker_frames=40,trace_complete=True,broker_launcher_returncode=0,service_stopped=True,physical_steps=0),prior_result_not_rewritten=True,storage_binding=b)
write_new(o/'criteria.json',value);(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(str(o))
