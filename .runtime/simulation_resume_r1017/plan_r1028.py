import sys,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import write_new,reference
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'scene_connection_plan_r1028';s,b=_storage(o,'ssd');o.mkdir()
write_new(o/'criteria.json',dict(at_utc_ns=time.time_ns(),prior_startup=reference(C/'startup_interruption_review_r1025/results.json'),historical_root_cause_confirmed=False,independent_source_observation='Windows fetches scene archive then initializes two native renderers on that same HTTP keepalive connection; server five-second idle timeout can precede first result POST',factor='only /scene setup response explicitly closes its idle connection, as /session already does; no active-frame resubmission or timeout change',maximum_constructed_http_cases=4,maximum_history_render_activations=1,maximum_history_frames=2,maximum_physical_tasks=0,windows_files_changed=False,model_thresholds_clocks_changed=False,original_source_timestamps_preserved=True,automatic_retry=False,storage_binding=b))
for n in ['render_broker.py','test_render_discovery_connection.py']:(o/(n+'.before')).write_bytes((W/'simulation_validation'/n).read_bytes())
print('R1028 independent cold-scene connection contrast frozen')
