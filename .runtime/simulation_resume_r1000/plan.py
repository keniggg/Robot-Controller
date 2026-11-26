import json,sys,time,shutil
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_wire import atom
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
out=C/'resume_r1000';storage,binding=_storage(out,'ssd');out.mkdir()
old=C/'checkpoint/PAUSED.json';raw=old.read_bytes();assert json.loads(raw)['user_paused'];(out/'previous_pause.json').write_bytes(raw)
write_new(out/'authorization.json',dict(user_request='恢复继续',at_utc_ns=time.time_ns(),prior_pause=reference(C/'pause_r999/receipt.json'),method='control variables; process correctness first and real-time performance separately',new_user_deadline=None))
write_new(out/'criteria.json',dict(authorization=reference(out/'authorization.json'),factor='only Ubuntu /session HTTP response closes its discovery connection explicitly before the existing Windows OpenGL initialization',hypothesis='a cold OpenGL probe can outlast the server five-second idle connection timeout and the unchanged Windows client can reuse that closed socket',historical_cause_confirmed=False,user_report=dict(worker_pid=23520,session='render-cde43da94b094467a8c19e4ec90f2e5b',failure='RemoteDisconnected: Remote end closed connection without response',frames=0),baseline=reference(C/'source_manifest_r988.json'),maximum_local_http_contrasts=2,maximum_fresh_runtime_activations=1,maximum_complete_task_entries=1,unchanged=['four reviewed Windows executable files','physical model and every-step checks','task input scene and fault seed','three-second graph pipe watchdog','application source-time numerical limits','frame capture and delivery deadlines'],stop_on_first_failure=True,automatic_retry=False,hardware_connected=False,lift_tested=False,resources=resources(),storage_binding=binding))
(out/'render_broker_before.py').write_bytes((W/'simulation_validation/render_broker.py').read_bytes())
atom(old,dict(user_paused=False,explicit_resume=reference(out/'authorization.json'),previous_pause=reference(out/'previous_pause.json'),new_user_deadline=None))
Path('/tmp/simulation_current_campaign_path').write_text(str(C)+'\n')
print('R1000 resumed and one-factor transport correction plan saved')
