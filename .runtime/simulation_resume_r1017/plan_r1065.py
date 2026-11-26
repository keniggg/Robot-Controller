import sys,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'baseline_harness_plan_r1065';s,b=_storage(o,'ssd');o.mkdir()
write_new(o/'criteria.json',dict(created_utc_ns=time.time_ns(),previous=reference(C/'contact_baseline_checks_r1064/results.json'),
 fixes=['bind exact recorded-replay executable path and SHA in canonical source manifest; keep import audit fully enabled','test-only match accepts original upper-case NOT_STATIONARY and lower-case stationary; nonzero derivatives must still raise the original exception'],
 runtime_code_changed=False,rerun_groups=[0,1],reuse_unchanged_passed_groups=[2,3],physical_steps=0,storage_binding=b))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b)
