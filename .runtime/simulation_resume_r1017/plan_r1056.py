import sys,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'mock_snapshot_plan_r1056';s,b=_storage(o,'ssd');o.mkdir()
write_new(o/'criteria.json',dict(created_utc_ns=time.time_ns(),previous=reference(C/'handoff_finalize_checks_r1055/results.json'),
 factor='test fixture only: compare deep copied explicit Mock namespace fields instead of invoking unavailable ROS serialization on SimpleNamespace',
 changed_file='simulation_validation/test_reference_write_barrier.py',
 assertions_preserved='every constructed before/after state field must stay equal; pending flag false remains false; actual ROS serialized wire behavior and runtime code unchanged',
 required_rerun_group=0,reuse_unchanged_groups=[1,2,3,4,5,6,7],physical_steps=0,storage_binding=b))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b)
