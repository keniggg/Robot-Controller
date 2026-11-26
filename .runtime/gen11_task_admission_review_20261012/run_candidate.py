"""Offline candidate package/remote import; no ROS master access."""
from pathlib import Path
import sys, importlib.util, os, json, hashlib, time
import alicia_grasp_modes, pytest

stage=Path('.runtime/gen11_contact_compute_admission_20261012').resolve()
alicia_grasp_modes.__path__.insert(0,str(stage/'src/alicia_grasp_modes/src/alicia_grasp_modes'))
import test_remote_modes
spec=importlib.util.spec_from_file_location('gen11_candidate_remote',stage/'src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
test_remote_modes.module=module
sources=[stage/'src/alicia_grasp_modes/src/alicia_grasp_modes'/n for n in (
    'station_contact_admission.py','station_compute_wait_task.py','station_compute_wait_remote.py','contact_station_remote.py')]
sources.append(stage/'src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py')
def hashes():return {str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
before=hashes();started=time.monotonic()
code=pytest.main(['-q','-p','no:cacheprovider',str(Path(__file__).with_name('test_gen11_contact_compute_admission_independent.py'))]+sys.argv[1:])
after=hashes()
if os.environ.get('GEN11_REVIEW_OUTPUT'):
    from test_task_modes import module as task_module
    result=dict(passed=code==0 and before==after,exit_code=int(code),elapsed_sec=time.monotonic()-started,
        candidate_sources_before=before,candidate_sources_after=after,
        task_mro=[dict(name=c.__name__,module=c.__module__,source=getattr(sys.modules.get(c.__module__),'__file__',None)) for c in task_module.ModeAwareGraspTaskNode.__mro__],
        remote_source=module.__file__,ros_master_uri=os.environ['ROS_MASTER_URI'],
        limitations=['Protocol only; physical submission is a sentinel; no hardware, ROS IO or temperature access.',
          'Full GEN11 geometry/report translated to synthetic actual RGBD producer scene. Report geometric input is a fixture; actual finalizer/atomic commit and all original task/context/ACK gates execute.',
          'Initial session and qualified state seeded; actual executing/requalification three-frame measurement handshake runs before contact phase. No new collision/path calculation or physical outcome demonstrated.'])
    Path(os.environ['GEN11_REVIEW_OUTPUT']).write_text(json.dumps(result,indent=2)+'\n')
raise SystemExit(code if before==after else 3)
