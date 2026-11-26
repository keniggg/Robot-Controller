import hashlib
from pathlib import Path
import runpy
import sys
import alicia_grasp_modes.station_compute_wait_producer as checked_module
expected = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_wait_producer.py')
assert Path(checked_module.__file__).resolve() == expected
digest = hashlib.sha256(expected.read_bytes()).hexdigest()
assert digest == '8ad7c0d7fc01bd1893a4a8aa94c5a39f211399a4e02d384cb5e4bef1607c78bf'
assert all(hasattr(checked_module.StationComputeWaitProducerMixin, method) for method in (
    '_station_compute_scope_locked', '_station_compute_reference_lifetime_locked'))
print('HANDOFF_MODULE_LOADED', digest, expected, flush=True)
sys.argv[:] = sys.argv[1:]
runpy.run_path(sys.argv[0], run_name='__main__')
