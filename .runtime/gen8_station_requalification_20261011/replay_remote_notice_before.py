"""Run one identical status-first regression with the frozen pre-notice callback."""
import ast
from pathlib import Path
import pytest
from alicia_grasp_modes import station_compute_wait_remote as impl

old = Path(__file__).resolve().parent / 'source_before/remote_notice/station_compute_wait_remote.py'
tree = ast.parse(old.read_text(), filename=str(old))
cls = next(node for node in tree.body if isinstance(node, ast.ClassDef)
           and node.name == 'StationComputeWaitRemoteMixin')
method = next(node for node in cls.body if isinstance(node, ast.FunctionDef)
              and node.name == '_station_compute_status_cb')
namespace = dict(vars(impl))
exec(compile(ast.Module(body=[method], type_ignores=[]), str(old), 'exec'), namespace)
impl.StationComputeWaitRemoteMixin._station_compute_status_cb = namespace['_station_compute_status_cb']
raise SystemExit(pytest.main(['-q', '-p', 'no:cacheprovider',
    'src/alicia_grasp_modes/tests/test_station_requalification_notice_remote.py::test_typed_status_first_revokes_old_ticket_without_ack_or_local_drift_authority']))
