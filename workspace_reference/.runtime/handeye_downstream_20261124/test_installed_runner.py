"""Use the production runner for both repository and archived-audit replay tests."""
import os
from pathlib import Path
import socket
import sys

import pytest

def offline(*args, **kwargs):
    raise AssertionError('network disabled for offline regression')

socket.socket.connect = offline
socket.socket.connect_ex = offline
here = Path(__file__).resolve().parent
suite = here.parents[1] / '.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/tests'
sys.path.insert(0, str(suite))
import test_mode_runner

script = suite.parent / 'scripts/mode_aware_grasp_runner.py'
assert Path(test_mode_runner.module.__file__).resolve() == script
assert os.environ['ROS_MASTER_URI'] == 'http://127.0.0.1:1'
print('Production runner:', script, flush=True)

class BindProduction:
    def pytest_collection_modifyitems(self, items):
        for item in items:
            if Path(str(item.fspath)).name == 'test_wait_report.py':
                item.module.candidate = test_mode_runner.module

targets = [here / 'runner/test_wait_report.py'] + [
    suite / name for name in ('test_mode_runner.py','test_runner_observe_return.py',
        'test_runner_expected_selection.py','test_runner_promotion_rebinding.py','test_runner_target_loss.py')]
sys.exit(pytest.main(['-q','-p','no:cacheprovider',*map(str,targets)],plugins=[BindProduction()]))
