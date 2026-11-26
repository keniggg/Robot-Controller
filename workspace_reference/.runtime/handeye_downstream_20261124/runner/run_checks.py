"""Run the independent candidate and existing ModeAwareGraspRunner contracts offline."""
import importlib.util
from pathlib import Path
import socket
import sys

import pytest

def prohibited(*args, **kwargs):
    raise AssertionError('offline runner tests cannot open network connections')

socket.socket.connect=prohibited
socket.socket.connect_ex=prohibited
here=Path(__file__).resolve().parent
tests=here.parents[2]/'.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/tests'
sys.path.insert(0,str(tests))
import test_mode_runner
spec=importlib.util.spec_from_file_location('candidate_runner',here/'mode_aware_grasp_runner.py')
candidate=importlib.util.module_from_spec(spec)
spec.loader.exec_module(candidate)
test_mode_runner.module=candidate
targets=[here/'test_wait_report.py',tests/'test_mode_runner.py',tests/'test_runner_observe_return.py',
         tests/'test_runner_expected_selection.py',tests/'test_runner_promotion_rebinding.py',tests/'test_runner_target_loss.py']
raise SystemExit(pytest.main(['-q','-p','no:cacheprovider']+[str(p) for p in targets]))
