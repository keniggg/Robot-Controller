"""Run isolated start_cb tests and existing post-move cases on the candidate."""
import importlib.util
from pathlib import Path
import sys


def deny_network(event, *_):
    if event in ('socket.connect', 'socket.bind', 'socket.getaddrinfo', 'socket.sendto'):
        raise RuntimeError('network access prohibited in isolated tests: ' + event)


sys.addaudithook(deny_network)
import pytest

stage = Path(__file__).resolve().parent
root = stage.parents[1]
tests = root / '.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/tests'
sys.path.insert(0, str(tests))
sys.path.insert(0, str(stage))

# The existing settle tests get their module from the sequence test fixture.
# Keep all those fixtures and cases byte-identical and bind the isolated copy.
import test_grasp_task_sequence
from test_start_stationarity import task

test_grasp_task_sequence.grasp_task_node = task
raise SystemExit(pytest.main([
    '-p', 'no:cacheprovider', '-vv', str(stage / 'test_start_stationarity.py'),
    str(tests / 'test_motion_settle.py'), '--junitxml=' + str(stage / 'junit.xml'),
]))
