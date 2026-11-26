"""Load the isolated candidate and use inert planning interfaces exclusively."""
import os
from pathlib import Path
import sys

import pytest

here = Path(__file__).resolve().parent
root = here.parents[2] / '.worktrees/protocol-v3-upgrade'
suite = root / 'src/alicia_flexible_grasp_supervisor/tests'
sys.path.insert(0, str(suite))
import alicia_flexible_grasp.robot as robot
robot.__path__.insert(0, str(here / 'candidate'))
from alicia_flexible_grasp.robot import moveit_planner, observation_reach
assert Path(moveit_planner.__file__).parent == here / 'candidate'
assert Path(observation_reach.__file__).parent == here / 'candidate'
assert os.environ.get('ROS_MASTER_URI') == 'http://127.0.0.1:1'
sys.exit(pytest.main(['-q', '-p', 'no:cacheprovider', str(here / 'test_candidate.py'),
    str(suite / 'test_observation_branch_hint.py'),
    str(suite / 'test_gen20_observation_planning_error.py')]))
