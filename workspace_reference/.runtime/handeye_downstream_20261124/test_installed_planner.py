"""Re-run the frozen reach regressions using the installed Gen36 Python path."""
import os
from pathlib import Path
import sys

import pytest

here = Path(__file__).resolve().parent
workspace = here.parents[1] / '.worktrees/protocol-v3-upgrade'
pkg = workspace / 'src/alicia_flexible_grasp_supervisor'
suite = pkg / 'tests'
sys.path.insert(0,str(suite))
from alicia_flexible_grasp.robot import moveit_planner, observation_reach

assert os.environ['ROS_MASTER_URI'] == 'http://127.0.0.1:1'
for module in (moveit_planner, observation_reach):
    source = Path(module.__file__).resolve()
    assert source.parent == pkg / 'src/alicia_flexible_grasp/robot', source
    print(source,flush=True)

sys.exit(pytest.main(['-q','-p','no:cacheprovider',str(here/'reach/test_candidate.py'),
                      str(suite/'test_observation_branch_hint.py'),
                      str(suite/'test_gen20_observation_planning_error.py')]))
