"""Run the two existing unqualified-graph checks without a selected candidate."""
import os
from pathlib import Path

import pytest

from simulation_validation import production_candidate_loader


assert not production_candidate_loader.selected()
out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
raise SystemExit(pytest.main(['-q','-p','no:cacheprovider','--disable-warnings',
    '--basetemp',str(out/'pytest_tmp'),'--junitxml',str(out/'junit.xml'),
    'simulation_validation/test_quiesce_idle_drain_wiring.py::test_graph_rejects_unqualified_before_ros_or_model_start',
    'simulation_validation/test_arm_write_barrier_wiring.py::test_graph_rejects_unqualified_candidate_before_ros_or_model_start']))
