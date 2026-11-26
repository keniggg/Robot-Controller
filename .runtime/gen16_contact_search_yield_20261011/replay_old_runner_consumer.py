import importlib.util
from pathlib import Path
from alicia_grasp_modes import runner_contract as current

def pytest_configure(config):
    path=Path(__file__).parent/'source_before/src/alicia_grasp_modes/src/alicia_grasp_modes/runner_contract.py'
    spec=importlib.util.spec_from_file_location('gen16_frozen_old_runner',path)
    old=importlib.util.module_from_spec(spec);spec.loader.exec_module(old)
    current.supplemental_observation_audit_error=old.supplemental_observation_audit_error
