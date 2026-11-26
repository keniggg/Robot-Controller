"""Constructed payload/storage contracts; no physics or grasp result."""
import importlib.util
import os
from pathlib import Path

import pytest

from simulation_validation.diagnostic_store import IsolatedDiagnosticStore
from alicia_flexible_grasp.robot.contact_replay_receipt import ReplayStorageUnavailable


def test_original_diagnostic_encoding_roundtrips_in_verified_isolated_bind():
    source=Path(__file__).resolve().parents[1]/'src/alicia_flexible_grasp_supervisor/tests/test_gen38_contact_replay_receipt.py'
    spec=importlib.util.spec_from_file_location('_sim_diagnostic_fixture',source)
    fixture=importlib.util.module_from_spec(spec);spec.loader.exec_module(fixture)
    payload=fixture.payload()
    store=IsolatedDiagnosticStore(Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])/'mock_receipts')
    receipt=store.put(payload)
    assert store.get(receipt)==payload
    assert receipt['execution_authorized'] is False and receipt['diagnostic_only'] is True
    assert store.put(payload)==receipt


def test_output_escape_and_changed_binding_are_rejected():
    with pytest.raises(ReplayStorageUnavailable):IsolatedDiagnosticStore('/tmp/outside_diagnostic')
    store=IsolatedDiagnosticStore(Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])/'mock_bound_receipts')
    store.binding['inode']+=1
    with pytest.raises(ReplayStorageUnavailable,match='binding changed'):store._ready()
