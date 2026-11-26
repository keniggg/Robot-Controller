"""Mock boundary contract only; not a physical twin result."""
import json
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from simulation_validation.twin_boundary import IsolatedTwinBoundary


def test_unavailable_twin_preserves_payload_and_never_returns_success(monkeypatch):
    from alicia_flexible_grasp.vision.mujoco_digital_twin_client import MujocoDigitalTwinClient
    import urllib.request
    original = MujocoDigitalTwinClient._request_json
    attempted = []
    def no_network(*a, **kw):
        attempted.append(True)
        raise AssertionError('must not reach HTTP')
    monkeypatch.setattr(urllib.request, 'urlopen', no_network)
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])/'mock_twin_boundary'
    rejections = []
    boundary = IsolatedTwinBoundary(output, SimpleNamespace(now_ns=123456), rejections)
    payload = dict(plan_id='mock_contract_only', snapshot_stamp_sec=1.25)
    try:
        client = MujocoDigitalTwinClient('http://172.23.132.97:8000', timeout_sec=20.)
        with pytest.raises(RuntimeError, match='ISOLATED_A_DYNAMIC_TWIN_GATE_UNIMPLEMENTED'):
            client.simulate_grasp(payload)
        assert json.loads((output/'request_001.json').read_text()) == payload
        assert len(rejections) == 1 and rejections[0]['success'] is None
        assert not rejections[0]['network_attempted']
        assert attempted == []
    finally:
        boundary.close()
    assert MujocoDigitalTwinClient._request_json is original
