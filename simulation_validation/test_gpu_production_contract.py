"""Original request producer with constructed pixels; no CUDA or physics claim."""
import json
from types import SimpleNamespace

import numpy as np
import pytest

from simulation_validation.gpu_wire import validate_payload
from simulation_validation.replay import original_module


@pytest.mark.parametrize('candidate_limit', [12, 300])
def test_original_node_request_crosses_data_contract_without_rewriting(candidate_limit):
    from alicia_flexible_grasp.vision.remote_grasp6d_client import RemoteGrasp6DClient
    module = original_module('_gpu_contract_original_remote',
        'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py')
    client = RemoteGrasp6DClient('http://127.0.0.1:1', timeout_sec=60.)
    observed = {}

    class CapturedAfterValidation(Exception):
        pass

    def capture(path, raw):
        assert path == '/predict'
        observed['raw'] = raw
        observed['payload'] = validate_payload(raw)
        raise CapturedAfterValidation()

    client._request_bytes = capture
    node = SimpleNamespace(client=client, candidate_width_tolerance_m=0.)
    stamp = 1794117697.4434817
    ticket = SimpleNamespace(request_id=1, snapshot_stamp_sec=stamp)
    packet = SimpleNamespace(color_bgr=np.zeros((3, 4, 3), dtype=np.uint8),
                             depth_raw=np.ones((3, 4), dtype=np.uint16))
    camera = SimpleNamespace(width=4, height=3, fx=3., fy=3., cx=2., cy=1., depth_scale=.001)
    with pytest.raises(CapturedAfterValidation):
        module.RemoteGrasp6DNode._predict_remote(node, ticket, packet, camera,
                                                 'camera_link', max_candidates=candidate_limit)
    payload = observed['payload']
    assert payload == json.loads(observed['raw'])
    # Zero is the original SERVER prefilter sentinel, not robot jaw capacity.
    assert payload['max_gripper_width_m'] == 0.
    assert payload['max_candidates'] == candidate_limit
    assert payload['snapshot_stamp_sec'] == payload['stamp_sec'] == stamp
    assert payload['candidate_width_tolerance_m'] == 0.
