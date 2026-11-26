from copy import deepcopy
from unittest.mock import patch

import pytest
import rosbag
from alicia_flexible_grasp.grasp.contact_evidence import decode_contact_evidence
from alicia_flexible_grasp.vision import regular_box_inference as box


@pytest.fixture(scope="module")
def plan():
    path = '/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261122T110358.776695Z_67e153d0d6644734a7a31efdb0045f3c/keyframes.bag'
    with rosbag.Bag(path) as bag:
        return next(m for _, m, _ in bag.read_messages(['/grasp_6d/plan_enriched'])
                    if m.plan_id == 'ee46f6364de86418dfb20635')


def test_full_json_required_and_failure_does_not_replace_validated_bytes(plan):
    model = decode_contact_evidence(plan)['box_model_evidence']
    changed = deepcopy(model)
    changed['center_base'][0] += .01  # Deliberately retain the original claimed digest.
    with box.box_model_validation_scope():
        first = box.validate_box_model_evidence(model)
        first['source']['stamp_ns'] = 0
        with pytest.raises(ValueError, match='digest differs'):
            box.validate_box_model_evidence(changed)
        assert box.validate_box_model_evidence(model) == model


def test_new_check_revalidates_after_exception(plan):
    model = decode_contact_evidence(plan)['box_model_evidence']
    with patch.object(box, 'validate_cuboid_rgb_interval', wraps=box.validate_cuboid_rgb_interval) as verify:
        with pytest.raises(RuntimeError):
            with box.box_model_validation_scope():
                box.validate_box_model_evidence(model)
                box.validate_box_model_evidence(model)
                assert verify.call_count == 1
                raise RuntimeError('injected failure')
        with box.box_model_validation_scope():
            box.validate_box_model_evidence(model)
        box.validate_box_model_evidence(model)
        assert verify.call_count == 3


def test_warm_model_still_rejects_plan_source_change(plan):
    with box.box_model_validation_scope():
        decode_contact_evidence(plan, required=True)
        changed = deepcopy(plan)
        changed.target_track_id += '-other'
        with pytest.raises(ValueError, match='source does not match'):
            decode_contact_evidence(changed, required=True)
