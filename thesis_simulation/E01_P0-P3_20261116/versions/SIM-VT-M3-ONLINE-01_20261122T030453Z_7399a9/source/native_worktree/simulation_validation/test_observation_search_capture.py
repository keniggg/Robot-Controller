import json
from types import MappingProxyType, SimpleNamespace

import numpy as np
import pytest

from simulation_validation import observation_search_capture as capture


MODEL = '''<robot name="test"><link name="base_link"/><link name="tool0"/>
<joint name="j" type="revolute"><parent link="base_link"/><child link="tool0"/>
<origin xyz=".1 .2 .3" rpy=".2 .3 .4"/><axis xyz="0 1 0"/>
<limit lower="-1" upper="2" effort="1" velocity="1"/></joint></robot>'''


def arguments():
    from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
    from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
    points = np.arange(30, dtype=np.float64).reshape(10, 3)
    points.setflags(write=False)
    return dict(fk=SerialUrdfFk(MODEL, ['j']),
        gripper=GripperGeometry(.05, .002, np.array([.0434, .0286, .0600]),
                                np.array([.1175, .1550, .0774]), .003),
        source=dict(points_base=points, binding=dict(snapshot_stamp_ns=1794207584092586605)),
        current_joint_positions=(.1,), gaps=[dict(missing_side_signs=[1])],
        max_seconds=5., depth_uncertainty_m=.003)


def original(**kwargs):
    return ((), dict(status='budget_exhausted', candidate_count=0))


def test_exact_array_types_bytes_mutability_and_structure_roundtrip(tmp_path):
    a = np.arange(24, dtype='>f8').reshape(4, 6)[:, ::2]
    a.setflags(write=False)
    values = dict(array=a, scalar=np.int64(1794207584092586605),
                  sequences=([True, None, float('inf')], (False, -0.0)))
    restored = capture.decode(capture.encode(values, tmp_path))
    assert restored['array'].dtype == a.dtype
    assert restored['array'].tobytes() == a.tobytes()
    assert not restored['array'].flags.writeable
    assert isinstance(restored['scalar'], np.int64) and restored['scalar'] == values['scalar']
    assert isinstance(restored['sequences'], tuple)
    assert isinstance(restored['sequences'][0], list)
    assert restored['sequences'] == values['sequences']


def test_corrupt_array_cannot_be_replayed(tmp_path):
    encoded = capture.encode(np.arange(4), tmp_path)
    path = tmp_path/encoded['file']['path'].split('/')[-1]
    path.write_bytes(path.read_bytes()+b'changed')
    with pytest.raises(ValueError, match='source bytes changed'):
        capture.decode(encoded)


def test_object_array_not_pickled(tmp_path):
    with pytest.raises(ValueError, match='object arrays'):
        capture.encode(np.array([object()]), tmp_path)
    assert not list(tmp_path.iterdir())


def test_frozen_robot_cad_and_arguments_reconstruct_exactly(tmp_path):
    args = arguments()
    capture.write_capture(tmp_path, args, original(), None, robot_description=MODEL, function=original)
    restored, record = capture.restore_arguments(tmp_path/'record.json')
    assert restored['source']['binding'] == args['source']['binding']
    assert np.array_equal(restored['source']['points_base'], args['source']['points_base'])
    assert not restored['source']['points_base'].flags.writeable
    assert np.array_equal(restored['fk']([.5]), args['fk']([.5]))
    assert restored['gripper'].max_inner_gap_m == args['gripper'].max_inner_gap_m
    assert restored['gaps'] == args['gaps']
    assert restored['max_seconds'] == 5.
    assert record['execution_authority'] is False
    assert capture.decode(record['result']) == original()


def test_actual_readonly_source_and_nested_gap_mappings_remain_readonly(tmp_path):
    args = arguments()
    args['source'] = MappingProxyType(dict(args['source'],
        binding=MappingProxyType(args['source']['binding'])))
    args['gaps'] = (MappingProxyType(args['gaps'][0]),)
    capture.write_capture(tmp_path, args, original(), None, robot_description=MODEL, function=original)
    restored, record = capture.restore_arguments(tmp_path/'record.json')
    assert type(restored['source']) is MappingProxyType
    assert type(restored['source']['binding']) is MappingProxyType
    assert type(restored['gaps']) is tuple and type(restored['gaps'][0]) is MappingProxyType
    assert np.array_equal(restored['source']['points_base'], args['source']['points_base'])
    with pytest.raises(TypeError):
        restored['source']['binding']['snapshot_stamp_ns'] = 0
    assert args['source']['binding']['snapshot_stamp_ns'] == 1794207584092586605


@pytest.mark.parametrize('change', ['model', 'chain', 'authority', 'inputs'])
def test_changed_model_or_record_cannot_become_replay(change, tmp_path):
    capture.write_capture(tmp_path, arguments(), original(), None,
                          robot_description=MODEL, function=original)
    path = tmp_path/'record.json'
    record = json.loads(path.read_bytes())
    if change == 'model':
        (tmp_path/'robot_description.urdf').write_text(MODEL.replace('.1 .2 .3', '.2 .2 .3'))
    elif change == 'chain':
        record['fk']['names'] = ['missing']
    elif change == 'authority':
        record['execution_authority'] = True
    else:
        record['inputs_modified'] = True
    path.write_text(json.dumps(record))
    with pytest.raises(ValueError):
        capture.restore_arguments(path)


def test_bound_never_skips_or_changes_original_call(tmp_path):
    args = arguments()
    token = ((), dict(ok=False))
    calls = []
    def invoke(**received):
        assert received['source'] is args['source']
        assert received['fk'] is args['fk']
        calls.append(received)
        return token
    module = SimpleNamespace(generate_reachable_observation_views=invoke)
    observer = capture.ObservationSearchCapture(tmp_path/'captures', MODEL, module=module)
    for _ in range(3):
        assert module.generate_reachable_observation_views(**args) is token
    observer.close()
    assert module.generate_reachable_observation_views is invoke
    assert len(calls) == 3 and len(list((tmp_path/'captures').glob('call_*'))) == 2
    assert all('record' in r for r in observer.rows)


def test_original_exception_identity_survives_capture_error(tmp_path, monkeypatch):
    error = ValueError('original rejection')
    def rejected(**kwargs):
        raise error
    def failed_write(*args, **kwargs):
        raise OSError('diagnostic disk failure')
    monkeypatch.setattr(capture, 'write_new', failed_write)
    module = SimpleNamespace(generate_reachable_observation_views=rejected)
    observer = capture.ObservationSearchCapture(tmp_path/'captures', MODEL, module=module)
    with pytest.raises(ValueError) as caught:
        module.generate_reachable_observation_views(**arguments())
    assert caught.value is error
    assert observer.rows[0]['capture_error'] and observer.rows[0]['receipt_error']


def test_capture_follows_original_calculation(tmp_path, monkeypatch):
    order = []
    def search(**kwargs):
        order.append('original')
        return False
    def save(*args, **kwargs):
        order.append('capture')
        return dict(path='test', sha256='test')
    monkeypatch.setattr(capture, 'write_capture', save)
    module = SimpleNamespace(generate_reachable_observation_views=search)
    observer = capture.ObservationSearchCapture(tmp_path/'captures', MODEL, module=module)
    assert module.generate_reachable_observation_views(**arguments()) is False
    assert order == ['original', 'capture']
    observer.close()
