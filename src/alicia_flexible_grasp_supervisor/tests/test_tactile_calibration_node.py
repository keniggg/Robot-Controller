"""Exercise command ownership and failed unit readback without opening hardware."""
import importlib.util
from pathlib import Path
import sys
import pytest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src'))
spec = importlib.util.spec_from_file_location('calibration_worker_under_test', ROOT/'scripts/tactile_calibration_node.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def make_node():
    node = module.CalibrationNode.__new__(module.CalibrationNode)
    node.seen = set()
    node.capture = None
    node.last_result = {}
    node.addresses = {'left': 2, 'right': 1}
    node.modes = {'left': 1, 'right': 1}
    node.mode_transitions = {}
    node.errors = 0
    node.sdk = mock.Mock()
    node.sdk._addr_ref = [1]
    node.sdk.pressure.read_all.return_value.values = [0.0] * 60
    node.event = mock.Mock()
    node.mask_override = None
    node._closed = False
    return node


def test_unit_switch_is_single_owner_and_duplicate_command_is_not_repeated():
    node = make_node()
    node.sdk.config.get_pressure_value_type.return_value = 0
    req = dict(id='unit-1', action='mode', side='left', mode=0)
    node.command(req)
    node.command(req)
    node.sdk.config.set_pressure_value_type.assert_called_once_with(0)
    assert node.sdk._addr_ref == [2]
    assert node.modes == {'left': 0, 'right': 1}


def test_failed_unit_readback_cannot_be_labelled_mn():
    node = make_node()
    node.sdk.config.get_pressure_value_type.side_effect = RuntimeError('no reply')
    node.command(dict(id='unit-failed', action='mode', side='left', mode=0))
    assert node.modes['left'] is None
    assert not node.last_result['ok']
    node.command(dict(id='capture-unknown-mode', action='capture', role='baseline', side='left'))
    assert node.capture is None
    assert not node.last_result['ok']


def test_load_capture_requires_declared_fixture_and_confirmation():
    node = make_node()
    node.command(dict(id='load', action='capture', role='train', mass_g=20, side='left'))
    assert node.capture is None
    assert not node.last_result['ok']


def test_capture_is_forward_only_and_cannot_switch_unit_during_capture():
    node = make_node()
    node.command(dict(id='baseline', action='capture', role='baseline', side='right'))
    assert node.capture['frames'] == []
    node.command(dict(id='busy', action='mode', side='right', mode=0))
    node.sdk.config.set_pressure_value_type.assert_not_called()
    assert not node.last_result['ok']


def test_unit_comparison_command_records_side_and_does_not_write_sdk():
    node = make_node()
    node.evidence = mock.Mock()
    node.evidence.compare_units.return_value = dict(mean_abs_relative_error_if_n_pct=95,
                                                   mean_abs_relative_error_if_mn_pct=5)
    node.atomic = mock.Mock()
    node.command(dict(id='compare', action='compare_units', side='left'))
    node.evidence.compare_units.assert_called_once_with('left', 1)
    name, report = node.atomic.call_args.args
    assert name == 'unit_comparison_left.json' and report['address'] == 2
    assert node.last_result['ok']
    assert node.sdk.mock_calls == []


def switch_left(node, mode=0):
    node.sdk.config.get_pressure_value_type.return_value = mode
    with mock.patch.object(module.time, 'monotonic', return_value=10.0):
        node.command(dict(id='switch', action='mode', side='left', mode=mode))
    assert node.last_result['ok']


def test_buffered_frame_is_not_exposed_as_valid_new_unit_data():
    node = make_node()
    switch_left(node, 1)
    node.sdk.pressure.read_all.return_value.values = [849.0] + [0.0] * 59
    with mock.patch.object(module.time, 'monotonic', return_value=10.1):
        frame = node.read_side('left', 2)
    assert not frame['valid']
    assert frame['reason'] == 'mode_settling'
    assert 'values' not in frame and 'total' not in frame and 'unit' not in frame
    assert node.errors == 0


def test_capture_and_fit_wait_for_fresh_reads_even_after_settling_time():
    node = make_node()
    switch_left(node)
    with mock.patch.object(module.time, 'monotonic', return_value=12.0):
        node.command(dict(id='too-soon', action='capture', role='baseline', side='left'))
        assert node.capture is None and not node.last_result['ok']
        node.command(dict(id='fit-too-soon', action='fit', side='left'))
        assert not node.last_result['ok']
        assert not node.read_side('left', 2)['valid']
        assert not node.read_side('left', 2)['valid']
        fresh = node.read_side('left', 2)
        assert fresh['valid'] and fresh['unit'] == 'ADC' and fresh['total'] == 0.0
        node.command(dict(id='ready', action='capture', role='baseline', side='left'))
    assert node.capture['mode'] == 0 and node.capture['frames'] == []
    assert node.errors == 0 and 'left' not in node.mode_transitions


def test_many_fast_reads_do_not_shorten_mode_settling_interval():
    node = make_node()
    switch_left(node)
    for tick in (10.1, 10.2, 10.9):
        with mock.patch.object(module.time, 'monotonic', return_value=tick):
            assert not node.read_side('left', 2)['valid']
    with mock.patch.object(module.time, 'monotonic', return_value=11.1):
        assert node.read_side('left', 2)['valid']
    assert node.errors == 0


def test_mode_transition_does_not_block_other_sensor():
    node = make_node()
    switch_left(node)
    frame = node.read_side('right', 1)
    assert frame['valid'] and frame['unit'] == 'device_mN_unverified'
    node.command(dict(id='other-side', action='capture', role='baseline', side='right'))
    assert node.capture['side'] == 'right'
    assert 'left' in node.mode_transitions


def test_read_failure_does_not_count_as_draining_a_buffered_frame():
    node = make_node()
    switch_left(node)
    node.sdk.pressure.read_all.side_effect = IOError('timeout')
    assert not node.read_side('left', 2)['valid']
    assert node.errors == 1 and node.mode_transitions['left']['discarded_reads'] == 0
    node.sdk.pressure.read_all.side_effect = None
    with mock.patch.object(module.time, 'monotonic', return_value=12.0):
        assert not node.read_side('left', 2)['valid']
        assert not node.read_side('left', 2)['valid']
        assert node.read_side('left', 2)['valid']
    assert node.errors == 1


def test_failed_second_switch_invalidates_pending_type():
    node = make_node()
    switch_left(node)
    node.sdk.config.get_pressure_value_type.return_value = 0
    node.command(dict(id='failed-second-switch', action='mode', side='left', mode=1))
    assert not node.last_result['ok'] and node.modes['left'] is None
    assert 'left' not in node.mode_transitions
    assert not node.read_side('left', 2)['valid']


def prepare_close(node):
    node.original_modes = {'left': 1, 'right': 1}
    node.log = mock.Mock()
    node.events = mock.Mock()
    node._drain_restored_left = mock.Mock()


def test_close_restores_mask_and_output_type_then_disconnects():
    node = make_node()
    prepare_close(node)
    node.mask_override = mock.Mock()
    node.mask_override.snapshot.return_value = dict(write_attempted=True)
    node.modes['left'] = 0
    node.sdk.config.get_pressure_value_type.return_value = 1
    node.close()
    node.mask_override.restore.assert_called_once()
    node.sdk.config.set_pressure_value_type.assert_called_once_with(1)
    node.sdk.disconnect.assert_called_once()
    node._drain_restored_left.assert_called_once()
    node.log.close.assert_called_once()
    node.close()
    node.sdk.disconnect.assert_called_once()


def test_failed_mask_restoration_still_restores_type_and_closes_resources():
    node = make_node()
    prepare_close(node)
    node.mask_override = mock.Mock()
    node.mask_override.restore.side_effect = IOError('mask restore failed')
    node.modes['left'] = 0
    node.sdk.config.get_pressure_value_type.return_value = 1
    with pytest.raises(RuntimeError, match='restoration incomplete'):
        node.close()
    node.sdk.config.set_pressure_value_type.assert_called_once_with(1)
    node.sdk.disconnect.assert_called_once()
    node.events.close.assert_called_once()


def test_failed_type_restoration_is_not_reported_as_success():
    node = make_node()
    prepare_close(node)
    node.modes['left'] = 0
    node.sdk.config.get_pressure_value_type.return_value = 0
    with pytest.raises(RuntimeError, match='restoration incomplete'):
        node.close()
    node.sdk.disconnect.assert_called_once()


def test_mask_metadata_is_reported_without_hardware_queries_during_pressure_read():
    node = make_node()
    node.mask_override = mock.Mock()
    node.mask_override.snapshot.return_value = dict(current=0, original=100)
    assert node.read_side('left', 2)['ad_mask'] == 0
    assert node.read_side('right', 1)['ad_mask'] is None
    node.sdk.config.get_ad_mask_value.assert_not_called()


def test_drain_after_restore_requires_time_and_multiple_successful_reads():
    node = make_node()
    with mock.patch.object(module.time, 'monotonic', side_effect=[10.0, 10.1, 10.5, 11.1]), mock.patch.object(module.time, 'sleep'):
        node._drain_restored_left()
    assert node.sdk._addr_ref == [2]
    assert node.sdk.pressure.read_all.call_count == 2
    assert node.event.call_args[0][0] == 'restore_settled'


def test_close_disconnection_failure_still_closes_logs():
    node = make_node()
    prepare_close(node)
    node.sdk.disconnect.side_effect = IOError('disconnect failed')
    with pytest.raises(RuntimeError, match='restoration incomplete'):
        node.close()
    node.log.close.assert_called_once()
    node.events.close.assert_called_once()


def constructor_patches(tmp_path, sdk, params):
    from contextlib import ExitStack
    stack = ExitStack()
    env = dict(module.os.environ, ALICIA_SESSION_LOG_DIR=str(tmp_path))
    for key in ('ALICIA_TACTILE_LEFT_AD_MASK', 'ALICIA_TACTILE_EXPECTED_LEFT_AD_MASK'):
        env.pop(key, None)
    for param, key in [('~left_ad_mask', 'ALICIA_TACTILE_LEFT_AD_MASK'),
                       ('~expected_left_ad_mask', 'ALICIA_TACTILE_EXPECTED_LEFT_AD_MASK')]:
        if param in params:
            env[key] = str(params[param])
    stack.enter_context(mock.patch.dict(module.os.environ, env, clear=True))
    storage = mock.Mock()
    storage.validate.return_value = {'test': 'isolated'}
    stack.enter_context(mock.patch.object(module, 'select_storage', return_value=storage))
    stack.enter_context(mock.patch.object(module, 'TactilePressureSDK', return_value=sdk))
    stack.enter_context(mock.patch.object(module.fcntl, 'ioctl'))
    stack.enter_context(mock.patch.object(module.rospy, 'Publisher'))
    stack.enter_context(mock.patch.object(module.rospy, 'Subscriber'))
    stack.enter_context(mock.patch.object(module.rospy, 'get_param', side_effect=lambda key, default=None: params.get(key, default)))
    stack.enter_context(mock.patch.object(module.CalibrationNode, '_drain_restored_left'))
    return stack


def constructor_sdk():
    sdk = mock.Mock()
    sdk._addr_ref = [1]
    sdk._transport.port = '/dev/test-no-hardware'
    sdk.config.get_pressure_value_type.return_value = 1
    return sdk


def test_default_startup_does_not_read_or_write_mask(tmp_path):
    sdk = constructor_sdk()
    # Even stale settings in the ROS parameter server cannot opt in a new process.
    with constructor_patches(tmp_path, sdk, {}):
        module.rospy.get_param.side_effect = lambda key, default=None: 0 if key == '~left_ad_mask' else default
        node = module.CalibrationNode()
        node.close()
    sdk.config.get_ad_mask_value.assert_not_called()
    sdk.config.set_ad_mask_value.assert_not_called()


def test_override_startup_and_shutdown_have_verified_journal(tmp_path):
    import json
    sdk = constructor_sdk()
    sdk.config.get_ad_mask_value.side_effect = [100, 0, 100]
    with constructor_patches(tmp_path, sdk, {'~left_ad_mask': 0, '~expected_left_ad_mask': 100}):
        node = module.CalibrationNode()
        assert 'left' in node.mode_transitions
        assert json.loads((tmp_path/'mask_override.json').read_text())['current'] == 0
        node.close()
    state = json.loads((tmp_path/'mask_override.json').read_text())
    assert state['current'] == 100 and state['restoration_verified'] and not state['restore_pending']
    assert sdk.config.set_ad_mask_value.call_args_list == [mock.call(0), mock.call(100)]


def test_partial_constructor_failure_restores_and_disconnects(tmp_path):
    import json
    sdk = constructor_sdk()
    sdk.config.get_ad_mask_value.side_effect = [100, 100]
    sdk.config.set_ad_mask_value.side_effect = [IOError('ack lost'), None]
    with constructor_patches(tmp_path, sdk, {'~left_ad_mask': 0, '~expected_left_ad_mask': 100}):
        with pytest.raises(IOError, match='ack lost'):
            module.CalibrationNode()
    sdk.disconnect.assert_called_once()
    state = json.loads((tmp_path/'mask_override.json').read_text())
    assert state['current'] == 100 and state['restoration_verified']
