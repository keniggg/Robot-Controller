"""Finite fake-SDK tests of the real manager read; no camera/ROS access."""
import copy
import importlib.util
import json
from pathlib import Path
import threading
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from alicia_flexible_grasp.vision.realsense_manager import RealSenseManager
from alicia_flexible_grasp.vision.depth_stage_probe import DepthStageProbe, MIB, MAX_STAGES


BASELINE = Path(__file__).resolve().parent / 'baseline_realsense_manager.py'
spec = importlib.util.spec_from_file_location(
    'alicia_flexible_grasp.vision._stage_probe_original_manager', BASELINE)
baseline = importlib.util.module_from_spec(spec)
spec.loader.exec_module(baseline)


class Frame:
    def __init__(self, pixels, index, stream='depth'):
        self.pixels, self.index, self.stream = pixels, index, stream

    def get_data(self):
        return self.pixels

    def get_frame_number(self):
        return 100 + self.index

    def get_timestamp(self):
        return 1000. + self.index * 1000. / 30.

    def get_frame_timestamp_domain(self):
        return 'hardware_clock'

    def get_profile(self):
        h, w = self.pixels.shape[:2]
        intrinsics = SimpleNamespace(width=w, height=h, fx=400., fy=400.,
            ppx=w/2., ppy=h/2., coeffs=[0.]*5, model='none')
        return SimpleNamespace(stream_type=lambda:self.stream, stream_index=lambda:0,
            format=lambda:'z16' if self.stream == 'depth' else 'bgr8', unique_id=lambda:1,
            fps=lambda:30, as_video_stream_profile=lambda:SimpleNamespace(get_intrinsics=lambda:intrinsics))


class AveragingFilter:
    def __init__(self):
        self.options, self.previous, self.calls = {}, None, 0

    def set_option(self, name, value):
        self.options[name] = value

    def process(self, frame):
        current = frame.get_data().copy()
        self.calls += 1
        if self.previous is not None:
            valid = (current != 0) & (self.previous != 0)
            current[valid] = np.round(.4*current[valid] + .6*self.previous[valid]).astype(np.uint16)
        self.previous = current.copy()
        return Frame(current, frame.index)


def manager(cls=RealSenseManager, *, regional=False, large=False, failure=None):
    m = cls(mode_depth_preset_cfg=dict(stationary_temporal_enabled=regional,
                                     regional_stationary_enabled=regional))
    index, calls, originals = [-1], [], []
    m._diagnostic_clock = lambda: 10. + index[0]/30.
    m._diagnostic_wall_clock = lambda: 1000. + index[0]/30.
    m._diagnostic_thread_clock = lambda: 0.
    shape = (480, 640) if regional or large else (2, 6)
    texture = cv2.GaussianBlur(np.random.RandomState(2718).randint(0, 256, shape,
                                                               dtype=np.uint8), (5, 5), 1.)
    color = np.repeat(texture[:, :, None], 3, axis=2)
    def visit(stage):
        calls.append(stage)
        if failure is not None and failure[0] == stage:
            raise failure[1]
    def pair(rgb, depth):
        return SimpleNamespace(get_color_frame=lambda:rgb, get_depth_frame=lambda:depth)
    def wait():
        visit('wait')
        index[0] += 1
        data = (np.full(shape, 2000 + 50*(index[0] % 2), np.uint16)
                if regional or large else np.array([[0, 10, 299, 1000, 20000, 20001]]*2, np.uint16))
        data[0, 0] = 0
        originals.append((color.copy(), data.copy()))
        return pair(Frame(color, index[0], 'color'), Frame(data, index[0]))
    def align(frames):
        visit('align')
        source = frames.get_depth_frame()
        data = source.get_data().copy()
        if not regional:
            data[data > 0] += 10
        return pair(frames.get_color_frame(), Frame(data, source.index))
    m.pipeline = SimpleNamespace(wait_for_frames=wait)
    m.align = SimpleNamespace(process=align)
    m._sdk_color_alignment_owner = m.align
    def configured(frame):
        visit('spatial')
        data = frame.get_data().copy()
        if not regional:
            data[data > 0] += 1
        return Frame(data, frame.index)
    m.depth_filters = [SimpleNamespace(process=configured)]
    m.applied_depth_filters = [dict(name='spatial', options={})]
    m.mode_depth_preset = SimpleNamespace(mode='unknown')
    m.stationary_depth_provider = lambda: True
    m.rs = SimpleNamespace(temporal_filter=AveragingFilter,
        option=SimpleNamespace(filter_smooth_alpha='alpha', filter_smooth_delta='delta', holes_fill='persistence'))
    def rectify(rgb, depth):
        visit('rectify')
        return np.pad(rgb, ((0, 0), (0, 1), (0, 0))), np.pad(depth, ((0, 0), (0, 1)))
    m.pair_rectifier = SimpleNamespace(apply=rectify)
    return m, calls, originals


@pytest.fixture(autouse=True)
def one_opencv_thread():
    previous = cv2.getNumThreads()
    cv2.setNumThreads(1)
    yield
    cv2.setNumThreads(previous)


def probe(tmp_path, **kwargs):
    options = dict(frame_limit=1, warmup_sec=0., owner_metadata={'test_only': True})
    options.update(kwargs)
    return DepthStageProbe(tmp_path / 'capture', **options)


def close(p):
    result = p.close(timeout=3.)
    assert not result['writer_alive']
    return result


def test_disabled_read_exactly_matches_original_and_sdk_operations():
    old, old_calls, _ = manager(baseline.RealSenseManager)
    new, new_calls, _ = manager()
    for _ in range(3):
        expected, actual = old.read(), new.read()
        for a, b in zip(expected, actual):
            np.testing.assert_array_equal(a, b)
        assert old.last_read_diagnostics == new.last_read_diagnostics
    assert old_calls == new_calls


def test_enabled_stages_same_pair_detached_and_output_bit_identical(tmp_path):
    old, old_calls, originals = manager(baseline.RealSenseManager)
    new, new_calls, _ = manager()
    p = probe(tmp_path)
    new.depth_stage_probe = p
    owners = (new.pipeline, new.align, new._sdk_color_alignment_owner, tuple(new.depth_filters))
    expected, actual = old.read(), new.read()
    for a, b in zip(expected, actual):
        np.testing.assert_array_equal(a, b)
    assert old_calls == new_calls
    assert owners == (new.pipeline, new.align, new._sdk_color_alignment_owner, tuple(new.depth_filters))
    assert old.last_read_diagnostics == new.last_read_diagnostics
    result = close(p)
    assert result['counts']['completed'] == result['counts']['written'] == 1
    metadata = json.loads((p.output/'pair_01.json').read_text())
    assert metadata['source']['depth']['frame_number'] == metadata['source']['color']['frame_number'] == 100
    assert metadata['original_read']['sdk_color_alignment_applied'] is True
    assert metadata['stage_order'] == ['native_depth', 'native_color', 'after_align_depth',
        'after_filter_0_spatial', 'after_stationary_depth', 'after_clip_depth',
        'after_rectification_depth', 'after_rectification_color']
    with np.load(p.output/'pair_01.npz', allow_pickle=False) as arrays:
        np.testing.assert_array_equal(arrays['native_depth'], originals[0][1])
        assert arrays['after_align_depth'][0, 3] == 1010
        assert arrays['after_filter_0_spatial'][0, 3] == 1011
        assert arrays['after_stationary_depth'][0, 4] == 20011
        assert arrays['after_clip_depth'][0, 4] == 0
        np.testing.assert_array_equal(arrays['after_rectification_depth'], actual[1])
        np.testing.assert_array_equal(arrays['after_rectification_color'], actual[0])


def test_real_regional_history_and_exact_alignment_owner_unchanged(tmp_path):
    old, _, _ = manager(baseline.RealSenseManager, regional=True)
    new, _, _ = manager(regional=True)
    p = probe(tmp_path)
    for i in range(12):
        if i == 11:
            new.depth_stage_probe = p
        expected, actual = old.read(), new.read()
        for a, b in zip(expected, actual):
            np.testing.assert_array_equal(a, b)
        assert old.runtime_profile == new.runtime_profile
        assert new.align is new._sdk_color_alignment_owner
    assert new.runtime_profile['stationary_temporal']['fully_active'] is True
    assert all(r['filter'].calls == 12 for r in new._regional_stationary._regions)
    assert all(r['filter'].calls == 12 for r in old._regional_stationary._regions)
    assert close(p)['counts']['completed'] == 1


@pytest.mark.parametrize('method', ['begin_pair', 'capture', 'finish_pair'])
def test_observer_exception_does_not_change_camera_result(method):
    old, old_calls, _ = manager(baseline.RealSenseManager)
    new, new_calls, _ = manager()
    class Broken:
        def __getattr__(self, name):
            def callback(*args):
                if name in (method, 'abort'):
                    raise RuntimeError('diagnostic-only failure')
                return object() if name == 'begin_pair' else None
            return callback
    new.depth_stage_probe = Broken()
    expected, actual = old.read(), new.read()
    for a, b in zip(expected, actual):
        np.testing.assert_array_equal(a, b)
    assert old_calls == new_calls
    assert old.last_read_diagnostics == new.last_read_diagnostics


def test_original_sdk_exception_identity_survives_probe_finish_exception():
    error = RuntimeError('original SDK failure')
    m, _, _ = manager(failure=('spatial', error))
    m.depth_stage_probe = SimpleNamespace(begin_pair=lambda *a:object(), capture=lambda *a:None,
        finish_pair=lambda *a:(_ for _ in ()).throw(ValueError('probe finish')), abort=lambda *a:None)
    with pytest.raises(RuntimeError) as found:
        m.read()
    assert found.value is error
    assert m.last_read_diagnostics['failed_stage'] == 'depth_filter_0_spatial'


def test_probe_reference_fixed_for_the_whole_read():
    m, _, _ = manager()
    stages = []
    class Replacement:
        def begin_pair(self, *args):
            raise AssertionError('replacement used during the old read')
    class Original:
        def begin_pair(self, *args):
            m.depth_stage_probe = Replacement()
            return object()
        def capture(self, row, stage, supplier):
            stages.append(stage)
            supplier()
        def finish_pair(self, *args):
            stages.append('finished')
    m.depth_stage_probe = Original()
    m.read()
    assert stages[0] == 'native_depth' and stages[-1] == 'finished' and len(stages) == 9


def test_rejected_pair_is_never_sampled(tmp_path):
    m, calls, _ = manager()
    wait = m.pipeline.wait_for_frames
    def skewed():
        frames = wait()
        frames.get_color_frame().get_timestamp = lambda:5000.
        return frames
    m.pipeline.wait_for_frames = skewed
    p = probe(tmp_path)
    m.depth_stage_probe = p
    assert m.read() == (None, None)
    assert calls == ['wait']
    assert close(p)['counts']['selected'] == 0


def test_frame_count_cap_does_not_stop_camera_reads(tmp_path):
    m, calls, _ = manager()
    p = probe(tmp_path, frame_limit=2, queue_capacity=2)
    m.depth_stage_probe = p
    for _ in range(5):
        assert m.read()[1] is not None
    result = close(p)
    assert result['counts']['selected'] == result['counts']['written'] == 2
    assert calls.count('wait') == calls.count('spatial') == 5
    assert result['reason'] == 'frame_limit'


@pytest.mark.parametrize('elapsed', [1., -1.])
def test_deadline_or_clock_reversal_stops_only_probe(tmp_path, elapsed):
    now = [100.]
    p = probe(tmp_path, seconds=1., clock=lambda:now[0])
    now[0] += elapsed
    m, _, _ = manager()
    m.depth_stage_probe = p
    assert m.read()[1] is not None
    result = close(p)
    assert result['counts']['selected'] == 0
    assert result['reason'] == 'deadline_or_clock_reversal'


def test_full_queue_drops_diagnostic_without_waiting_for_writer(tmp_path):
    m, _, _ = manager()
    p = probe(tmp_path, frame_limit=3)
    started, release = threading.Event(), threading.Event()
    write = p._write_row
    def blocked(row):
        started.set()
        assert release.wait(3.)
        write(row)
    p._write_row = blocked
    m.depth_stage_probe = p
    try:
        m.read()
        assert started.wait(1.)
        m.read()
        result = []
        reader = threading.Thread(target=lambda:result.append(m.read()), daemon=True)
        reader.start()
        reader.join(1.)
        assert not reader.is_alive() and result[0][1] is not None
        assert p.queue.qsize() == 1
    finally:
        release.set()
        result = close(p)
    assert result['counts']['selected'] == 3
    assert result['counts']['queue_dropped'] == 1 and result['counts']['written'] == 2


@pytest.mark.parametrize('budget', ['pair', 'output'])
def test_byte_limits_leave_original_output_unchanged(tmp_path, budget):
    old, _, _ = manager(baseline.RealSenseManager, large=True)
    m, _, _ = manager(large=True)
    limits = {'maximum_pair_bytes':MIB} if budget == 'pair' else {'maximum_bytes':MIB}
    p = probe(tmp_path, **limits)
    m.depth_stage_probe = p
    expected, actual = old.read(), m.read()
    for a, b in zip(expected, actual):
        np.testing.assert_array_equal(a, b)
    result = close(p)
    assert result['error'] and result['counts']['written'] == 0
    assert sum(f.stat().st_size for f in p.output.iterdir()) <= p.maximum_bytes
    assert result['observed_pair_bytes'] <= p.maximum_pair_bytes


def test_stage_count_cap_and_detached_storage(tmp_path):
    p = probe(tmp_path)
    row = p.begin_pair({}, {})
    original = np.ones((2, 2), np.uint16)
    for i in range(MAX_STAGES):
        p.capture(row, 'stage_'+str(i), lambda:original)
    original[:] = 0
    assert all(np.all(a == 1) and not a.flags.writeable for a in row['arrays'].values())
    with pytest.raises(ValueError, match='stage count'):
        p.capture(row, 'overflow', lambda:original)
    p.abort('test_finished')
    close(p)


def test_non_sanstand_path_is_disabled_without_creating_files():
    path = Path('/tmp/forbidden_depth_probe_output')
    assert not path.exists()
    p = DepthStageProbe(path)
    result = close(p)
    assert result['reason'] == 'setup_error' and result['error']
    assert not path.exists()


def test_disk_unavailable_disables_diagnostic_only(tmp_path):
    old, _, _ = manager(baseline.RealSenseManager)
    m, _, _ = manager()
    p = probe(tmp_path)
    p._storage_available = lambda:False
    m.depth_stage_probe = p
    expected, actual = old.read(), m.read()
    for a, b in zip(expected, actual):
        np.testing.assert_array_equal(a, b)
    result = close(p)
    assert result['reason'] == 'writer_error' and 'SanStand' in result['error']
    assert result['counts']['written'] == 0
