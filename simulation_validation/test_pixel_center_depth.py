"""Constructor and model preservation checks, not Windows GPU qualification."""
from types import SimpleNamespace

import pytest

from .windows_render_worker import pixel_center_depth_renderer


def test_native_framebuffer_is_single_sample_and_model_bytes_unchanged():
    from .virtual_rgbd import graphics
    mj = graphics()
    import numpy as np
    model = mj.MjModel.from_xml_string(
        '<mujoco><visual><global offwidth="653" offheight="489"/>'
        '<quality offsamples="4"/></visual><worldbody>'
        '<geom type="plane" size="1 1 .1"/></worldbody></mujoco>')
    before = np.empty(mj.mj_sizeModel(model), dtype=np.uint8)
    mj.mj_saveModel(model, None, before)
    renderer, audit = pixel_center_depth_renderer(mj, model)
    try:
        assert renderer._mjr_context.offSamples == 0
        assert model.vis.quality.offsamples == 4
        after = np.empty_like(before); mj.mj_saveModel(model, None, after)
        assert before.tobytes() == after.tobytes()
        assert audit['camera_intrinsics_changed'] is False
        assert audit['physical_model_changed'] is False
        assert audit['rgb_sampling_changed'] is False
    finally:
        renderer.close()


def test_original_model_value_restored_when_constructor_fails():
    model = SimpleNamespace(vis=SimpleNamespace(quality=SimpleNamespace(offsamples=8)))
    def failing(original, height, width):
        assert original is model and original.vis.quality.offsamples == 0
        assert (height, width) == (489, 653)
        raise RuntimeError('context creation failed')
    with pytest.raises(RuntimeError, match='context creation failed'):
        pixel_center_depth_renderer(SimpleNamespace(Renderer=failing), model)
    assert model.vis.quality.offsamples == 8


def test_backend_that_keeps_multisampling_is_refused():
    model = SimpleNamespace(vis=SimpleNamespace(quality=SimpleNamespace(offsamples=4)))
    closed = []
    renderer = SimpleNamespace(_mjr_context=SimpleNamespace(offSamples=4),
                               close=lambda: closed.append(True))
    with pytest.raises(RuntimeError, match='single-sample framebuffer'):
        pixel_center_depth_renderer(SimpleNamespace(Renderer=lambda *_: renderer), model)
    assert closed == [True]
    assert model.vis.quality.offsamples == 4
