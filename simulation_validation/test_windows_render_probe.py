"""Use MuJoCo's actual framebuffer checks, stopping before any OpenGL context.

These are constructor regression tests, not a Windows/GPU qualification.
"""
from pathlib import Path
import sys
import pytest


class BeforeOpenGL(Exception):
    pass


@pytest.fixture
def native(monkeypatch):
    monkeypatch.setenv('MUJOCO_GL', 'disable')
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'.runtime/mujoco-3.2.3'))
    import mujoco as mj
    from mujoco import _render, gl_context
    monkeypatch.setattr(gl_context, 'GLContext', None, raising=False)
    renderer_type = mj.Renderer
    dimensions = []
    def stop_before_gl(model, *_):
        dimensions.append((model.vis.global_.offwidth, model.vis.global_.offheight))
        raise BeforeOpenGL('test intentionally stops before graphics context construction')
    monkeypatch.setattr(_render, 'MjrContext', stop_before_gl)
    def construct(model, height, width):
        # MuJoCo 3.2.3 does not initialize cleanup fields before size rejection.
        # Preinitialize only these fields to avoid an unrelated destructor error.
        instance = renderer_type.__new__(renderer_type)
        instance._gl_context = None; instance._mjr_context = None
        renderer_type.__init__(instance, model, height, width)
        return instance
    return mj, construct, dimensions


def test_original_probe_reproduces_native_width_rejection(native):
    mj, construct, dimensions = native
    model = mj.MjModel.from_xml_string('<mujoco><worldbody><geom size=".01"/></worldbody></mujoco>')
    with pytest.raises(ValueError, match='Image width 653 > framebuffer width 640'):
        construct(model, 489, 653)
    assert dimensions == []


def test_fixing_only_width_still_hits_original_height_check(native):
    mj, construct, dimensions = native
    model = mj.MjModel.from_xml_string('<mujoco><visual><global offwidth="653"/></visual></mujoco>')
    with pytest.raises(ValueError, match='Image height 489 > framebuffer height 480'):
        construct(model, 489, 653)
    assert dimensions == []


def test_worker_probe_reaches_context_with_full_source_resolution(native, monkeypatch):
    from . import windows_render_worker as worker
    mj, construct, dimensions = native
    monkeypatch.setattr(mj, 'Renderer', construct)
    for name in ('mj_step', 'mj_step1', 'mj_step2'):
        # Restore the module functions after RenderOnly installs its guard.
        monkeypatch.setattr(mj, name, getattr(mj, name))
    with monkeypatch.context() as scoped:
        scoped.setattr(worker.sys, 'platform', 'win32')
        with pytest.raises(BeforeOpenGL): worker.RenderOnly()
    assert dimensions == [(653, 489)]
