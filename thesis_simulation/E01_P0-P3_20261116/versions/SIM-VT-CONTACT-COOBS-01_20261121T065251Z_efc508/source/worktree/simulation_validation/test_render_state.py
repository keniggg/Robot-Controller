"""Real MuJoCo render replicas, zero mj_step calls and no OpenGL context."""
from pathlib import Path
import sys
from types import SimpleNamespace
import numpy as np
import pytest
from .render_state import restore_render_state


@pytest.fixture
def replica(monkeypatch):
    monkeypatch.setenv('MUJOCO_GL', 'disable')
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'.runtime/mujoco-3.2.3'))
    import mujoco as mj
    model = mj.MjModel.from_xml_string('<mujoco><worldbody><body><joint name="j" type="slide" axis="1 0 0"/>'
        '<geom type="sphere" size=".01"/><camera name="c" pos="0 0 .1"/></body></worldbody>'
        '<actuator><motor joint="j"/></actuator></mujoco>')
    data = mj.MjData(model); data.qpos[0] = .1; data.qvel[0] = -.0; data.qacc_warmstart[0] = 123.456
    spec = 8191; state = np.empty(mj.mj_stateSize(model, spec)); mj.mj_getState(model, data, state, spec)
    return mj, model, data, state, spec


def test_geometry_populated_and_all_integrated_state_bytes_preserved(replica):
    mj, model, data, state, spec = replica
    result = restore_render_state(mj, model, data, state, spec)
    after = np.empty_like(state); mj.mj_getState(model, data, after, spec)
    assert after.tobytes() == state.tobytes() and result['physics_steps'] == 0
    assert np.allclose(data.cam_xpos[0], [.1, 0, .1]) and np.signbit(data.qvel[0])
    assert data.qacc_warmstart[0] == 123.456


@pytest.mark.parametrize('field', ['qpos', 'qvel', 'ctrl', 'time'])
def test_non_cache_change_cannot_be_hidden_by_restoration(replica, field):
    mj, model, data, state, spec = replica
    def broken_forward(m, d):
        mj.mj_forward(m, d)
        if field == 'time': d.time += .002
        else: getattr(d, field)[0] += .01
    wrapper = SimpleNamespace(mj_stateSize=mj.mj_stateSize, mj_setState=mj.mj_setState,
        mj_getState=mj.mj_getState, mj_forward=broken_forward, mjtState=mj.mjtState)
    with pytest.raises(ValueError, match='non-cache'): restore_render_state(wrapper, model, data, state, spec)


def test_invalid_snapshot_cannot_be_loaded(replica):
    mj, model, data, state, spec = replica; before = data.qpos.copy(); state[0] = float('nan')
    with pytest.raises(ValueError): restore_render_state(mj, model, data, state, spec)
    assert np.array_equal(before, data.qpos)
