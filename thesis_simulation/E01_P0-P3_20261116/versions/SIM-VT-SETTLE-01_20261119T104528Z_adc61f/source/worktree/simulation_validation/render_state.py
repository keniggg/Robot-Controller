"""Populate render-only derived geometry without retaining mj_forward warm-start writes."""


def restore_render_state(mj, model, data, state, spec):
    import numpy as np
    state = np.asarray(state, dtype=np.float64)
    if state.shape != (mj.mj_stateSize(model, spec),) or not np.all(np.isfinite(state)):
        raise ValueError('finite exact-size recorded render state required')
    mj.mj_setState(model, data, state, spec)
    loaded = np.empty_like(state); mj.mj_getState(model, data, loaded, spec)
    if loaded.tobytes() != state.tobytes(): raise ValueError('render state did not load byte-exactly')
    mj.mj_forward(model, data)
    after = np.empty_like(state); mj.mj_getState(model, data, after, spec)
    # MuJoCo 3.2.3 forward recomputes qacc_warmstart (bit 16). No qpos,
    # qvel, control, activation or source-time change is allowed here.
    warm = int(mj.mjtState.mjSTATE_WARMSTART)
    offset = mj.mj_stateSize(model, int(spec) & (warm-1))
    count = mj.mj_stateSize(model, int(spec) & warm)
    if after[:offset].tobytes() != state[:offset].tobytes() or after[offset+count:].tobytes() != state[offset+count:].tobytes():
        raise ValueError('forward changed non-cache recorded render state')
    changed = int(np.sum(after[offset:offset+count] != state[offset:offset+count]))
    # This is the disposable rendering replica, never the physical owner.
    # mj_setState does not discard derived camera/body geometry computed above.
    mj.mj_setState(model, data, state, spec)
    restored = np.empty_like(state); mj.mj_getState(model, data, restored, spec)
    if restored.tobytes() != state.tobytes(): raise ValueError('render replica cache restoration differs')
    return dict(state_bytes_unchanged=True, forward_cache_values_recomputed=changed,
                permitted_forward_cache='qacc_warmstart_only', physics_steps=0)
