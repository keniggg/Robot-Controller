"""Snapshot/delivery contracts only; fake pixels and zero new physical steps."""
import json
import os
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from .pipelined_rgbd import PipelinedCamera


class FakeMj:
    @staticmethod
    def MjData(model):
        return SimpleNamespace(time=0., state=np.zeros(3))

    @staticmethod
    def mj_getState(model, data, out, spec):
        out[:] = data.state

    @staticmethod
    def mj_setState(model, data, state, spec):
        data.state[:] = state
        data.time = float(state[0])


class RecordingBackend:
    def __init__(self, output, c=None):
        self.output=output; self.sample_hz=15.; self.remote_renderer=object()
        self.c=c or dict(mj=FakeMj, np=np, model=None, spec=8191, manifest=dict(state_size=3))
        self.epoch_ns=1794360525127113481; self.fault=None; self.packet=None
        self.rows=[]; self.block_index=None; self.release=threading.Event(); self.entered=threading.Event()
        self.failure_index=None; self.restamp=False; self.closed=False

    def update(self, data, cycle, sequence, force=False, capture_monotonic_ns=None):
        index=len(self.rows)
        if index==self.block_index:
            self.entered.set(); assert self.release.wait(2)
        if index==self.failure_index:
            raise ValueError('constructed invalid renderer response')
        state=np.empty(self.c['manifest']['state_size'])
        self.c['mj'].mj_getState(self.c['model'],data,state,self.c['spec'])
        self.rows.append(dict(state=state.copy(),capture_monotonic_ns=capture_monotonic_ns))
        meta=dict(simulation_time_sec=float(data.time),stamp_ns=self.epoch_ns+round(data.time*1e9))
        if self.restamp:meta['stamp_ns']+=1
        self.packet=(dict(state=state),meta)
        return dict(frame_index=index,cycle=cycle,sequence=sequence,simulation_time_sec=float(data.time))

    def metrics(self):return dict(frames=len(self.rows))
    def close(self):self.closed=True


def state(t, value=1.):
    return SimpleNamespace(time=t,state=np.array([t,-.0,value]))


def test_first_frame_sync_then_actual_capture_is_immutable_and_not_restamped(tmp_path):
    backend=RecordingBackend(tmp_path);camera=PipelinedCamera(backend);data=state(0.)
    try:
        assert camera.update(data,0,0)['frame_index']==0
        backend.block_index=1;data=state(.068,123.456);expected=data.state.tobytes()
        camera.update(data,0,2);assert backend.entered.wait(.5)
        assert camera.latest['frame_index']==0 and camera.pending is not None
        data.state[:]=[.07,999.,999.];data.time=.07
        assert camera.update(data,0,3)['frame_index']==0
        backend.release.set();camera.pending[0].result(timeout=1)
        camera.update(data,0,3)
        assert backend.rows[1]['state'].tobytes()==expected
        assert camera.packet[1]['stamp_ns']==backend.epoch_ns+68_000_000
        assert camera.latest['sequence']==2 and camera.submitted==2
        assert np.array_equal(data.state,[.07,999.,999.])
    finally:backend.release.set();camera.close()


def test_original_grid_fifo_and_backpressure_without_duplicate_display_capture(tmp_path):
    backend=RecordingBackend(tmp_path);camera=PipelinedCamera(backend)
    try:
        for step in range(501):
            data=state(step*.002,step)
            camera.update(data,0,step);camera.update(data,0,step)
        metrics=camera.metrics()
        expected=[step*.002 for step in range(501)
                  if step==0 or int((step*.002+1e-12)*15)>int(((step-1)*.002+1e-12)*15)]
        assert [r['state'][0] for r in backend.rows]==expected
        assert metrics['frames']==16 and metrics['pipeline']['submitted']==16
        assert metrics['pipeline']['maximum_pending_frames']==1
    finally:camera.close()


def test_next_capture_waits_for_prior_frame_without_overwriting_it(tmp_path):
    backend=RecordingBackend(tmp_path);camera=PipelinedCamera(backend)
    try:
        camera.update(state(0),0,0);backend.block_index=1
        camera.update(state(.068,7),0,2);assert backend.entered.wait(.5)
        timer=threading.Timer(.03,backend.release.set);timer.start();began=time.monotonic()
        camera.update(state(.134,8),0,4);timer.join()
        assert time.monotonic()-began>=.02
        camera.metrics();assert [r['state'][2] for r in backend.rows]==[1.,7.,8.]
    finally:backend.release.set();camera.close()


@pytest.mark.parametrize('failure', ['renderer','stamp'])
def test_invalid_frame_never_replaces_last_valid_packet_and_cannot_retry(tmp_path,failure):
    backend=RecordingBackend(tmp_path);camera=PipelinedCamera(backend)
    try:
        camera.update(state(0),0,0);first=camera.packet
        if failure=='renderer':backend.failure_index=1
        else:backend.restamp=True
        camera.update(state(.068),0,2)
        with pytest.raises((RuntimeError,ValueError)):camera.metrics()
        assert camera.packet is first and camera.completed==1 and camera.failure
        with pytest.raises(RuntimeError,match='no retry'):camera.update(state(.134),0,3)
    finally:camera.close()


def test_only_owner_can_capture_and_close_drains_one_real_pending_snapshot(tmp_path):
    backend=RecordingBackend(tmp_path);camera=PipelinedCamera(backend);errors=[]
    def other():
        try:camera.update(state(0),0,0)
        except Exception as e:errors.append(e)
    t=threading.Thread(target=other);t.start();t.join()
    assert errors and camera.submitted==0
    camera.update(state(0),0,0);camera.update(state(.068),0,2);camera.close()
    assert backend.closed and len(backend.rows)==2 and camera.completed==2
    assert all(not t.is_alive() for t in camera.pool._threads)


def test_all_120_historical_mujoco_snapshots_preserve_exact_state_bytes(tmp_path,monkeypatch):
    from .evidence import checked_path
    monkeypatch.setenv('MUJOCO_GL','disable')
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'.runtime/mujoco-3.2.3'))
    import mujoco as mj
    inputs=json.loads(Path(os.environ['SIMULATION_PIPELINE_HISTORY']).read_bytes())
    manifest_path=checked_path(inputs['manifest']);manifest=json.loads(manifest_path.read_bytes())
    model_path=manifest_path.parent/'model.xml'
    checked_path(dict(path=str(model_path),sha256=manifest['model_sha256']))
    model=mj.MjModel.from_xml_path(str(model_path));data=mj.MjData(model);spec=manifest['state_spec']
    def forbidden(*_):raise AssertionError('no new physical step permitted in historical copy test')
    monkeypatch.setattr(mj,'mj_step',forbidden)
    backend=RecordingBackend(tmp_path,dict(mj=mj,np=np,model=model,spec=spec,manifest=manifest))
    backend.epoch_ns=inputs['captures'][0]['epoch_ns']
    camera=PipelinedCamera(backend);expected=[]
    try:
        assert len(inputs['captures'])==120
        for item in inputs['captures']:
            value=np.asarray(item['state'],dtype=np.float64);expected.append(value.tobytes())
            mj.mj_setState(model,data,value,spec)
            camera.update(data,item['cycle'],item['sequence'],force=True)
            # A later owner write cannot change the pending saved exposure.
            data.qpos[:]=0
        metrics=camera.metrics()
        assert [r['state'].tobytes() for r in backend.rows]==expected
        assert metrics['pipeline']['completed']==120 and metrics['pipeline']['worker_physical_steps']==0
        rows=[json.loads(line) for line in (tmp_path/'rgbd_pipeline.jsonl').read_text().splitlines()]
        assert [r['stamp_ns'] for r in rows]==[r['stamp_ns'] for r in inputs['captures']]
    finally:camera.close()
