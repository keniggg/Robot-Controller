"""Mock publication contracts; these do not count as mj_step trials."""
from types import SimpleNamespace as S
import hashlib,json
import numpy as np
from simulation_validation.prediction_display import PredictionDisplay
from simulation_validation.a_twin_evaluator import MeasuredTimings


def test_real_step_counter_owns_progress_and_scene_hashes_remain_immutable(tmp_path,monkeypatch):
    wall=[1_000_000_000]
    monkeypatch.setattr('simulation_validation.prediction_display.time.monotonic_ns',lambda:wall[0])
    scene=tmp_path/'scene';scene.mkdir();(scene/'model.xml').write_bytes(b'mock XML, not physics')
    sha=hashlib.sha256((scene/'model.xml').read_bytes()).hexdigest()
    model=S(nq=8,nv=8,nu=8,opt=S(timestep=.002,gravity=np.array([0.,0.,-9.81])))
    data=S(qpos=np.zeros(8),qvel=np.zeros(8),ctrl=np.zeros(8),actuator_force=np.zeros(8),time=0.,ncon=0)
    def getstate(m,d,out,spec):out[:]=[d.time,*d.qpos[:3]]
    mj=S(mjtState=S(mjSTATE_INTEGRATION=8191),mj_stateSize=lambda *a:4,mj_getState=getstate)
    r=S(output=tmp_path,mj=mj,np=np,m=model,d=data,qadr=np.arange(8),dofs=np.arange(8),
        actuators=np.arange(8),model_ref={'sha256':sha},phase='initialization',steps=0,
        timings=MeasuredTimings(),owner=S(manifest={},assets={},arm_names=tuple('Joint%d'%i for i in range(1,7))))
    display=PredictionDisplay(r,'mujoco-'+'1'*32)
    immutable={n:(scene/n).read_bytes() for n in ['manifest.json','frames.json','model.xml']}
    display.update();assert display.sequence==0
    r.steps=1;r.d.time=.002;r.phase='opening';display.update()
    first=json.loads((tmp_path/'latest.json').read_bytes())
    assert first['sequence']==1 and first['real_mj_step_calls']==1 and first['mode']=='live_mj_step'
    display.update();assert display.sequence==1
    r.steps=22;r.d.time=.044;display.update();assert display.sequence==1
    # The physical source progressed faster than wall time. No old-frame
    # heartbeat or extra publication is emitted to make up the difference.
    wall[0]+=40_000_000
    display.update();assert display.sequence==2
    wall[0]+=1_000_000_000
    display.update();assert display.sequence==2  # wall time alone is not physics
    r.steps=23;r.d.time=.046;display.update();assert display.sequence==2
    display.finish();final=json.loads((tmp_path/'latest.json').read_bytes())
    assert final['mode']=='finished_mj_step' and final['sequence']==3
    assert final['real_mj_step_calls']==23 and final['state'][0]==.046
    assert all((scene/n).read_bytes()==raw for n,raw in immutable.items())
