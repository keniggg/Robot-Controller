from pathlib import Path
import numpy as np
from simulation_validation.compiled_model_cache import CompiledModelCache


def test_actual_mujoco_copy_is_independent_and_content_bound(tmp_path):
    from simulation_validation.a_dynamic_model import load_engine
    mj,_,_=load_engine()
    path=tmp_path/'model.xml'
    xml='<mujoco><worldbody><body pos="0 0 1"><freejoint/><geom type="sphere" size=".03" mass=".02"/></body></worldbody></mujoco>'
    path.write_text(xml)
    calls=[]
    def load(p):calls.append(p);return mj.MjModel.from_xml_path(p)
    cache=CompiledModelCache(load)
    first,a=cache.load(path,{'mesh':'a'})
    second,b=cache.load(path,{'mesh':'a'})
    assert not a['cache_hit'] and b['cache_hit'] and len(calls)==1
    d1,d2=mj.MjData(first),mj.MjData(second)
    for _ in range(5):mj.mj_step(first,d1);mj.mj_step(second,d2)
    np.testing.assert_array_equal(d1.qpos,d2.qpos)
    first.body_mass[1]=1.
    assert second.body_mass[1]==.02
    third,_=cache.load(path,{'mesh':'a'})
    assert third.body_mass[1]==.02
    _,different_asset=cache.load(path,{'mesh':'b'})
    assert not different_asset['cache_hit']
    path.write_text(xml.replace('mass=".02"','mass=".03"'))
    fourth,different_xml=cache.load(path,{'mesh':'a'})
    assert not different_xml['cache_hit'] and fourth.body_mass[1]==.03
    assert len(cache.entries)==2
