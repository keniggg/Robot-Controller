"""Synthetic policy fixtures: sensor proof remains mandatory; realtime speed is separate."""
import json

import pytest

from .evidence import reference
from .render_qualification import POLICY,require_sensor_qualified
from .render_wire_v2 import scene_key
from .test_render_wire import report,scene


def fixture(tmp_path,latency=.1):
    _,manifest=scene(tmp_path);files={'reviewed.py':'f'*64}
    registration=tmp_path/'registration.json'
    registration.write_text(json.dumps({'files':files,'renderer':report()}))
    captures=[{'original_frame_index':i+1,'stamp_ns':1794361000000000001+i*66000000} for i in range(120)]
    inputs=tmp_path/'inputs.json';inputs.write_text(json.dumps({'captures':captures}))
    speed=latency<=1/15
    q=dict(kind='historical_state_gpu_render_qualification',qualification_policy=POLICY,
        sensor_contract_passed=True,windows_gpu_tested=True,frames=120,ubuntu_physical_steps=0,
        all_state_bytes_unchanged=True,all_source_stamps_unchanged=True,
        model_sha256=manifest['model_sha256'],scene_sha256=scene_key(manifest),
        worker_registration=reference(registration),input_reference=reference(inputs),
        checks=[dict(number=i,passed=True,original_frame_index=row['original_frame_index'],
                     original_stamp_ns=row['stamp_ns']) for i,row in enumerate(captures)],
        warm_roundtrip_p95_sec=latency,realtime_15hz_target_passed=speed,accepted=speed)
    path=tmp_path/'qualification.json';path.write_text(json.dumps(q))
    session=dict(purpose='complete_closure_task',qualification=reference(path),worker_files=files)
    return q,path,session,manifest


@pytest.mark.parametrize('latency',[.04,.1,.5])
def test_valid_sensor_proof_is_independent_of_realtime_performance(tmp_path,latency):
    q,path,session,manifest=fixture(tmp_path,latency)
    require_sensor_qualified(session,manifest)
    assert json.loads(path.read_bytes())['accepted']==(latency<=1/15)
    # No change is made to evidence or original execution/feedback timeouts.
    assert reference(path)==session['qualification']


@pytest.mark.parametrize('field,value',[
    ('sensor_contract_passed',False),('windows_gpu_tested',False),('frames',119),
    ('ubuntu_physical_steps',1),('all_state_bytes_unchanged',False),('all_source_stamps_unchanged',False),
    ('scene_sha256','0'*64),('model_sha256','0'*64),('qualification_policy','unreviewed'),
    ('warm_roundtrip_p95_sec',2.1),('realtime_15hz_target_passed',None)])
def test_fast_or_slow_timing_never_substitutes_for_sensor_contract(tmp_path,field,value):
    q,path,session,manifest=fixture(tmp_path,.04);q[field]=value;path.write_text(json.dumps(q))
    session['qualification']=reference(path)
    with pytest.raises(ValueError):require_sensor_qualified(session,manifest)


@pytest.mark.parametrize('fault',['failed_optics','stamp','duplicate_index','missing_check','worker_files','step_attempt'])
def test_per_frame_and_actual_worker_requirements_remain(tmp_path,fault):
    q,path,session,manifest=fixture(tmp_path)
    if fault=='failed_optics':q['checks'][7]['passed']=False
    elif fault=='stamp':q['checks'][7]['original_stamp_ns']+=1
    elif fault=='duplicate_index':q['checks'][7]['number']=6
    elif fault=='missing_check':q['checks'].pop()
    else:
        p=tmp_path/'registration.json';r=json.loads(p.read_bytes())
        if fault=='worker_files':r['files']={'changed.py':'0'*64}
        else:r['renderer']['blocked_step_attempts']=1
        p.write_text(json.dumps(r));q['worker_registration']=reference(p)
    path.write_text(json.dumps(q));session['qualification']=reference(path)
    with pytest.raises(ValueError):require_sensor_qualified(session,manifest)
