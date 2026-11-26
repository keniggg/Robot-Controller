"""Zero-step gate, spatial identity and result transport verification."""
from collections import deque
import hashlib
from io import BytesIO, StringIO
from itertools import islice
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace

root=Path(sys.argv[1]).resolve(strict=True)
sys.path.insert(0,str(root/'source/worktree'))

import cv2
import numpy as np
from simulation_validation.observation_pilot_vision import ObservationVision, load_frozen
from simulation_validation.m3_online_vision import M3Stage, METHODS
from simulation_validation.research_contact_runtime import ContactRuntime


def sha(data):
    return hashlib.sha256(data).hexdigest()


def blob(base,ref):
    raw=(base/ref['path']).read_bytes()
    assert sha(raw)==ref['sha256'],ref
    return raw


def mask_ref(mask):
    if mask is None:
        return None
    out=BytesIO()
    np.save(out,mask,allow_pickle=False)
    return dict(sha256=sha(out.getvalue()),area_px=int(mask.sum()))


def sensor(frame):
    bgr=cv2.imdecode(np.frombuffer(blob(root.parent,frame['rgb']),dtype=np.uint8),cv2.IMREAD_COLOR)
    depth=np.load(BytesIO(blob(root.parent,frame['depth'])),allow_pickle=False)
    support=np.load(BytesIO(blob(root.parent,frame['support'])),allow_pickle=False)
    anchor=frame['accepted_anchor']
    detector=None if anchor is None else np.load(BytesIO(blob(root.parent,anchor)),allow_pickle=False)
    meta={k:frame[k] for k in ('frame_id','source_step','source_time_s','delivery_step','delivery_time_s',
                               'detection_scheduled','camera_intrinsics','camera_pose')}
    meta.update(regular_sample=True, accepted_detector_anchor=bool(anchor),prediction_valid=bool(anchor))
    return dict(frame=meta,rgb_bgr=bgr,depth_m=depth,depth_support=support,accepted_detector_mask=detector,
                prediction_status='qualified_anchor' if anchor else 'not_scheduled')


def transport(stage,frame,row,masks,runtime):
    ob=object.__new__(ObservationVision)
    ob.c=SimpleNamespace(m3=stage)
    ob.result_consumer=runtime.accept_m3_result
    ob.result_bus=deque()
    ob.result_log=StringIO()
    ob.events=StringIO()
    ob.sequence_phase=frame['sequence_phase']
    ob.run_id='fixture'
    ObservationVision._deliver_m3(ob,frame,row,masks)
    rec=json.loads(ob.result_log.getvalue())
    assert not ob.result_bus and rec['consumer']=='ContactRuntime.accept_m3_result'
    assert frame['publish_ns']<=frame['receive_ns']<=frame['consume_ns']<=frame['consume_end_ns']
    return rec


candidate=root.parent/'SIM-VT-REGION-RECOVERY-01_20261122T020643Z_d36561'
freeze=json.loads((root/'configs/m3_online_dependencies.json').read_bytes())
refs=freeze['dependencies']
rawfile=lambda key: json.loads(blob(root,refs[key]))
load=lambda name,key: load_frozen(name,{**refs[key],'path':str(root/refs[key]['path'])})
q2=load('region_support_q2','q2')
region=load('fixture_recovery','region')
acc=load('fixture_accumulator','accumulator')
hook=load('fixture_track_hook','tracker_raster_hook')
q1=load('fixture_q1','original_q1')
tracker=acc.causal_tracker(hook)(rawfile('tracker_config'))
stage=M3Stage(np,q1.Gate,rawfile('q1_config'),region,q2.RegionSupportQ2,rawfile('q2_config'),
              rawfile('recovery_config')['parameters'])
source_frozen=rawfile('recovery_config')['inputs']['CONTACT__nominal']['input']
frames=json.loads(blob(candidate,source_frozen))['frames'][:3]
expected=candidate/'predictions/recovery/CONTACT__nominal/rows.jsonl'
parent_seal=json.loads((expected.parent/'receipt.json').read_bytes())
assert sha(expected.read_bytes())==parent_seal['rows_sha256']
with expected.open() as stream:
    reference=[json.loads(x) for x in islice(stream,6)]
runtime=object.__new__(ContactRuntime)
runtime.np=np
runtime.vision={m:None for m in METHODS}
runtime.policy={'vision_diagnostic_max_age_s':.200}
runtime.run_id='fixture'
runtime.decision_index=0
runtime.log=StringIO()
runtime.tactile=SimpleNamespace(current=lambda step,now:{'usable':True,'valid_nonzero':True})
tested=[]
for i,frame in enumerate(frames):
    packet=sensor(frame)
    begin=time.monotonic_ns()
    outputs=stage.consume(tracker,packet)
    candidate_rows,masks=[],{}
    for j,(method,values) in enumerate(outputs.items()):
        result,mask,_,_,base,layer=values
        archived=reference[2*i+j]
        assert archived['method']==method and archived['frame_uid']==frame['frame_uid']
        for actual,arm in ((result,'M3'),(result['m0_shadow'],'M0')):
            assert all(actual[k]==archived['arms'][arm][k] for k in ('q1_state','q1_reason','q2_state','q2_reason')), (i,method,arm)
        assert mask_ref(mask)['sha256']==archived['arms']['M3']['candidate_mask_sha256'],(i,method)
        assert mask_ref(base)['sha256']==archived['arms']['M0']['candidate_mask_sha256']
        assert np.array_equal(tracker.state[method].mask,base),'RECOVERY_FEEDBACK_PRESENT'
        if frame['accepted_anchor']:
            assert np.array_equal(mask,packet['accepted_detector_mask']) and not layer['joint'].any()
        else:
            assert result['m3_update'] and result['m3_added_pixels']>0 and int(layer['joint'].sum())==archived['joint_count']
        result.update(frame_uid=frame['frame_uid'],available_mask=mask_ref(mask) if result['available_for_use'] else None)
        masks[method]=mask if result['available_for_use'] else None
        candidate_rows.append(result)
        tested.append(dict(frame_id=i,method=method,base_sha256=mask_ref(base)['sha256'],
             m3_sha256=mask_ref(mask)['sha256'],m3_new_pixels=result['m3_added_pixels'],
             q1_state=result['q1_state'],q2_state=result['q2_state']))
    formal=dict(**packet['frame'],frame_uid=frame['frame_uid'],sequence_phase='RUN',consumer_completed=True,
        capture_started_ns=begin,capture_complete_ns=begin,inference_started_ns=None,inference_complete_ns=None)
    delivered=transport(stage,formal,candidate_rows,masks,runtime)
    assert all(delivered['methods'][m]['consumed_mask']==mask_ref(masks[m]) for m in METHODS)
bad=sensor(frames[0])
bad['frame']['camera_intrinsics']={k:v for k,v in bad['frame']['camera_intrinsics'].items() if k!='pixel_convention'}
try:
    stage.consume(tracker,bad)
except RuntimeError as err:
    assert str(err)=='M3_REAL_PIXEL_CALIBRATION_REQUIRED'
else:
    raise AssertionError('Missing pixel convention passed')
for first,second in (('REJECTED','REJECTED'),('UNCERTAIN','UNKNOWN'),('VALID','UNKNOWN')):
    invalid=[{**r,'q1_state':first,'q2_state':second,'q1_reason':'fixture',
              'q2_reason':'fixture','available_for_use':False,'available_mask':None} for r in candidate_rows]
    cut=transport(stage,formal.copy(),invalid,{m:None for m in METHODS},runtime)
    assert not any(x['available'] or x['consumed_mask'] for x in cut['methods'].values())
transport(stage,formal.copy(),candidate_rows,masks,runtime)
runtime.after_step(dict(source_step=formal['source_step']+101,simulation_time_s=formal['source_time_s']+.202,phase='fixture'),None)
aged=json.loads(runtime.log.getvalue())
assert all(not x['causally_available'] for x in aged['visual'].values())
stage.reset()
assert stage.anchor is None and stage.appearance.target is None
receipt=dict(status='PASS',offline_parity_rows=tested,missing_pixel_convention='BLOCKED',
             rejected_or_unknown_output_raster_is_null=True,aged_result_not_reused=True,
             archive_truth_read=False,new_renders=0,new_yolo_calls=0,new_mj_steps=0,new_ctrl_writes=0)
(root/'audit/m3_zero_motion_adapter_checks.json').write_text(json.dumps(receipt,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(receipt,ensure_ascii=False,indent=2))
