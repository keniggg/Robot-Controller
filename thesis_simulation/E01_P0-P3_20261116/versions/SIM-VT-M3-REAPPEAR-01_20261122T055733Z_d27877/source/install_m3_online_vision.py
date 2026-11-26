"""Apply the explicit vision-only contact worker integration against the sealed originals."""
from pathlib import Path
import difflib
import hashlib
import json
import sys


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def edit(text, old, new):
    assert text.count(old)==1, old
    return text.replace(old,new,1)


root=Path(sys.argv[1]).resolve(strict=True)
worker=root/'source/worktree/simulation_validation'
origin=root/'source_snapshot/contact_original_vision'

p=worker/'observation_pilot_vision.py'
original=(origin/p.name).read_text()
assert p.read_text()==original
s=original
s=edit(s,'    def __init__(self, cfg, version):','    def __init__(self, cfg, version, m3_root=None, m3_binding=None):')
s=edit(s,'''        self.tracker_type, self.gate_type = tracker.TrackerSuite, quality.Gate
        self.reset_sequence(0)
''','''        self.tracker_type, self.gate_type = tracker.TrackerSuite, quality.Gate
        self.m3 = None
        if m3_binding is not None:
            from .m3_online_vision import M3Stage
            cfg_path=(m3_root/m3_binding['path']).resolve(strict=True)
            checked(m3_root in cfg_path.parents and sha(cfg_path)==m3_binding['sha256'],'M3_BINDING_IDENTITY')
            bundle=read(cfg_path)
            checked(bundle['status']=='FROZEN_M3_ONLINE_INPUTS','M3_BINDING_STATUS')
            refs={}
            for key, ref in bundle['dependencies'].items():
                if 'path' in ref:
                    actual=(m3_root/ref['path']).resolve(strict=True)
                    checked(m3_root in actual.parents and sha(actual)==ref['sha256'],'M3_HASH_MISMATCH:'+key)
                    refs[key]={**ref,'path':str(actual)}
            for old,new in (('tracker','original_tracker'),('quality','original_q1'),
                            ('tracker_config','tracker_config'),('quality_config','q1_config')):
                checked(cfg['dependencies'][old]['sha256']==refs[new]['sha256'],'M3_PARENT_VISUAL_SOURCE_MISMATCH:'+old)
            checked(cfg['dependencies']['weights']==bundle['weights'],'M3_WEIGHT_IDENTITY')
            checked(cfg['dependencies']['renderer']['sha256']==bundle['dependencies']['camera_intrinsics_source']['sha256'],
                    'M3_CALIBRATION_SOURCE_IDENTITY')
            accumulator=load_frozen('m3_frozen_accumulator',refs['accumulator'])
            tracker_hook=load_frozen('m3_frozen_tracker_hook',refs['tracker_raster_hook'])
            q2_type=load_frozen('region_support_q2',refs['q2']).RegionSupportQ2
            recovery=load_frozen('m3_frozen_region_recovery',refs['region'])
            frozen=read(refs['recovery_config']['path'])
            checked(frozen['status']=='FROZEN_BEFORE_RECOVERY_CANDIDATE_REPLAY_AND_SCORING','M3_CONFIG_PARENT_STATUS')
            self.tracker_type=accumulator.causal_tracker(tracker_hook)
            self.m3=M3Stage(np,self.gate_type,self.gate_config,recovery,q2_type,read(refs['q2_config']['path']),
                            frozen['parameters'])
        self.reset_sequence(0)
''')
s=edit(s,'''        self.last_received_frame = first_frame_id - 1
''','''        self.last_received_frame = first_frame_id - 1
        if getattr(self,'m3',None) is not None:
            self.m3.reset()
''')
s=edit(s,'''        self.last_received_frame = frame['frame_id']
        outputs = self.tracker.step''','''        self.last_received_frame = frame['frame_id']
        if getattr(self,'m3',None) is not None:
            return self.m3.consume(self.tracker,packet)
        outputs = self.tracker.step''')
s=edit(s,'''    def __init__(self, output_dir, run_id, model_path, vision_config_path, mj, *, preflight_dir=None, appearance_config=None):
''','''    def __init__(self, output_dir, run_id, model_path, vision_config_path, mj, *, preflight_dir=None,
                 appearance_config=None, m3_required=False):
''')
s=edit(s,'''        self.c = InferenceConsumer(cfg, self.model_path.parents[2])
''','''        m3_ref=cfg.get('m3_online_dependencies') if m3_required else None
        checked(not m3_required or m3_ref is not None,'CONTACT_M3_FROZEN_CONFIGURATION_REQUIRED')
        self.c = InferenceConsumer(cfg,self.model_path.parents[2],self.cfg_path.parent.parent,m3_ref)
        self.result_consumer = None
''')
s=edit(s,'''        self.inference_bus, self.bus = deque(), deque()
''','''        self.inference_bus, self.bus = deque(), deque()
        self.result_bus=deque()
''')
s=edit(s,'''        self.events = (self.out / 'events.jsonl').open('x', encoding='utf-8')
''','''        self.events = (self.out / 'events.jsonl').open('x', encoding='utf-8')
        self.result_log=None
        if self.c.m3 is not None:
            for name in ('base_masks','recovery_support'):
                (self.out/name).mkdir()
            self.result_log=(self.out/'result_delivery.jsonl').open('x',encoding='utf-8')
''')
s=edit(s,'''    def frame_uid(self, phase, frame_id):
''','''    def bind_result_consumer(self, receive):
        checked(self.c.m3 is not None and callable(receive) and self.result_consumer is None,
                'M3_RESULT_RECEIPT_OWNER')
        self.result_consumer=receive

    def frame_uid(self, phase, frame_id):
''')
s=edit(s,'''        self.preflight_completed = True
        return row
''','''        if self.c.m3 is not None:
            checked(row['accepted_detector_anchor'] and row['m3_calibration_passed']
                    and row['m3_result_consumer_completed'] and all(row['m3_result_available'].values())
                    and self.c.m3.appearance.target is not None,'M3_PREFLIGHT_ANCHOR_AND_CONSUMPTION_REQUIRED')
        self.preflight_completed = True
        return row
''')
s=edit(s,'''                and not self.bus and not self.inference_bus and len(self.rows) == 1,
''','''                and not self.bus and not self.inference_bus and not self.result_bus and len(self.rows) == 1,
''')
s=edit(s,'''        for stage in ('capture_started_ns','capture_complete_ns','enqueue_ns','inference_started_ns',
                      'inference_complete_ns','published_ns','received_ns','used_ns','processing_completed_ns'):
            self.event(stage,row.get(stage),row)
        append(self.index,row)
        for method, (record, region, reject, outside) in outputs.items():
            label = pref + '_' + method
            record.update(run_id=self.run_id,phase=phase,received_ns=receive,used_ns=use,
                          sequence_phase=self.sequence_phase,frame_uid=row['frame_uid'],
                          processing_completed_ns=done,clock_domain=CLOCK,
                          mask=self.mask_asset('track_masks',label,region),
                          rejected_proposal=self.mask_asset('rejected_proposals',label,reject),
                          outside_support=self.mask_asset('outside_support',label,outside if outside.any() else None))
            append(self.tracks,record)
            self.rows_track.append(record)
        self.rows.append(row)
''','''        for stage in ('capture_started_ns','capture_complete_ns','enqueue_ns',
                      'inference_started_ns','inference_complete_ns','published_ns',
                      'received_ns','used_ns','processing_completed_ns'):
            self.event(stage,row.get(stage),row)
        result_rows=[]
        public_masks={}
        for method, values in outputs.items():
            record, region, reject, outside = values[:4]
            label = pref + '_' + method
            record.update(run_id=self.run_id,phase=phase,received_ns=receive,used_ns=use,
                          sequence_phase=self.sequence_phase,frame_uid=row['frame_uid'],
                          processing_completed_ns=done,clock_domain=CLOCK,
                          mask=self.mask_asset('track_masks',label,region),
                          rejected_proposal=self.mask_asset('rejected_proposals',label,reject),
                          outside_support=self.mask_asset('outside_support',label,outside if outside.any() else None))
            if self.c.m3 is not None:
                base,layers=values[4:]
                filename=self.out/'recovery_support'/(label+'.npz')
                with filename.open('xb') as stream:
                    self.np.savez_compressed(stream,**{key:layers[key] for key in
                                                       ('appearance','geometry','joint','unknown','search')})
                record.update(base_mask=self.mask_asset('base_masks',label,base),m3_mask=record['mask'],
                              available_mask=record['mask'] if record['available_for_use'] else None,
                              m3_support=dict(path=self.ref(filename),sha256=sha(filename),
                                              support_px={k:int(v.sum()) for k,v in layers.items() if k!='base'}))
                record['m0_shadow']['mask']=record['base_mask']
                public_masks[method]=region.copy() if record['available_for_use'] else None
            result_rows.append(record)
        if self.c.m3 is not None:
            self._deliver_m3(row,result_rows,public_masks)
        append(self.index,row)
        for record in result_rows:
            append(self.tracks,record)
            self.rows_track.append(record)
        self.rows.append(row)
''')
s=edit(s,'''    def _seal_sequence(self):
        for stream in (self.index,self.predictions,self.tracks,self.events):
            stream.close()
''','''    def _deliver_m3(self,row,result_rows,masks):
        checked(self.result_consumer is not None and not self.result_bus,'M3_RESULT_CONSUMER_OR_QUEUE_MISSING')
        row.update(capture_start_ns=row['capture_started_ns'],capture_end_ns=row['capture_complete_ns'],
                   detector_start_ns=row['inference_started_ns'],detector_end_ns=row['inference_complete_ns'],
                   m3_calibration_passed=True,**self.c.m3.times)
        row['publish_ns']=time.monotonic_ns()
        self.result_bus.append((row['frame_uid'],result_rows,masks))
        received_uid,received,received_masks=self.result_bus.popleft()
        row['receive_ns']=time.monotonic_ns()
        checked(received_uid==row['frame_uid'],'M3_RESULT_DELIVERY_FRAME_ID')
        row['consume_ns']=time.monotonic_ns()
        outcome=self.result_consumer(row,received,received_masks)
        row['consume_end_ns']=time.monotonic_ns()
        checked(tuple(outcome)==('V1','V2'),'M3_RESULT_CONSUMPTION_INCOMPLETE')
        row.update(m3_result_consumer_completed=True,m3_result_available={m:x['available'] for m,x in outcome.items()},
                   camera_step_wait_wall_ns=row['consume_end_ns']-row['capture_start_ns'])
        order=[row[k] for k in ('capture_start_ns','capture_end_ns','detector_start_ns','detector_end_ns',
                'tracker_start_ns','tracker_end_ns','M3_start_ns','M3_end_ns','Q1_start_ns','Q1_end_ns',
                'Q2_start_ns','Q2_end_ns','publish_ns','receive_ns','consume_ns','consume_end_ns') if row[k] is not None]
        checked(order==sorted(order),'M3_NON_MONOTONE_RESULT_CLOCK')
        for record in result_rows:
            record.update({key:row[key] for key in ('publish_ns','receive_ns','consume_ns','consume_end_ns')})
        append(self.result_log,dict(frame_uid=received_uid,frame_id=row['frame_id'],run_id=self.run_id,
                 sequence_phase=self.sequence_phase,clock_domain=CLOCK,source_step=row['source_step'],
                 delivery_step=row['delivery_step'],source_time_s=row['source_time_s'],
                 delivery_time_s=row['delivery_time_s'],publish_ns=row['publish_ns'],
                 receive_ns=row['receive_ns'],consume_ns=row['consume_ns'],consume_end_ns=row['consume_end_ns'],
                 consumer='ContactRuntime.accept_m3_result',methods=outcome))
        for stage in ('tracker_start_ns','tracker_end_ns','M3_start_ns','M3_end_ns','Q1_start_ns','Q1_end_ns',
                      'Q2_start_ns','Q2_end_ns','publish_ns','receive_ns','consume_ns','consume_end_ns'):
            self.event(stage,row[stage],row)

    def _seal_sequence(self):
        for stream in (self.index,self.predictions,self.tracks,self.events,self.result_log):
            if stream is not None:
                stream.close()
''')
s=edit(s,'''                       tracker_and_q1='each causally received frame, two methods, diagnostic only',
''','''                       tracker_and_q1='each causally received frame, two methods, diagnostic only',
                       m3_in_same_process=self.c.m3 is not None,
                       m3_result_delivery='post-Q2 FIFO to ContactRuntime' if self.c.m3 is not None else None,
''')
s=edit(s,'''                       state_scope='acquisition MjData is separate; no physics integration or actuation')
''','''                       q2_counts={method:{state:sum(rec['method']==method and rec.get('q2_state')==state
                                         for rec in self.rows_track) for state in ('VALID','UNKNOWN','REJECTED')}
                                  for method in ('V1','V2')} if self.c.m3 is not None else None,
                       m3_updates={method:sum(rec['method']==method and rec['m3_update'] for rec in self.rows_track)
                                   for method in ('V1','V2')} if self.c.m3 is not None else None,
                       state_scope='acquisition MjData is separate; no physics integration or actuation')
''')
p.write_text(s)

p=worker/'research_contact_runtime.py'
s=(origin/p.name).read_text()
assert p.read_text()==s
s=edit(s,'''import json
''','''import hashlib
from io import BytesIO
import json
''')
s=edit(s,'''    def feedback_and_tactile(self,row):
''','''    def accept_m3_result(self,frame,rows,masks):
        """Receive actual post-Q2 rasters. Only current, consumable M3 enters the cache."""
        need(tuple(r['method'] for r in rows)==VISION_METHODS and tuple(masks)==VISION_METHODS and
             frame['consumer_completed'],'CONTACT_M3_RESULT_RECEIPT_ROSTER')
        need(frame['publish_ns']<=frame['receive_ns']<=frame['consume_ns'] and
             frame['source_step']==frame['delivery_step'] and frame['source_time_s']==frame['delivery_time_s'],
             'CONTACT_M3_RESULT_NONCAUSAL')
        consumed={}
        for row in rows:
            method=row['method']
            mask=masks[method]
            available=(row['q1_state']=='VALID' and row['q2_state']=='VALID'
                       and row['visual_valid'] and row['is_new_observation']
                       and row['evidence_frame_id']==frame['frame_id']
                       and row['evidence_source_step']==frame['source_step']
                       and row['evidence_delivery_step']==frame['delivery_step']
                       and row['last_detector_frame_id'] is not None and row['available_mask'] is not None)
            need(row['frame_uid']==frame['frame_uid'] and bool(mask is not None)==available and
                 available==row['available_for_use'],'CONTACT_M3_RESULT_AVAILABILITY')
            taken=None
            if available:
                need(mask.ndim==2 and mask.dtype==self.np.bool_ and mask.shape==
                     (frame['camera_intrinsics']['height'],frame['camera_intrinsics']['width']),
                     'CONTACT_M3_RESULT_RASTER_FORMAT')
                buffer=BytesIO()
                self.np.save(buffer,mask,allow_pickle=False)
                taken=dict(sha256=hashlib.sha256(buffer.getbuffer()).hexdigest(),area_px=int(mask.sum()))
                need(all(taken[k]==row['available_mask'][k] for k in taken),'CONTACT_M3_RASTER_CONSUMPTION_HASH')
            consumed[method]=dict(available=available,consumed_mask=taken,q1_state=row['q1_state'],
                  q1_reason=row['q1_reason'],q2_state=row['q2_state'],q2_reason=row['q2_reason'],
                  evidence_kind=row['evidence_kind'],m3_update=row['m3_update'])
            if frame['sequence_phase']=='RUN':
                self.vision[method]=dict(**consumed[method],frame_uid=frame['frame_uid'],frame_id=frame['frame_id'],
                    source_step=frame['source_step'],sample_sim_s=frame['source_time_s'],delivery_step=frame['delivery_step'],
                    delivery_sim_s=frame['delivery_time_s'],used_ns=frame['consume_ns'],
                    processing_completed_ns=frame['Q2_end_ns'],publish_ns=frame['publish_ns'],receive_ns=frame['receive_ns'],
                    consume_ns=frame['consume_ns'],last_detector_frame_id=row['last_detector_frame_id'],
                    last_detector_success_time_s=row['last_detector_success_time_s'])
        return consumed

    def feedback_and_tactile(self,row):
''')
p.write_text(s)

p=worker/'research_contact_coobs.py'
s=(origin/p.name).read_text()
assert p.read_text()==s
s=edit(s,'''                                         appearance_config=appearance_path)
''','''                                         appearance_config=appearance_path,m3_required=True)
                vision.bind_result_consumer(runtime.accept_m3_result)
''')
s=edit(s,'''            need(accepted,'APPEARANCE_FORMAL_FIRST_FRAME_NO_QUALIFIED_ANCHOR')
            runtime_anchor = formal_before_motion
            runtime.consume_visual(formal_before_motion, vision.rows_track)
''','''            need(accepted,'APPEARANCE_FORMAL_FIRST_FRAME_NO_QUALIFIED_ANCHOR')
            need(formal_before_motion['m3_calibration_passed'] and
                 formal_before_motion['m3_result_consumer_completed'] and
                 all(formal_before_motion['m3_result_available'].values()),'CONTACT_FORMAL_M3_FIRST_RESULT_REJECTED')
            runtime_anchor = formal_before_motion
''')
s=edit(s,'''                if observation is not None:
                    runtime.consume_visual(observation,vision.rows_track)
                runtime.after_step(current,observation)
''','''                runtime.after_step(current,observation)
''')
p.write_text(s)

target=root/'configs/observation_vision.json'
cfg=json.loads(target.read_bytes())
source=root/'configs/m3_online_dependencies.json'
checked=dict(path=source.relative_to(root).as_posix(),sha256=sha(source))
cfg['m3_online_dependencies']=checked
target.write_text(json.dumps(cfg,ensure_ascii=False,indent=2)+'\n')

changed=('observation_pilot_vision.py','research_contact_runtime.py','research_contact_coobs.py','m3_online_vision.py')
diff=[]
for name in changed:
    new=(worker/name).read_text()
    old=(origin/name).read_text() if (origin/name).is_file() else ''
    compile(new,str(worker/name),'exec')
    diff.extend(difflib.unified_diff(old.splitlines(True),new.splitlines(True),fromfile='frozen/'+name,
                                     tofile='research/'+name))
(root/'audit/m3_online_vision.patch').write_text(''.join(diff))
(root/'audit/m3_adapter_sources.json').write_text(json.dumps(dict(status='PASS',config={'path':'configs/observation_vision.json',
       'sha256':sha(target)},m3_online_dependencies=checked,
       changed={name:{'path':str((worker/name).relative_to(root)),'sha256':sha(worker/name)} for name in changed},
       no_actuator_or_mj_step_changes=True),indent=2)+'\n')
