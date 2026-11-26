import copy,json,os,unittest
from pathlib import Path
from fixtures_context import context_fixture,identity_fixture,sync_wire
from fixtures import fixture
from pilot_ingress import SyntheticPilotIngress
class Ingress(unittest.TestCase):
    def setUp(self):
        self.c,self.ctx=context_fixture();self.identity=identity_fixture();self.p=None
        self.base=Path(os.environ['TEST_OUTPUT'])/self._testMethodName;self.base.mkdir()
    def make(self,n=1,t=8.):
        self.p=SyntheticPilotIngress(self.base/'session',self.identity,self.c,self.ctx,dict(confirmation='synthetic_fixture_only',source_read_attempts=n,max_duration_sec=t),source_kind='synthetic_fixture',simulation_only=True,external_access_allowed=False,now=1.)
        return self.p
    def tearDown(self):
        if self.p and not self.p.closed:
            if self.p.active_read:self.p.end(self.p.active_read,{},RuntimeError('SYNTHETIC test teardown'),self.identity,1.15)
            result=self.p.finish(1.2)
            (self.base/'synthetic_result.json').write_text(json.dumps(result,indent=2)+'\n')
    def complete(self,p,index=0):
        t=1.+index*.1;r=p.begin(self.identity,t);self.assertIsNotNone(r)
        env=fixture(index);env['owner_evidence'].update(source_read_id=r,configuration=self.identity['configuration'])
        p.gate(r,True,t);p.native(r,{k:v for k,v in env['arrays'].items() if k.endswith('_native')},env['upstream_metadata']['device_frames'])
        p.stage(r,'depth_filter_spatial','enter');p.stage(r,'depth_filter_spatial','complete');p.end(r,{'result':'complete'},None,self.identity,t+.02)
        return r,env
    def test_two_reads_six_planes_and_layered_counts(self):
        p=self.make(2)
        for i in range(2):
            r,e=self.complete(p,i);p.pair(r,e,1.03+i*.1);p.publication(r,'publish_begin',1.04+i*.1);p.publication(r,'publish_complete',1.05+i*.1)
        result=p.finish(1.2);record=result['recording'];self.assertTrue(record['capture_accepted']);self.assertEqual(record['source']['source_started'],2);self.assertEqual(record['publication']['publication_completed'],2)
        self.assertEqual(record['writer']['frames']['written'],2);self.assertTrue(record['all_writer_events_accounted']);self.assertEqual(result['user_confirmation'],'pending');self.assertIsNone(result['sdk_internal_acquisitions'])
        files=list((self.base/'session/observations/frames').rglob('depth_native.npy'));self.assertEqual(len(files),2)
        self.assertEqual(len(list((self.base/'session/observations/frames').rglob('depth_processed.npy'))),2)
        (self.base/'synthetic_result.json').write_text(json.dumps(result,indent=2)+'\n')
    def test_failure_after_history_entry_not_unfiltered(self):
        p=self.make();rid=p.begin(self.identity,1.);p.stage(rid,'stationary_temporal_process','enter');p.stage(rid,'stationary_temporal_process','error','SYNTHETIC may update before error')
        r=p.end(rid,{},RuntimeError('SYNTHETIC failure'),self.identity,1.1)
        self.assertIsNone(r['filter_processed']);self.assertTrue(r['history_may_have_updated_before_error']);self.assertEqual(p.journal.counts['errors_after_filter_entry'],1)
    def test_rejected_read_counted_even_without_pair(self):
        p=self.make();r=p.begin(self.identity,1.);p.end(r,{'result':'rejected'},None,self.identity,1.1)
        self.assertEqual(p.journal.counts['source_rejected'],1);self.assertFalse(p.results[r]['filter_processed'])
    def test_owner_changes_before_admission(self):
        p=self.make();i=copy.deepcopy(self.identity);i['camera_owner_id']='different';self.assertIsNone(p.begin(i,1.));self.assertEqual(p.journal.counts['source_started'],0)
    def test_history_reset_stops_recording_only(self):
        p=self.make();r=p.begin(self.identity,1.);p.reset(r,3,4,'SYNTHETIC observed original reset',1.05);self.assertEqual(p.reason,'observed_history_reset')
    def test_false_gate_keeps_read_trace(self):
        p=self.make();r=p.begin(self.identity,1.);p.gate(r,False,1.01);p.end(r,{'result':'rejected'},None,self.identity,1.1);self.assertEqual(p.reason,'original_stationary_qualification_lost')
    def test_duration_cutoff_no_new_read(self):
        p=self.make(t=.05);self.assertIsNone(p.begin(self.identity,1.1));self.assertEqual(p.reason,'duration_limit')
    def test_inflight_trace_survives_cutoff(self):
        p=self.make(t=.05);r=p.begin(self.identity,1.);p.tick(1.1)
        with self.assertRaises(ValueError):p.finish(1.1)
        p.end(r,{'result':'rejected'},None,self.identity,1.15);self.assertIn(r,p.results)
    def test_same_read_id_required(self):
        p=self.make();r,e=self.complete(p);e['owner_evidence']['source_read_id']='wrong'
        with self.assertRaises(ValueError):p.pair(r,e,1.05)
    def test_missing_plane_is_not_substituted(self):
        p=self.make();r,e=self.complete(p);del e['arrays']['depth_native']
        with self.assertRaises(ValueError):p.pair(r,e,1.05)
    def test_sdk_frame_mismatch(self):
        p=self.make();r,e=self.complete(p);e['owner_evidence']['device_frame_numbers']['depth']+=1
        with self.assertRaises(ValueError):p.pair(r,e,1.05)
    def test_native_source_identity_cannot_be_replaced(self):
        p=self.make();r,e=self.complete(p);e['upstream_metadata']['device_frames']['color']['frame_number']+=1
        with self.assertRaises(ValueError):p.pair(r,e,1.05)
    def test_native_plane_cannot_be_replaced_with_processed(self):
        p=self.make();r,e=self.complete(p);e['arrays']['depth_native']=e['arrays']['depth_native'].copy();e['arrays']['depth_native'][0,0]+=1
        with self.assertRaises(ValueError):p.pair(r,e,1.05)
    def test_publication_drop_not_source_drop(self):
        p=self.make();r,e=self.complete(p);p.pair(r,e,1.05);p.publication(r,'replaced_pending',1.1)
        result=p.finish(1.2);self.assertFalse(result['recording']['capture_accepted']);self.assertEqual(result['recording']['source']['source_complete'],1);self.assertEqual(result['recording']['publication']['publication_dropped'],1)
    def test_unresolved_publication_not_success(self):
        p=self.make();r,e=self.complete(p);p.pair(r,e,1.05);result=p.finish(1.2);self.assertFalse(result['recording']['capture_accepted']);self.assertEqual(result['recording']['outstanding_publication'],[r])
    def test_changed_continuous_command_stops_only_recorder(self):
        p=self.make();row=copy.deepcopy(self.ctx['sdk_command'][-1]);row['positions'][0]=.1;p.context_event('sdk_command',row,1.2);self.assertEqual(p.reason,'continuous_command_changed')
    def test_real_label_rejected_before_writer(self):
        with self.assertRaises(ValueError):SyntheticPilotIngress(self.base/'real',self.identity,self.c,self.ctx,dict(confirmation='synthetic_fixture_only',source_read_attempts=1,max_duration_sec=1),source_kind='live_observer',simulation_only=False,external_access_allowed=False)
        self.assertFalse((self.base/'real').exists())
