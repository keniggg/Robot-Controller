import copy
from passive_common import PassiveCase
from frames import prepare


class OwnerReadback(PassiveCase):
    def test_inactive_owner_performs_zero_parameter_queries(self):
        rt,m,_=self.runtime_owner();m.read()
        self.assertEqual(m.mode_depth_preset.advanced.calls,0)
        self.assertIsNone(rt.sink)

    def test_borrowed_owner_id_epoch_raw_sdk_rows_and_readback_boundaries(self):
        rt,m,_=self.runtime_owner();self.start(rt,m);self.complete_read(rt,m);self.finish(rt,m)
        self.assertEqual(m.mode_depth_preset.advanced.calls,2)
        rows=[e for e in rt.sink.events if e['event']=='advanced_parameter_readback']
        self.assertEqual([x['boundary'] for x in rows],['session_start','session_end'])
        self.assertEqual(rows[0]['owner']['camera_owner_id'],rows[1]['owner']['camera_owner_id'])
        self.assertEqual(rows[0]['_blobs']['advanced_parameters.original.json'],m.mode_depth_preset.advanced.text.encode())
        raw=next(e for e in rt.sink.events if e['event']=='source_native_input')
        self.assertEqual(raw['device_frames']['color']['frame_number'],100)

    def test_boundary_readback_is_not_promoted_to_fresh_per_frame_query(self):
        rt,m,_=self.runtime_owner();self.start(rt,m);self.complete_read(rt,m)
        event=next(e for e in rt.sink.events if e['event']=='source_complete_pair')
        r=prepare(event['_envelope'])['record']
        self.assertEqual(r['advanced_parameters']['status'],'unknown')
        ref=r['advanced_parameters_reference']['value']
        self.assertEqual(ref['status'],'recorded');self.assertIn('NOT',ref['scope'])
        self.assertEqual(r['filter_state']['epoch']['value'],m._stationary_history_epoch)

    def test_readback_failure_stops_recording_only(self):
        rt,m,_=self.runtime_owner();m.mode_depth_preset.advanced.fail=True;self.start(rt,m)
        self.assertTrue(rt.boundary_requested);color,depth=m.read()
        self.assertIsNotNone(color);self.assertIsNotNone(depth)
        self.assertEqual(rt.stop_reason,'advanced_readback_unavailable')

    def test_changed_end_readback_not_accepted_as_one_configuration(self):
        rt,m,_=self.runtime_owner();self.start(rt,m);self.complete_read(rt,m)
        m.mode_depth_preset.advanced.text='{"parameters":{"fixture":"CHANGED_SIMULATION"}}'
        self.finish(rt,m);self.assertEqual(rt.stop_reason,'advanced_parameters_changed_during_recording')

    def test_configuration_snapshot_detached_and_no_setter_used(self):
        rt,m,_=self.runtime_owner();self.start(rt,m);before=copy.deepcopy(rt.camera_config)
        m.read();self.assertEqual(rt.camera_config,before)
        self.assertEqual(m.provider_calls,1)
        self.assertEqual(rt.last_encoder,True)

    def test_budget_cutoff_excludes_subsequent_normal_owner_reads(self):
        rt,m,_=self.runtime_owner();self.start(rt,m);self.complete_read(rt,m)
        cutoff=rt.source_admission_cutoff;self.assertIsNotNone(cutoff)
        m.read();self.assertEqual(m.pipeline.index,2)
        self.assertEqual(rt.journal.counts['source_started'],1)
        self.assertEqual(rt.source_admission_cutoff,cutoff)
