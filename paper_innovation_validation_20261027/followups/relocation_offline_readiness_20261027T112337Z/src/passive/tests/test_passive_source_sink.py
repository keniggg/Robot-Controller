import hashlib
import json
import numpy as np
from passive_common import PassiveCase, Filter
from passive_sink import PassiveSink
from passive_phases import PhaseJournal


class SourceSink(PassiveCase):
    def verify_master(self,root):
        seal=json.loads((root/'SEALED.json').read_text());raw=(root/'manifest.json').read_bytes()
        self.assertEqual(hashlib.sha256(raw).hexdigest(),seal['manifest_sha256'])
        for name,row in json.loads(raw)['files'].items():
            b=(root/name).read_bytes();self.assertEqual(len(b),row['bytes'])
            self.assertEqual(hashlib.sha256(b).hexdigest(),row['sha256'])

    def test_real_writer_separates_all_four_count_namespaces(self):
        rt,m,_=self.runtime_owner(sink_factory=PassiveSink);self.start(rt,m);self.complete_read(rt,m)
        result=self.finish(rt,m);self.assertIsNotNone(result)
        self.assertTrue(result['capture_accepted']);self.assertTrue(result['all_observer_events_accounted'])
        self.assertTrue(result['all_writer_events_accounted'])
        self.assertEqual(result['source']['source_started'],1)
        self.assertEqual(result['publication']['publication_completed'],1)
        self.assertEqual(result['writer']['frames']['written'],1)
        self.assertGreater(result['observer']['observer_enqueued'],1)
        self.verify_master(rt.sink.root)

    def test_post_filter_failure_seals_failed_evidence_and_raw_native_planes(self):
        rt,m,e=self.runtime_owner(sink_factory=PassiveSink);self.start(rt,m);m.depth_filters=[Filter(fail=True)]
        with self.assertRaises(ValueError):m.read()
        result=self.finish(rt,m);self.assertFalse(result['capture_accepted'])
        self.assertTrue(result['evidence_integrity_complete']);self.assertEqual(result['source']['source_errors'],1)
        self.assertEqual(result['source']['errors_after_filter_entry'],1)
        self.assertEqual(result['writer']['frames']['written'],0)
        rows=[json.loads(l) for l in (rt.sink.root/'source_tape/events.jsonl').read_text().splitlines()]
        raw=next(r for r in rows if r['event']=='source_native_input')
        z=np.load(rt.sink.root/'source_tape'/raw['attachments']['depth_native']['file'],allow_pickle=False)
        np.testing.assert_array_equal(z,e['arrays']['depth_native']);self.verify_master(rt.sink.root)

    def test_publication_drop_does_not_erase_source_complete_frame(self):
        rt,m,_=self.runtime_owner(sink_factory=PassiveSink);self.start(rt,m)
        c,z=m.read();rt.complete_pair(m,c,z,1792807897584093093,1.,rt.camera_config)
        rt.publication('publication_not_due',read_id=m._passive_read_id)
        result=self.finish(rt,m);self.assertFalse(result['capture_accepted'])
        self.assertEqual(result['source']['source_complete'],1)
        self.assertEqual(result['publication']['publication_dropped'],1)
        self.assertEqual(result['writer']['frames']['written'],1)

    def test_lost_phase_trace_remains_unknown_and_is_counted(self):
        journal=PhaseJournal('synthetic_fixture','SIMULATED',lambda event:False)
        read=journal.begin({});journal.stage(read,'depth_filter_0_temporal','enter')
        result=journal.finish(read,{},ValueError('SIMULATED'),{})
        self.assertFalse(result['trace_complete']);self.assertIsNone(result['filter_processed'])
        self.assertGreater(journal.counts['observer_dropped'],0)

    def test_bounded_snapshot_rejected_without_enqueuing_or_success_claim(self):
        sink=PassiveSink(self.root/'bounded','synthetic_fixture')
        self.assertFalse(sink.emit(dict(event='SIMULATED',_arrays={'large':np.zeros((17*1024**2,),np.uint8)})))
        phase=PhaseJournal('synthetic_fixture','SIMULATED',lambda e:True).snapshot()
        result=sink.close(phase,'passive_observer_loss')
        self.assertEqual(result['observer']['observer_dropped'],1);self.assertFalse(result['evidence_integrity_complete'])

    def test_background_writer_error_requests_recording_stop(self):
        rt,m,_=self.runtime_owner(sink_factory=PassiveSink);self.start(rt,m,n=3)
        original=rt.sink.writer.write
        def write(name,data):
            if 'SIMULATED_io_failure' in name:raise IOError('SIMULATED disk failure')
            return original(name,data)
        rt.sink.writer.write=write
        rt.emit(dict(event='SIMULATED_io_failure',_blobs={'SIMULATED_io_failure':b'test'}))
        rt.sink.queue.join();result=self.finish(rt,m)
        self.assertEqual(rt.stop_reason,'passive_writer_failure');self.assertFalse(result['capture_accepted'])
        self.assertEqual(result['writer']['event_errors'],1);self.assertTrue(result['all_writer_events_accounted'])
        self.assertEqual(m.pipeline.index,0)
