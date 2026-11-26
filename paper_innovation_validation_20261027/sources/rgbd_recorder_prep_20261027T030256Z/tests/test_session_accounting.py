import json
from fixtures import fixture
from frames import ContractError
from producer_events import ProducerJournal
from common import Case


class Accounting(Case):
    def test_every_input_has_one_terminal_disposition(self):
        s = self.session(capacity=4)
        self.assertTrue(s.submit(fixture(0)))
        self.assertFalse(s.submit(fixture(0)))
        bad = fixture(1); bad['arrays'].pop('depth_native')
        self.assertFalse(s.submit(bad))
        s.q.join()
        self.assertTrue(s.submit(fixture(2)))
        r = s.close()
        self.assertTrue(r['all_observed_inputs_accounted'])
        self.assertEqual(r['counts']['observer_input_events'], 4)
        self.assertEqual(r['counts']['written'], 2)
        self.assertEqual(r['counts']['duplicate_rejected'], 1)
        self.assertEqual(r['counts']['validation_rejected'], 1)
        self.assertFalse(r['observer_capture_complete'])

    def test_queue_overflow_explicit_and_cannot_become_complete(self):
        s = self.session(capacity=1, start_worker=False)
        self.assertTrue(s.submit(fixture(0)))
        self.assertFalse(s.submit(fixture(1)))
        r = s.close()
        self.assertEqual(r['counts']['queue_overflow_dropped'], 1)
        self.assertEqual(r['counts']['written'], 1)
        self.assertFalse(r['observer_capture_complete'])
        self.assertIn('queue_overflow_dropped', (s.root/'events.jsonl').read_text())

    def test_source_counts_never_inferred_from_writer_counts(self):
        s = self.session(); s.submit(fixture()); r = s.close()
        self.assertEqual(r['upstream_counts']['status'], 'unknown')
        self.assertIsNone(r['upstream_counts']['value'])
        self.assertEqual(r['source_sequence_complete']['status'], 'unknown')

    def test_source_counter_contract_and_synthetic_label(self):
        s = self.session(); s.submit(fixture())
        counts = dict(source_kind='synthetic_fixture', inputs=2, accepted=1, rejected=1,
                      filter_processed=1, published=1, publication_dropped=0)
        r = s.close(counts)
        self.assertEqual(r['upstream_counts']['status'], 'supplied_fixture_counts')
        self.assertFalse(r['physical_accuracy_verified'])

    def test_bad_source_count_partition_is_reported(self):
        s = self.session(); s.submit(fixture())
        r = s.close(dict(source_kind='synthetic_fixture', inputs=3, accepted=2, rejected=2,
                        filter_processed=2, published=2, publication_dropped=0))
        self.assertIn('source_counter_contract_invalid', r['issues'])

    def test_target_mismatch_recorded_without_changing_old_condition(self):
        s = self.session(expected_condition={'mode': 'unknown', 'preset': 'high_accuracy'})
        s.submit(fixture(mode='carton', preset='saved_baseline'))
        r = s.close(); self.assertEqual(r['counts']['condition_mismatches'], 1)
        self.assertEqual(self.read_record(s)['actual_profile']['value']['mode_depth_preset']['mode'], 'carton')

    def test_malformed_envelope_counted_as_rejection(self):
        s = self.session(); self.assertFalse(s.submit({'upstream_metadata': 'bad'}))
        r = s.close(); self.assertEqual(r['counts']['validation_rejected'], 1)
        self.assertTrue(r['all_observed_inputs_accounted'])

    def test_producer_journal_includes_rejected_error_and_publication_drop(self):
        j = ProducerJournal('synthetic_fixture', 'SIMULATED_owner', 3)
        for seq, outcome, publication in [(0,'accepted','published'),(1,'rejected','not_applicable'),
                                          (2,'read_error','not_applicable'),(3,'accepted','dropped')]:
            j.observe(dict(source_kind='synthetic_fixture', owner_id='SIMULATED_owner', epoch=3,
                input_seq=seq, read_id='SIMULATED_%s'%seq, outcome=outcome,
                publication_outcome=publication, filter_processed=outcome=='accepted',
                capture_id=fixture(seq)['upstream_metadata']['capture_id'] if outcome=='accepted' else None))
        r = j.finish(); c = r['counts']
        self.assertEqual((c['inputs'],c['accepted'],c['rejected'],c['read_errors'],c['publication_dropped']), (4,2,2,1,1))
        self.assertIsNone(c['complete_input_pixels_saved'])
        self.assertFalse(c['precise_filter_replay_verified'])

    def test_producer_gap_unknown_and_capacity_never_silent(self):
        j = ProducerJournal('synthetic_fixture', 'SIMULATED_owner', 3, max_events=2)
        for seq in (3,5):
            j.observe(dict(source_kind='synthetic_fixture', owner_id='SIMULATED_owner', epoch=3,
                input_seq=seq, read_id='SIMULATED_%s'%seq, outcome='rejected',
                publication_outcome='not_applicable', filter_processed=False))
        with self.assertRaisesRegex(ContractError,'full'):
            j.observe({})
        r = j.finish(); self.assertEqual(r['counts']['sequence_gaps'], [{'previous':3,'current':5}])

    def test_producer_owner_or_impossible_stage_mismatch_refused(self):
        j = ProducerJournal('synthetic_fixture', 'SIMULATED_owner', 3)
        e = dict(source_kind='synthetic_fixture', owner_id='wrong', epoch=3, input_seq=0,
                 read_id='SIMULATED_0', outcome='rejected', publication_outcome='not_applicable', filter_processed=False)
        with self.assertRaises(ContractError): j.observe(e)
        e.update(owner_id='SIMULATED_owner', publication_outcome='published')
        with self.assertRaises(ContractError): j.observe(e)
