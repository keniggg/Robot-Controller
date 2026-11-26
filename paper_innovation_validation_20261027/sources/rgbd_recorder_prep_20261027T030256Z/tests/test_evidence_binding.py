import json
from frames import ContractError, prepare
from fixtures import fixture
from common import Case


class EvidenceBinding(Case):
    def test_raw_advanced_text_kept_with_its_own_hash(self):
        e = fixture(); f = prepare(e); a = f['record']['advanced_parameters']
        raw = e['owner_evidence']['advanced_json_text'].encode()
        self.assertEqual(f['source_documents']['advanced_parameters.original.json'], raw)
        self.assertEqual(a['status'], 'recorded')
        self.assertNotEqual(a['raw_sha256'], a['semantic_sha256'])
        self.assertEqual(f['record']['filter_state']['epoch']['value'], 3)

    def test_absent_fields_are_unknown_not_zero_false_or_cold(self):
        f = prepare(fixture(with_evidence=False))['record']
        for key in ('owner_id', 'epoch', 'reset_reason', 'initial_history_state'):
            self.assertEqual(f['filter_state'][key]['status'], 'unknown')
            self.assertIsNone(f['filter_state'][key]['value'])
        self.assertEqual(f['advanced_parameters']['status'], 'unknown')

    def test_cross_capture_owner_or_advanced_evidence_refused(self):
        for key in ('capture_id', 'source_stamp_ns', 'epoch', 'source_kind'):
            e = fixture()
            e['owner_evidence'][key] = -1 if key in ('epoch', 'source_stamp_ns') else 'incorrect'
            with self.assertRaises(ContractError): prepare(e)

    def test_sdk_frame_numbers_must_bind_evidence(self):
        e = fixture(); e['owner_evidence']['device_frame_numbers']['depth'] += 1
        with self.assertRaises(ContractError): prepare(e)

    def test_invalid_advanced_JSON_not_silently_normalized(self):
        for text in ('{}', '{"parameters":{},"parameters":{}}', '{"parameters":{"x":NaN}}', 'not json'):
            e = fixture(); e['owner_evidence']['advanced_json_text'] = text
            with self.assertRaises(ContractError): prepare(e)

    def test_async_configuration_kept_separate_from_same_read(self):
        e = fixture(with_evidence=False); e['configured_values'] = {'fps': 30}
        r = prepare(e)['record']
        self.assertIn('configuration only', r['configured_values']['provenance'])
        self.assertEqual(r['owner_configuration']['status'], 'unknown')
