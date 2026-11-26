import json
from fixtures import fixture
from recorder import RecordingError, RecordingSession, verify_session
from common import Case


class FileSealing(Case):
    def test_hash_manifest_seal_and_writer_shutdown(self):
        s = self.session(); s.submit(fixture()); summary = s.close()
        r = verify_session(s.root)
        self.assertTrue(r['passed']); self.assertTrue(r['writer_stopped'])
        self.assertEqual(summary['file_seal_status'], 'verified_closed')
        self.assertFalse(s.worker.is_alive())

    def test_tampered_payload_detected(self):
        s = self.session(); s.submit(fixture()); s.close()
        row = json.loads((s.root/'frames_index.json').read_text())[0]
        p = s.root/row['folder']/'depth_native.npy'
        b = bytearray(p.read_bytes()); b[-1] ^= 1; p.write_bytes(b)
        with self.assertRaises(RecordingError): verify_session(s.root)

    def test_unlisted_or_missing_payload_detected(self):
        s = self.session(); s.submit(fixture()); s.close()
        (s.root/'unlisted.txt').write_text('extra')
        with self.assertRaises(RecordingError): verify_session(s.root)

    def test_writer_failure_is_retained_and_no_success_seal(self):
        def fail(index, frame): raise OSError('SIMULATED disk failure')
        s = self.session(before_frame_write=fail); s.submit(fixture())
        with self.assertRaises(RecordingError): s.close()
        self.assertTrue((s.root/'FAILED.json').is_file())
        self.assertFalse((s.root/'SEALED.json').exists())
        self.assertIn('writer_failure', (s.root/'events.jsonl').read_text())

    def test_never_overwrite_existing_or_mutate_seal_on_late_input(self):
        s = self.session(); s.submit(fixture()); s.close()
        before = (s.root/'manifest.json').read_bytes()
        with self.assertRaises(RecordingError): s.submit(fixture(1))
        with self.assertRaises(FileExistsError): RecordingSession(s.root, 'synthetic_fixture')
        self.assertEqual((s.root/'manifest.json').read_bytes(), before)

    def test_producer_journal_document_is_in_seal_and_reserved_paths_rejected(self):
        s = self.session(); s.attach_document('producer_journal.json',b'{"source_kind":"synthetic_fixture"}\n')
        for name in ('summary.json','..','../escape.json'):
            with self.assertRaises(ValueError): s.attach_document(name,b'{}')
        s.submit(fixture()); s.close()
        manifest = json.loads((s.root/'manifest.json').read_text())
        self.assertIn('producer_journal.json',manifest['files'])
