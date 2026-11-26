import contextlib
import copy
import io
import json
from fixtures import fixture, messages
from frames import ContractError, PLANES
from live_once import confirmed_budget, main
from transport import ExactJoiner, RGBBudgetWindow
from common import Case


class TransportAndCLI(Case):
    def test_all_seven_streams_bind_and_count_without_silent_loss(self):
        s = self.session(); e = fixture(); j = ExactJoiner(s, source_kind='synthetic_fixture')
        meta = copy.deepcopy(e['upstream_metadata']); meta['recording_owner_evidence'] = e['owner_evidence']
        j.push('metadata', json.dumps(meta))
        for n, msg in messages(e).items(): j.push(n, msg)
        j.close(); r = s.close()
        self.assertEqual(r['counts']['transport_messages'], 7)
        self.assertEqual(r['counts']['written'], 1)
        self.assertTrue(r['observer_capture_complete'])

    def test_incomplete_join_eviction_and_duplicate_stream_reported(self):
        s = self.session(); j = ExactJoiner(s, capacity=1, source_kind='synthetic_fixture')
        m0, m1 = messages(fixture()), messages(fixture(1))
        j.push('rgb', m0['rgb']); self.assertFalse(j.push('rgb', m0['rgb']))
        j.push('rgb', m1['rgb']); j.close(); r = s.close()
        self.assertEqual(r['counts']['transport_evictions'], 1)
        self.assertEqual(r['counts']['incomplete_joins'], 2)
        self.assertFalse(r['observer_capture_complete'])

    def test_same_stamp_wrong_optical_frame_refused(self):
        s = self.session(); j = ExactJoiner(s, source_kind='synthetic_fixture'); e = fixture()
        j.push('metadata', json.dumps(e['upstream_metadata'])); ms = messages(e)
        ms['depth_native'].header.frame_id = 'camera_link'
        for n in PLANES: j.push(n, ms[n])
        j.close(); r = s.close(); self.assertEqual(r['counts']['written'], 0)
        self.assertIn('same_pair_transport_validation_failed', r['issues'])

    def test_30_150_budget_is_pending_and_stops_before_ROS_import(self):
        with self.assertRaisesRegex(ValueError, 'pending'):
            confirmed_budget(__import__('pathlib').Path(__file__).resolve().parents[1]/'capture_plan.json')
        with contextlib.redirect_stderr(io.StringIO()) as err:
            self.assertEqual(main([]), 78)
        self.assertIn('budget pending', err.getvalue())

    def test_even_confirmed_fixture_budget_requires_authorization(self):
        p = self.root/'confirmed_fixture_budget.json'
        p.write_text(json.dumps({'confirmation': 'confirmed', 'warmup_pairs': 1, 'analysis_pairs': 2}))
        with contextlib.redirect_stderr(io.StringIO()) as err:
            self.assertEqual(main(['--plan', str(p)]), 78)
        self.assertIn('explicit authorization', err.getvalue())

    def test_pending_plan_prints_without_ROS_or_any_recording(self):
        with contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(main(['--print-plan']), 0)
        self.assertEqual(json.loads(out.getvalue())['confirmation'], 'pending')

    def test_budget_is_first_RGB_events_not_later_complete_or_good_frames(self):
        w = RGBBudgetWindow(2)
        self.assertTrue(w.receive_rgb(101)); self.assertTrue(w.receive_rgb(102))
        self.assertFalse(w.receive_rgb(103))
        self.assertFalse(w.finished({102,103}))
        self.assertTrue(w.finished({101,102}))
        self.assertEqual(w.indices, {101:0,102:1})

    def test_out_of_order_join_does_not_change_warmup_labels(self):
        s = self.session(confirmed_budget={'confirmation':'confirmed','warmup_pairs':1,'analysis_pairs':1})
        e1, e0 = fixture(1), fixture(0)
        e1['source_input_index'] = 1; e0['source_input_index'] = 0
        self.assertTrue(s.submit(e1)); s.q.join(); self.assertTrue(s.submit(e0)); s.close()
        index = json.loads((s.root/'frames_index.json').read_text())
        phases = [json.loads((s.root/r['folder']/'record.json').read_text())['budget_phase_label'] for r in index]
        self.assertEqual(phases, ['analysis','warmup'])

    def test_duplicate_RGB_not_replaced_by_an_easier_later_frame(self):
        w = RGBBudgetWindow(2); w.receive_rgb(101); w.receive_rgb(101)
        self.assertEqual(w.duplicate_events,1); self.assertFalse(w.receive_rgb(102))

    def test_offline_guard_refuses_writes_outside_worker_root(self):
        from pathlib import Path
        p = Path(__file__).resolve().parents[1]/'FORBIDDEN_WORKER_WRITE_PROBE.txt'
        with self.assertRaises(PermissionError): p.write_text('guard must refuse before creating this new probe')
        self.assertFalse(p.exists())
