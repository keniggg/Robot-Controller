import copy
import json
from pathlib import Path
from types import SimpleNamespace
from passive_common import PassiveCase, Message, camera_class


class Context(PassiveCase):
    def test_TF_feedback_and_continuous_commands_keep_raw_bytes_definitions(self):
        rt,m,_=self.runtime_owner();self.start(rt,m)
        for kind in ('tf','tf_static','sdk_command','accepted_feedback'):rt.context(kind,Message(kind=kind))
        rows=[e for e in rt.sink.events if e['event']=='continuous_context']
        self.assertEqual(len(rows),4)
        self.assertTrue(all(e['source_kind']=='synthetic_fixture' and e['_blobs'] for e in rows))
        self.assertEqual(rt.journal.counts['context_received'],4)
        for kind in ('tf','tf_static','sdk_command','accepted_feedback'):
            self.assertEqual(rt.journal.counts['context_'+kind+'_received'],1)

    def test_context_after_boundary_is_cached_without_mutating_closed_session(self):
        rt,m,_=self.runtime_owner();self.start(rt,m);self.complete_read(rt,m);self.finish(rt,m)
        count=len(rt.sink.events);rt.context('tf',Message())
        self.assertEqual(len(rt.sink.events),count);self.assertIn('tf',rt.last_context)

    def test_changed_command_stops_recorder_without_publishing_motion(self):
        rt,m,_=self.runtime_owner();rt.context('sdk_command',Message((0.,0.),'sdk_command'));self.start(rt,m)
        rt.context('sdk_command',Message((.1,0.),'sdk_command'))
        self.assertEqual(rt.stop_reason,'command_changed_during_fixed_view_recording')
        self.assertTrue(rt.boundary_requested)

    def test_existing_gate_callback_runs_exactly_once_even_if_it_raises(self):
        cls=camera_class(SimpleNamespace());node=object.__new__(cls);seen=[];recorded=[]
        def observe(kind,msg):seen.append(kind);raise ValueError('SIMULATED gate callback failure')
        node._stationary_window=SimpleNamespace(observe=observe)
        node._passive_observer=SimpleNamespace(context=lambda *a:recorded.append(a),observation_failed=lambda *a:None)
        with self.assertRaises(ValueError):node._observe_stationary('sdk',Message())
        self.assertEqual(seen,['sdk']);self.assertEqual(len(recorded),1)

    def test_context_and_calibration_copies_are_read_only_inputs(self):
        rt,m,_=self.runtime_owner();p=self.root/'SIMULATED_calibration.yaml';p.write_bytes(b'SIMULATED: true\n')
        before=p.read_bytes();calls=[]
        def get(name,default):
            calls.append(name);return {'calibration_file':str(p)} if name=='/handeye' else '<robot name="SIMULATED"/>'
        rt.ros=SimpleNamespace(get_param=get);self.start(rt,m)
        self.assertEqual(calls,['/handeye','/robot_description']);self.assertEqual(p.read_bytes(),before)
        self.assertTrue(any(e['event']=='calibration_copy' for e in rt.sink.events))

    def test_missing_required_live_context_is_unknown_not_synthesized(self):
        rt,m,_=self.runtime_owner();rt.kind='live_observer'
        with self.assertRaisesRegex(ValueError,'synthetic_fixture'):self.start(rt,m)
        self.assertEqual(m.mode_depth_preset.advanced.calls,0);self.assertIsNone(rt.sink)
