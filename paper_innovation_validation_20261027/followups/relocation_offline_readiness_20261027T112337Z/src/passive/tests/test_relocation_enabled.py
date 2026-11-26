"""Enabled branch is explicitly SIMULATED and externally guarded."""
import importlib
import json
from pathlib import Path

from passive_common import PassiveCase,Message,HERE
from passive_runtime import PassiveRuntime
from passive_sink import PassiveSink
from research_paths import MappingError


class EnabledBoundary(PassiveCase):
    def config(self):
        return dict(enabled=True,adapter_root=str(HERE),source_kind='synthetic_fixture',simulation_only=True,
            external_access_allowed=False,control_directory=str(self.root/'control'),output_root=str(self.root/'output'))

    def test_real_default_remains_disabled_and_has_only_new_output_paths(self):
        cfg=json.loads((HERE/'passive_recording.defaults.json').read_text())
        self.assertIs(cfg['enabled'],False)
        self.assertEqual(cfg['source_kind'],'live_observer')
        for key in ('control_directory','output_root'):Path(cfg[key]).relative_to(HERE.parents[1]/'runs/passive')

    def test_flipping_real_default_flag_does_not_authorize_real_branch(self):
        cfg=json.loads((HERE/'passive_recording.defaults.json').read_text());cfg['enabled']=True
        bootstrap=importlib.import_module('alicia_flexible_grasp.vision.passive_bootstrap')
        with self.assertRaisesRegex(MappingError,'synthetic_fixture'):bootstrap.create_runtime(cfg,{},None)

    def test_enabled_mock_bootstrap_constructs_no_device_or_writer(self):
        bootstrap=importlib.import_module('alicia_flexible_grasp.vision.passive_bootstrap')
        runtime=bootstrap.create_runtime(self.config(),{},None)
        self.assertIsInstance(runtime,PassiveRuntime);self.assertFalse(runtime.active);self.assertIsNone(runtime.sink)
        self.assertFalse((self.root/'control').exists());self.assertFalse((self.root/'output').exists())

    def test_wrong_adapter_root_is_not_import_fallback(self):
        cfg=self.config();cfg['adapter_root']=str(self.root)
        bootstrap=importlib.import_module('alicia_flexible_grasp.vision.passive_bootstrap')
        with self.assertRaisesRegex(ValueError,'adapter_root'):bootstrap.create_runtime(cfg,{},None)

    def test_software_capture_acceptance_does_not_verify_context_readiness(self):
        rt,owner,_=self.runtime_owner(sink_factory=PassiveSink);self.start(rt,owner)
        for kind in ('sdk_command','accepted_feedback','tf','tf_static'):rt.context(kind,Message(kind=kind))
        self.complete_read(rt,owner);result=self.finish(rt,owner)
        self.assertTrue(result['capture_accepted'])
        self.assertEqual(result['context_readiness']['status'],'unknown')
        self.assertIn('not TF',result['capture_accepted_scope'])
