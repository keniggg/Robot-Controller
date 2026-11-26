import ast
import copy
import importlib
import threading
from types import SimpleNamespace
import numpy as np
from passive_common import PassiveCase, HERE, VISION, owner_module, base_module


class Defaults(PassiveCase):
    def test_disabled_bootstrap_returns_before_loading_or_IO(self):
        bootstrap=importlib.import_module('alicia_flexible_grasp.vision.passive_bootstrap')
        before=set(threading.enumerate())
        self.assertIsNone(bootstrap.create_runtime({'enabled':False,'adapter_root':'/NOT_PRESENT'},None,None))
        self.assertEqual(set(threading.enumerate()),before)

    def test_disabled_factory_returns_original_class_without_start(self):
        owner=owner_module.make_manager(dict(width=4,height=3,fps=15))
        self.assertIs(type(owner),base_module.RealSenseManager)
        self.assertIsNone(owner.pipeline);self.assertIsNone(owner.rs)

    def test_original_read_algorithm_AST_is_unchanged(self):
        rel='src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/realsense_manager.py'
        def method(root):
            tree=ast.parse((root/rel).read_text())
            cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='RealSenseManager')
            return ast.dump(next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='read'),include_attributes=False)
        self.assertEqual(method(HERE/'production_baseline'),method(HERE/'candidate_ws'))

    def test_observed_and_original_paths_preserve_pixels_and_gate_calls(self):
        rt,a,_=self.runtime_owner();_,b,_=self.runtime_owner(observed=False)
        self.start(rt,a,n=3)
        for i in range(2):
            ac,az=a.read();bc,bz=b.read()
            np.testing.assert_array_equal(ac,bc);np.testing.assert_array_equal(az,bz)
        self.assertEqual(a.provider_calls,b.provider_calls);self.assertEqual(a.provider_calls,2)
        self.assertEqual(rt.journal.counts['source_complete'],2)

    def test_passive_exception_cannot_replace_original_read_exception(self):
        rt,m,_=self.runtime_owner();m.pipeline.fail=True
        original=m.pipeline.wait_for_frames
        error=ValueError('SIMULATED original identity')
        def fail():raise error
        m.pipeline.wait_for_frames=fail
        class Bad:
            def __getattr__(self,name):
                def broken(*a,**k):raise RuntimeError('SIMULATED observer failure')
                return broken
        m._passive_observer=Bad()
        with self.assertRaises(ValueError) as caught:m.read()
        self.assertIs(caught.exception,error)

    def test_per_read_status_is_not_configuration_drift_but_geometry_is(self):
        rt,m,_=self.runtime_owner();self.start(rt,m,n=3)
        m.read();m.runtime_profile['stationary_temporal']={'active':True,'SIMULATED':1}
        m.read();self.assertEqual(rt.journal.counts['source_complete'],2)
        m.runtime_profile['color_intrinsics']['fx']+=1
        m.read();self.assertEqual(rt.journal.counts['source_started'],2)
        self.assertEqual(rt.stop_reason,'configuration_or_profile_changed')
