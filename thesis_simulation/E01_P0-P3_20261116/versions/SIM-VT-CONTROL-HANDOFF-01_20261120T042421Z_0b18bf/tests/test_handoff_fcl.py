"""Narrow synthetic qualification tests. No native process or dynamics is run."""
import importlib.util
import json
from pathlib import Path
import tempfile
import time
import unittest

SRC=Path(__file__).resolve().parents[1]/'source/worktree/simulation_validation/handoff_fcl.py'
spec=importlib.util.spec_from_file_location('handoff_fcl',SRC)
f=importlib.util.module_from_spec(spec)
spec.loader.exec_module(f)


class Tests(unittest.TestCase):
    def world(self,target_z=.00588577111949851):
        o=[dict(id=k,type='box',size=s,transform=f.transform(*xyz)) for k,(s,xyz) in f.FIXED.items()]
        o.append(dict(id='diagnostic_target',type='box',size=[.0784,.02571,.0125],transform=f.transform(-.10774454,-.35981311,target_z)))
        return o

    def test_exact_mount_unknown_obstacle(self):
        w=self.world()
        w[1]['id']='another_support'
        with self.assertRaises(ValueError):
            f.current_world(w)

    def test_fixed_mount_tiny_change_rejected(self):
        w=self.world()
        w[0]['transform'][11]+=1e-14
        with self.assertRaisesRegex(ValueError,'not fixed'):
            f.current_world(w)

    def test_actual_target_may_continue_while_geometry_stays_fixed(self):
        for z in (.00588577111949851,.00588):
            self.assertEqual(f.current_world(self.world(z))['diagnostic_target']['transform'][11],z)

    def test_exact_binary_boundary(self):
        self.assertTrue(f.vec_exact([.02500044422391421],[.02500044422391421]))
        self.assertFalse(f.vec_exact([.02500044422391421],[.025]))
        self.assertFalse(f.vec_exact([0.],[-0.]))

    def test_stop_before_time_or_out_of_order(self):
        h=f.HandoffFCL.__new__(f.HandoffFCL);h.labels={}
        with self.assertRaisesRegex(ValueError,'schedule'):
            h.check('mid',628,.0,'unused',{},[],time.monotonic()+1)
        with self.assertRaisesRegex(ValueError,'time discontinuity'):
            h.check('start',128,.0,'unused',{},[],time.monotonic()+1)

    def test_no_extra_native_check_for_same_mid_end_state(self):
        h=f.HandoffFCL.__new__(f.HandoffFCL);h.labels={'start':128,'mid':628}
        q=[0.]*15; vector=[0.]*146; q[8:11]=[-.10774454,-.35981311,.00588577111949851]
        reference=[0.]*6+[-.025,.025]; v=[0.]*14
        vector[1:16]=q; vector[16:30]=v; vector[44:52]=reference
        t=f.T_OLD
        for _ in range(500):t+=.002
        vector[0]=t
        world=self.world()
        h.run_id='SIM-VT-CONTROL-HANDOFF-01_test';h.source_run_id=f.RUN
        joints={name:q[i] for i,name in enumerate(f.NAMES)}
        cp=dict(state=vector,qpos=q,qvel=v,ctrl=reference,world_objects=world,robot_named_qpos=joints,
                model_sha256=f.MODEL,run_id=h.run_id,source_run_id=f.RUN,source_step=628,step=500,
                simulation_time_s=t,state_spec=8191)
        h.source_state={'ctrl':reference,'state_spec':8191}
        h.index={628:dict(status='PASS',query_count=1,checkpoint_state_vector=vector,objects=world)}
        with tempfile.TemporaryDirectory() as tmp:
            h.out=h.root=Path(tmp)
            p=h.out/'snap.json';p.write_text(json.dumps(cp))
            receipt=h.check('end',628,t,p,joints,world,time.monotonic()+1)
            self.assertEqual(receipt['query_count'],0)
            self.assertTrue(receipt['reused_same_sample'])


if __name__=='__main__':
    unittest.main()
