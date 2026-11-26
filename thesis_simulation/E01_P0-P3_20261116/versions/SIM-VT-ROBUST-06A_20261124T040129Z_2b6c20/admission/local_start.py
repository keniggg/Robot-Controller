"""Bind the exact q/r/v/time definition before admission. No native control writer or step.
Pose is set in a disposable dynamics-free MjData only. Desired nonzero servo references
are staged in a file, distinct from the live read-only zero control buffer.
"""
import hashlib,json,os,runpy,sys
from pathlib import Path
R=Path(__file__).resolve().parents[1]
P=R.parent/'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
z=runpy.run_path(str(P/'source/private_probe.py'))
mj,m,live,other,out,np=z['mj'],z['model'],z['a'],z['b'],z['OUT'],z['np']
sys.path.insert(0,str(P/'source'))
from bench_clearance import BenchClearance
from measurement_geometry import ModelGeometry
identity=json.loads((R/'audit/frozen_identity.json').read_bytes())
q=np.array(identity['reference_q8'])
path=R/'bench_trajectory/bench_path.npz'
with np.load(path,allow_pickle=False) as arc:assert np.array_equal(q,arc['ref'][0])
names=('Joint1','Joint2','Joint3','Joint4','Joint5','Joint6','left_finger','right_finger')
ids=[mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,n) for n in names]
assert ids==list(range(8))
before=z['state'](live)
live.qpos[m.jnt_qposadr[ids]]=q
mj.mj_kinematics(m,live)
actual=z['state'](live)
assert np.array_equal(live.qpos,q) and not np.any(live.qvel) and not np.any(live.ctrl) and live.time==0.
clear=BenchClearance(mj,m,out)
result,rows=clear.read(live,0)
clear.close()
assert result['count']==85 and not result['overlapping_pairs']
(out/'static_pairs.json').write_text(json.dumps(rows,indent=2))
src=mj.mjtState
spec=int(src.mjSTATE_INTEGRATION)
offset=mj.mj_stateSize(m,spec & (int(src.mjSTATE_CTRL)-1))
n=mj.mj_stateSize(m,int(src.mjSTATE_CTRL));assert n==8 and np.array_equal(actual[offset:offset+n],live.ctrl)
intended=actual.copy()
intended[offset:offset+n]=q
np.savez_compressed(out/'start_vectors.npz',native_static_q_with_ctrl_zero=actual,intended_initial_state=intended,r8=q)
assert np.array_equal(actual,z['state'](live)) and np.array_equal(before,z['state'](other))
data=dict(status='PASS',scope='local reference static identity and entirely offline initial definition',
   model_hash=identity['model_hash'],scene_hash=identity['scene_hash'],path_hash=hashlib.sha256(path.read_bytes()).hexdigest(),
   q8=q.tolist(),v8=live.qvel.tolist(),proposed_r8=q.tolist(),live_ctrl8=live.ctrl.tolist(),source_step=0,sim_s=live.time,
   vector_length=len(actual),state_spec=spec,ctrl_offset=offset,ctrl_length=n,source_state_hash=z['value_hash'](intended),
   actual_private_state_hash=z['value_hash'](actual),intended_state_installed=False,native_minimum_m=result['minimum_m'],native_closest_pair=result['pair'],
   complete_pair_count=result['count'],overlap_count=0,control_writes=0,steps=0,dispatches=0)
(out/'local_start.json').write_text(json.dumps(data,indent=2))
