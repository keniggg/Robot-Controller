"""Compile the paired companion and compare its offset encoding with zero mj_step calls."""
import os,sys,json,hashlib,importlib.util
from pathlib import Path
os.environ['MUJOCO_GL']='disable';os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import numpy as np
R=Path('/home/zhuyupei/alicia_wa_full');W=R/'.worktrees/protocol-v3-upgrade';P=Path(__file__).resolve().parent;S=W/'.runtime/candidate_simulation_current_assembly_20261124_a01';OLD=W/'.runtime/candidate_simulation'
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();read=lambda p:json.loads(Path(p).read_text())
def load(p,n):
 s=importlib.util.spec_from_file_location(n,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
wrapper=load(S/'run_candidate.py','approved_pair_simulation');pins=wrapper.verify_pins();engine=wrapper.load_engine(pins);import mujoco as mj
steps=[0]
def forbidden(*a,**k):steps[0]+=1;raise RuntimeError('mj_step forbidden in this qualification')
mj.mj_step=forbidden
out=Path(sys.argv[1]);wrapper.storage_guard(out);out.mkdir(parents=True,exist_ok=False);runtime=out/'loaded_candidate.xml';runtime.write_bytes(Path(pins['model_xml']).read_bytes());backend,report=wrapper.build_backend(engine,pins,runtime)
a=mj.MjModel.from_xml_path(str(OLD/'candidate_absolute_meshdir.xml'));b=mj.MjModel.from_xml_path(str(S/'candidate_absolute_meshdir.xml'));da=mj.MjData(a);db=mj.MjData(b)
for key in ['body_mass','body_inertia','jnt_range','dof_damping','geom_friction','actuator_gainprm','actuator_biasprm','eq_solref','eq_solimp']:np.testing.assert_array_equal(getattr(a,key),getattr(b,key))
assert a.opt.timestep==b.opt.timestep and a.opt.gravity.tolist()==b.opt.gravity.tolist()
training=read(R/'.runtime/handeye_current_wide_rigid_20261124_a01/FROZEN_PLAN.json');qq=[np.array(r['q_rad']) for r in training['training']+training['heldout']];rng=np.random.RandomState(2481);qq += [rng.uniform(-1.2,1.2,6) for _ in range(100)]
candidate=read(R/'.runtime/handeye_current_wide_joint_20261124_a01/candidate_frozen.json');offset=np.radians(candidate['effective_offsets_deg']);errors=[]
ai=[mj.mj_name2id(a,mj.mjtObj.mjOBJ_JOINT,'Joint%d'%i) for i in range(1,7)];bi=[mj.mj_name2id(b,mj.mjtObj.mjOBJ_JOINT,'Joint%d'%i) for i in range(1,7)];bodya=mj.mj_name2id(a,mj.mjtObj.mjOBJ_BODY,'Link6');bodyb=mj.mj_name2id(b,mj.mjtObj.mjOBJ_BODY,'Link6')
for q in qq:
 for k in range(6):da.qpos[a.jnt_qposadr[ai[k]]]=q[k]+offset[k];db.qpos[b.jnt_qposadr[bi[k]]]=q[k]
 mj.mj_forward(a,da);mj.mj_forward(b,db);errors.append(max(float(np.max(abs(da.xpos[bodya]-db.xpos[bodyb]))),float(np.max(abs(da.xmat[bodya]-db.xmat[bodyb])))))
assert max(errors)<1e-12 and steps[0]==0
result=dict(scope='Compilation, original backend/gripper contract and differential offset equivalence only. Legacy absolute URDF/MJCF frame/TCP differences are preserved; not a grasp verdict.',sample_count=len(qq),maximum_element_difference=max(errors),physics_steps=steps[0],all_physics_fields_checked_equal=True,original_compilation=report,bindings={str(p):sha(p) for p in [S/'run_candidate.py',S/'pins.json',Path(pins['model_xml']),Path(__file__)]})
with (out/'qualification.json').open('x') as f:json.dump(result,f,indent=2,ensure_ascii=False,allow_nan=False)
with (P/'SIMULATION_QUALIFICATION.json').open('x') as f:json.dump({'path':str(out/'qualification.json'),'sha256':sha(out/'qualification.json')},f,indent=2)
print('PASS',len(qq),'differential FK cases, max',max(errors),'mj_step calls',steps[0]);print('PATH',out/'qualification.json')
