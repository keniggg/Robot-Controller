"""Private MuJoCo 3.2.3 readback. No simulation worker, publisher or control writer."""
import ctypes, hashlib, json, os, runpy, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
PARENT = ROOT.parent/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04'
OUT = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def value_hash(arr):
    return hashlib.sha256(arr.astype('<f8',copy=False).tobytes(order='C')).hexdigest()
assert sys.flags.isolated and sys.flags.no_site and Path.cwd()==OUT
guard = PARENT/'finger_certificate/native_platform/simulation_validation/child_bootstrap.py'
locked = json.loads((PARENT/'restore_design/locked_inputs.json').read_bytes())['inputs']
for key in ('runtime_configuration','runtime___init__.py','runtime_libmujoco.so.3.2.3'):
    assert sha(Path(locked[key]['path']))==locked[key]['sha256']
entries = (PARENT/'SHA256SUMS').read_text().splitlines()
assert sha(guard)+'  '+guard.relative_to(PARENT).as_posix() in entries
runpy.run_path(str(guard))['install_seccomp']()
cfg=json.loads(Path(locked['runtime_configuration']['path']).read_bytes())
sys.path[:0]=[cfg['mujoco_path'],cfg['python_user_site'],'/usr/lib/python3/dist-packages']
import mujoco as mj
import numpy as np
assert mj.__version__=='3.2.3'
lib=ctypes.CDLL(locked['runtime_libmujoco.so.3.2.3']['path'])
assert lib.mjp_pluginCount()==0
callbacks=['control','passive','act_dyn','act_gain','act_bias','sensor','contactfilter','time']
assert all(getattr(mj,'get_mjcb_'+name)() is None and ctypes.c_void_p.in_dll(lib,'mjcb_'+name).value is None for name in callbacks)
blocked=[]
def prohibit(*a,**k):
    blocked.append('forbidden function attempted')
    raise RuntimeError(blocked[-1])
for name in ['mj_step','mj_step1','mj_step2','mj_Euler','mj_RungeKutta','mj_implicit','mj_setState','mj_forward','mj_forwardSkip']:
    if hasattr(mj,name): setattr(mj,name,prohibit)
xml=ROOT/'models/stop_bench/model.xml'
model=mj.MjModel.from_xml_path(str(xml))
a,b=mj.MjData(model),mj.MjData(model)
assert model.nu==8 and model.nplugin==0 and not any(np.shares_memory(getattr(a,k),getattr(b,k)) for k in ['qpos','qvel','ctrl','qacc_warmstart'])
spec=int(mj.mjtState.mjSTATE_INTEGRATION)
def state(d):
    v=np.empty(mj.mj_stateSize(model,spec))
    mj.mj_getState(model,d,v,spec)
    return v
initial=state(a)
before=value_hash(initial)
ctrl=a.ctrl.copy()
assert np.all(ctrl==0)
mj.mj_kinematics(model,a)
axes=[]
for i in range(8):
    j=int(model.actuator_trnid[i,0])
    axes.append(dict(actuator_id=i, name=mj.mj_id2name(model,mj.mjtObj.mjOBJ_ACTUATOR,i),
        joint=mj.mj_id2name(model,mj.mjtObj.mjOBJ_JOINT,j),
        q=float(a.qpos[model.jnt_qposadr[j]]),dq=float(a.qvel[model.jnt_dofadr[j]]),ctrl=float(ctrl[i])))
assert before==value_hash(state(a))==value_hash(state(b)) and np.array_equal(ctrl,a.ctrl)
ns={n:[os.environ['HOST_NS_'+n], os.readlink('/proc/self/ns/'+n)] for n in ('net','pid','mnt')}
assert all(x!=y for x,y in ns.values())
dev=sorted(p.name for p in Path('/dev').iterdir())
assert not any(x.startswith(('ttyUSB','ttyACM','video','alicia','hidraw','dri','bus')) for x in dev)
modules=['rospy','roscpp','roslaunch','rclpy','serial','pyrealsense2','simulation_validation.a_physics_worker']
assert not any(k in sys.modules for k in modules)
status={k:v.strip() for k,v in (line.split(':',1) for line in Path('/proc/self/status').read_text().splitlines() if ':' in line)}
assert int(status['CapEff'],16)==0 and status['Seccomp']=='2' and status['NoNewPrivs']=='1'
assert os.statvfs(str(xml)).f_flag & os.ST_RDONLY and not blocked and float(a.time)==0.
report=dict(status='PASS', evidence='private zero-integration inspection', runtime=mj.__version__,model_path=str(xml), model_sha256=sha(xml),
    inputs_sha256={k:locked[k]['sha256'] for k in ('runtime_configuration','runtime___init__.py','runtime_libmujoco.so.3.2.3')},seccomp_source_sha256=sha(guard),
    state_spec=spec,state_length=len(initial),state_sha256_before=before,state_sha256_after=value_hash(state(a)),ctrl_sha256=value_hash(ctrl),
    independent_data_blocks=2,shared_mutable_arrays=False,source_step=0,sim_time_s=float(a.time),static_fk_calls=1,
    devices=dev,namespaces=ns,callbacks_all_null=callbacks,axes=axes,xml_readonly=True,forbidden_attempts=blocked,seccomp=status['Seccomp'],
    mj_steps=0,physical_trials=0,actuator_dispatch=0,ctrl_writes=0,hardware=0,RGBD=0,YOLO=0)
(OUT/'probe.json').write_text(json.dumps(report,indent=2))
print('Zero-step private inspection',report['state_sha256_after'])
