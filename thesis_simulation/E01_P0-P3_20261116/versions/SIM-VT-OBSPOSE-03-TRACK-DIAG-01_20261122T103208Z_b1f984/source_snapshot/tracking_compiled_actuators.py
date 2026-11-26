"""Read the native compiled transmission/servo parameters from the exact model; no MjData or simulation step."""
import json,sys,hashlib
from pathlib import Path
D=Path(__file__).resolve().parents[1];P=D.parent/"SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228"
M=D.parent/"SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877"
cfg=json.loads((M/"configs/observation_vision.json").read_bytes())
sys.path[:0]=[cfg["opengl_path"],cfg["mujoco_path"],cfg["python_user_site"]]
import mujoco as mj
path=Path(json.loads((P/"plans/contract_formal_001.json").read_bytes())["files"]["model"]["path"])
assert mj.__version__==cfg["mujoco_version"] and hashlib.sha256(path.read_bytes()).hexdigest()==cfg["model_sha256"]
m=mj.MjModel.from_xml_path(str(path));rows=[]
for i in range(m.nu):
    act=m.actuator(i);jid=int(m.actuator_trnid[i,0]);jd=int(m.jnt_dofadr[jid]);gt=mj.mjtGain(int(m.actuator_gaintype[i])).name;bt=mj.mjtBias(int(m.actuator_biastype[i])).name;dy=mj.mjtDyn(int(m.actuator_dyntype[i])).name
    row=dict(name=act.name,joint=m.joint(jid).name,i=i,gain_type=gt,bias_type=bt,dyn_type=dy,gear=m.actuator_gear[i].tolist(),kp=m.actuator_gainprm[i,0],bias=m.actuator_biasprm[i,:3].tolist(),
        kv=-m.actuator_biasprm[i,2],ctrlrange=m.actuator_ctrlrange[i].tolist(),forcerange=m.actuator_forcerange[i].tolist(),ctrl_limited=bool(m.actuator_ctrllimited[i]),
        force_limited=bool(m.actuator_forcelimited[i]),joint_actuator_force_range=m.jnt_actfrcrange[jid].tolist(),joint_range=m.jnt_range[jid].tolist(),
        dof_damping=m.dof_damping[jd],dof_armature=m.dof_armature[jd],force_unit="Nm" if i<6 else "N")
    assert row["bias"][:2]==[0.,-row["kp"]] and row["gear"]==[1.,0.,0.,0.,0.,0.] and row["ctrl_limited"] and row["force_limited"]
    rows.append(row)
out=dict(model_path=str(path),model_sha256=cfg["model_sha256"],mujoco_version=mj.__version__,compiled_nu=m.nu,compiled_na=m.na,dt=m.opt.timestep,
    integrator=mj.mjtIntegrator(int(m.opt.integrator)).name,gravity_m_s2=m.opt.gravity.tolist(),actuators=rows,integrations=0,origin="compiled fixed model and native actuator arrays")
with (D/"tracking/compiled_servo.json").open("x") as f:json.dump(out,f,indent=2);f.write("\n")
