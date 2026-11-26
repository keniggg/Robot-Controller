"""Offline joint-force balance at archived poses only. No stepping or control dispatch."""
from pathlib import Path
import csv,json,os,sys,site
D=Path(__file__).resolve().parents[1]; P=D.parent/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
cfg=json.loads((D.parent/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877/configs/observation_vision.json').read_text())
os.environ['MUJOCO_GL']='disable'
sys.path.insert(0,cfg['mujoco_path']);site.addsitedir(cfg['python_user_site'])
import mujoco as mj
import numpy as np
from parent_identity import h
def main():
    xml=P/'models/frozen_scene/model.xml';assert h(xml)==cfg['model_sha256'] and mj.__version__=='3.2.3'
    m=mj.MjModel.from_xml_path(str(xml));d=mj.MjData(m);g=mj.MjData(m)
    kp=m.actuator_gainprm[:6,0].copy();kv=-m.actuator_biasprm[:6,2].copy()
    assert np.array_equal(-m.actuator_biasprm[:6,1],kp) and np.all(m.actuator_gear[:6,0]==1)
    cols=['step','sim_s','phase','joint','error_rad','velocity_rad_s','kp_Nm_per_rad','kv_Nms_per_rad','recorded_servo_Nm','calculated_servo_Nm','gravity_Nm','velocity_bias_Nm','mass_accel_Nm','passive_Nm','constraint_Nm','velocity_servo_term_Nm','error_from_gravity_rad','error_from_velocity_servo_rad','remaining_error_rad','force_balance_resid_Nm']
    rows=[]
    with (P/'raw/physics/formal_001/physics_trace.jsonl').open() as f:
        for ln in f:
            r=json.loads(ln);k=r['step']
            if k%25 and k not in (99,349,350,22834,22835):continue
            d.qpos[:]=g.qpos[:]=r['qpos'];d.qvel[:]=r['qvel'];d.ctrl[:]=r['ctrl'];g.qvel[:]=0
            mj.mj_forward(m,d);mj.mj_fwdPosition(m,g);mj.mj_fwdVelocity(m,g)
            assert d.time==g.time==0
            gravity=g.qfrc_bias[:6].copy();bias=d.qfrc_bias[:6]-gravity;v=d.qvel[:6]
            mass=np.empty(m.nv);mj.mj_mulM(m,d,mass,d.qacc)
            actual=np.array(r['actuator_force'][:6]);e=d.qpos[:6]-d.ctrl[:6]
            calc=-kp*e-kv*v;eg=-gravity/kp;ev=-kv*v/kp
            residual=mass[:6]+d.qfrc_bias[:6]-d.qfrc_passive[:6]-d.qfrc_constraint[:6]-actual
            for j in range(6):rows.append([k,r['simulation_time_s'],r['phase'],j+1,e[j],v[j],kp[j],kv[j],actual[j],calc[j],gravity[j],bias[j],mass[j],d.qfrc_passive[j],d.qfrc_constraint[j],kv[j]*v[j],eg[j],ev[j],e[j]-eg[j]-ev[j],residual[j]])
    with (D/'tracking/model_force_balance.csv').open('w',newline='') as f:
        wr=csv.writer(f);wr.writerow(cols);wr.writerows(rows)
    dif=max(abs(r[8]-r[9]) for r in rows)
    residual=max(abs(r[-1]) for r in rows)
    assert dif<1e-9 and residual<1e-7,(dif,residual)
    terminal=[dict(zip(cols,r)) for r in rows if r[0]==22835]
    base=dict(sampled_steps=len(rows)//6,interval_steps=25,additional_boundaries=[99,349,350,22834,22835],archived_actuator_model_max_abs_difference_Nm=dif,
        reconstructed_equation_max_residual_Nm=residual,model_sha256=h(xml),new_integrations=0,terminal=terminal,
        note='At fixed archived q: gravity from zero velocity; velocity bias is full bias less gravity. Algebraic contributions to observed error, one trajectory, not a simulated intervention.')
    (D/'results/force_balance.json').write_text(json.dumps(base,indent=2)+'\n')
    print('samples, discrepancies',len(rows)//6,dif,residual)
    for r in terminal:print(r['joint'],r['error_rad'],r['error_from_gravity_rad'],r['error_from_velocity_servo_rad'],r['remaining_error_rad'])
if __name__=='__main__':main()
