"""ROBUST-04A: the sole authorized state setter, in a disposable private process."""
import csv
import ctypes
import hashlib
import json
import os
import runpy
import stat
import sys
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'restored_state'
PARENT=Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04")
def require(ok, message):
    if not ok:
        raise RuntimeError(message)
def put(name, value):
    with (OUT/name).open('x', encoding='utf-8') as f:
        json.dump(value,f,indent=2,ensure_ascii=False,allow_nan=False)
        f.write('\n')
        f.flush()
        os.fsync(f.fileno())
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(1<<20),b''): h.update(block)
    return h.hexdigest()
def read(p):
    return json.loads(p.read_bytes())
def fd_inventory():
    ret={}
    for item in sorted(Path('/proc/self/fd').iterdir()):
        try: ret[item.name]=os.readlink(str(item))
        except FileNotFoundError: pass
    return ret

require(sys.flags.isolated and sys.flags.no_site,'FRESH_ISOLATED_PYTHON')
require(read(ROOT/'certificate_binding/identity.json')['passed'],'P0_REQUIRED')
locked=read(PARENT/'restore_design/locked_inputs.json')
paths={k:Path(v['path']) for k,v in locked['inputs'].items()}
for k,p in paths.items():
    require(sha(p)==locked['inputs'][k]['sha256'],'FROZEN_INPUT_CHANGED_'+k)
require(Path.cwd()==OUT and not (OUT/'restore_attempt.json').exists(),'OUTPUT_NOT_FRESH')
require('mujoco' not in sys.modules,'FRESH_PROCESS_REQUIRED')
runpy.run_path(str(PARENT/'finger_certificate/native_platform/simulation_validation/child_bootstrap.py'))['install_seccomp']()
cfg=read(paths['runtime_configuration'])
sys.path[0:0]=[cfg['mujoco_path'],cfg['python_user_site'],'/usr/lib/python3/dist-packages']
import numpy as np
import mujoco as mj

def valhash(v):
    return hashlib.sha256(np.asarray(v,dtype='<f8').tobytes()).hexdigest()
lib=ctypes.CDLL(str(paths['runtime_libmujoco.so.3.2.3']))
callback_names=('control','passive','act_dyn','act_gain','act_bias','contactfilter','sensor','time')
def callbacks():
    return {n:{'python_none':getattr(mj,'get_mjcb_'+n)() is None,'native_null':ctypes.c_void_p.in_dll(lib,'mjcb_'+n).value is None} for n in callback_names}
require(all(all(x.values()) for x in callbacks().values()),'CALLBACK_REGISTERED')
require(mj.__version__=='3.2.3' and Path(mj.__file__).resolve()==paths['runtime___init__.py'].resolve(),'RUNTIME_IDENTITY')
require(lib.mjp_pluginCount()==0 and not mj.PLUGIN_HANDLES,'PLUGIN_REGISTERED')
model=mj.MjModel.from_xml_path(str(paths['model_xml']))
require((model.nq,model.nv,model.nu,model.na,model.nplugin)==(15,14,8,0,0),'MODEL_DIMS')
data=mj.MjData(model)
spec=int(mj.mjtState.mjSTATE_INTEGRATION)
require(spec==8191 and mj.mj_stateSize(model,spec)==146,'LAYOUT_IDENTITY')
def getstate():
    v=np.empty(146,dtype='<f8')
    mj.mj_getState(model,data,v,spec)
    return v

fresh=getstate()
source=read(paths['settled'])
observed=read(paths['observed'])
source_state=np.asarray(source['state'],dtype='<f8')
source_state.flags.writeable=False
v=np.array(source_state,dtype=np.float64,copy=True,order='C')
require(v.shape==(146,) and np.isfinite(v).all() and valhash(v)==locked['integration_sha256']==valhash(observed['state'])==observed['integration_f64le_sha256'],'STATE_IDENTITY')
require(sha(paths['settled'])==observed['fresh_state_sha256'] and source['model_sha256']==observed['model_sha256']==sha(paths['model_xml']),'SOURCE_MODEL_BINDING')
require(v[0]==0.25600000000000017 and source['source_step']==observed['source_step']==128 and source['source_group_id']==locked['source_group']==observed['physical_source_group_id'],'SOURCE_TIME_ID')
require(valhash(v[44:52])==locked['ctrl_bytes_sha256']==valhash(source['ctrl'])==valhash(observed['ctrl']) and np.count_nonzero(v[44:52])==8,'CTRL_IDENTITY')
require(np.all(model.actuator_ctrllimited) and np.all(v[44:52]>=model.actuator_ctrlrange[:,0]) and np.all(v[44:52]<=model.actuator_ctrlrange[:,1]),'HISTORICAL_CTRL_RANGE')
with paths['state_layout'].open(encoding='utf-8-sig') as f: layout=list(csv.DictReader(f))
offset=0
for field in layout:
    require(offset==int(field['offset']) and mj.mj_stateSize(model,int(field['bit']))==int(field['size']),'FIELD_LAYOUT')
    offset+=int(field['size'])
require(offset==146,'STATE_TOTAL')
status={k:v.strip() for k,v in (line.split(':',1) for line in Path('/proc/self/status').read_text().splitlines() if ':' in line)}
ns={key:[os.environ['HOST_NS_'+key],os.readlink('/proc/self/ns/'+key)] for key in ('pid','mnt','net')}
fds=fd_inventory()
maps=sorted({line.split(maxsplit=5)[5] for line in Path('/proc/self/maps').read_text().splitlines() if len(line.split(maxsplit=5))==6 and '/' in line.split(maxsplit=5)[5]})
mods=sorted(sys.modules)
prefixes={'ros':['rospy','roscpp','roslaunch','rclpy','roslib','actionlib'],'worker':['a_physics_worker','simulation_validation.a_physics_worker','controller_manager','moveit_commander'],'hardware':['serial','pyrealsense2','usb','hid','can','smbus']}
lib_names={'ros':['libroscpp','librosconsole','librcl','libroslib'],'worker':['libcontroller_manager','a_physics_worker'],'hardware':['librealsense','libusb-','libserialport','libuvc','libhidapi']}
unwanted={g:([x for x in mods if any(x==n or x.startswith(n+'.') for n in names)]+[x for x in maps if any(n in Path(x).name for n in lib_names[g])]) for g,names in prefixes.items()}
dev=sorted(p.name for p in Path('/dev').iterdir())
readonly={k:bool(os.statvfs(str(p)).f_flag & os.ST_RDONLY) for k,p in paths.items()}
cb=callbacks()
hardfds=[(n,p) for n,p in fds.items() if n not in ('0','1','2') or (n=='0' and p!='/dev/null') or (n in ('1','2') and Path(p).resolve()!=ROOT/'isolation/child.log')]
checks={'no_ros':not unwanted['ros'],'no_worker_or_controller':not unwanted['worker'],'no_hardware_drivers':not unwanted['hardware'],'no_inherited_devices':not hardfds and not any(x.startswith(('ttyUSB','ttyACM','alicia','bus','video','hidraw','dri')) for x in dev),'no_callbacks':all(all(x.values()) for x in cb.values()),'no_plugins':not mj.PLUGIN_HANDLES and lib.mjp_pluginCount()==model.nplugin==0,'network_isolated':all(a!=b for a,b in ns.values()) and status['NoNewPrivs']=='1' and status['Seccomp']=='2' and int(status['CapEff'],16)==0 and read(OUT/'seccomp.json')['network_syscalls_permitted'] is False,'sources_readonly':all(readonly.values()),'private_output':str(OUT)==os.environ['SIMULATION_VALIDATION_OUTPUT'] and not bool(os.statvfs(str(OUT)).f_flag&os.ST_RDONLY) and not any(x.is_symlink() for x in [ROOT,OUT]) and not (OUT/'restore_attempt.json').exists(),'fresh_ctrl_8_zero':len(data.ctrl)==8 and valhash(data.ctrl)==valhash(np.zeros(8)) and valhash(fresh[44:52])==valhash(data.ctrl)}
put('p1_isolation_before_restore.json',dict(passed=all(checks.values()),checks=checks,namespace_host_child=ns,process_pid=os.getpid(),fds=fds,device_names=dev,readonly=readonly,callbacks=cb,model_plugins=model.nplugin,plugin_registry=lib.mjp_pluginCount(),plugin_handles=len(mj.PLUGIN_HANDLES),forbidden_matches=unwanted,loaded_modules=mods,mapped_files=maps,seccomp=status['Seccomp'],no_new_privs=status['NoNewPrivs'],cap_eff=status['CapEff'],fresh_ctrl=data.ctrl.tolist(),fresh_time=data.time,before_setter=True))
require(all(checks.values()),'P1_FAILED_'+','.join(k for k,b in checks.items() if not b))
require(not any(int(w.number) for w in data.warning),'PRE_RESTORE_WARNINGS')
require(float(data.time)==float(fresh[0])==0.0,'FRESH_CLOCK')
arg_address=int(v.ctypes.data)
source_address=int(source_state.ctypes.data)
arg_checks={'dtype_float64':v.dtype==np.dtype(np.float64),'shape_146':v.shape==(146,),'C_CONTIGUOUS':bool(v.flags.c_contiguous),'WRITEABLE':bool(v.flags.writeable),'OWNDATA':bool(v.flags.owndata),'base_is_none':v.base is None,'own_address_range':(arg_address+v.nbytes<=source_address or source_address+source_state.nbytes<=arg_address),'no_shared_memory_source':not np.shares_memory(v,source_state),'no_shared_memory_MjData':all(not np.shares_memory(v,x) for x in [data.ctrl,data.qpos,data.qvel,data.qacc_warmstart]),'all_slots_bitwise_equal':v.tobytes()==source_state.tobytes(),'source_file_unchanged':sha(paths['settled'])==locked['inputs']['settled']['sha256'],'source_vector_hash_matches':valhash(v)==locked['integration_sha256'],'initial_zero_clock':data.time==0.0}
put('buffer_precheck.json',dict(checks=arg_checks,passed=all(arg_checks.values()),dtype=str(v.dtype),shape=list(v.shape),stride_bytes=list(v.strides),source_address=source_address,copy_address=arg_address,bytes=v.nbytes,source_file_sha256=sha(paths['settled']),source_sha256=valhash(source_state),copy_sha256=valhash(v),source_step=128,equal_slots=146,pre_call=True))
require(all(arg_checks.values()),'UNSUITABLE_BUFFER')
require(v.tobytes()==source_state.tobytes() and sha(paths['settled'])==observed['fresh_state_sha256'],'PRE_CALL_SOURCE')
put('restore_attempt.json',dict(attempt=1,scalar_budget=8,state_spec=spec,sha256=valhash(v)))
mj.mj_setState(model,data,v,spec)
immediate=getstate()
def diffs(a,b):
    return np.flatnonzero(a.view('<u8')!=b.view('<u8')).tolist()
def snapshot(s):
    return dict(time_s=float(s[0]),sha256=valhash(s),ctrl=s[44:52].tolist(),mismatch_indices=diffs(source_state,s),warmstart_sha256=valhash(s[30:44]),matched_slots=146-len(diffs(source_state,s)))
im=snapshot(immediate)
put('immediate_readback.json',im)
require(not im['mismatch_indices'],'P2_BITS_MISMATCH')
require(valhash(data.qpos)==valhash(source['qpos'])==valhash(observed['qpos']) and valhash(data.qvel)==valhash(source['qvel'])==valhash(observed['qvel']) and valhash(data.ctrl)==locked['ctrl_bytes_sha256'],'P2_VIEW_MISMATCH')
require(v.tobytes()==source_state.tobytes() and im['sha256']==locked['integration_sha256'],'SOURCE_POST_IMPORT')
# Kinematics does not integrate. Verify all 146 slots after FK and before the separate solver diagnostic.
mj.mj_kinematics(model,data)
after_fk=getstate()
require(not diffs(immediate,after_fk),'FK_CHANGED_INTEGRATION_STATE')
put('kinematics_readback.json',dict(matched_slots=146,time_s=float(data.time),state_sha256=valhash(after_fk),body_names=[mj.mj_id2name(model,mj.mjtObj.mjOBJ_BODY,i) for i in range(model.nbody)],world_positions_m=data.xpos.tolist(),world_rotations=data.xmat.tolist()))
require(all(all(x.values()) for x in callbacks().values()),'CALLBACK_BEFORE_FORWARD')
put('forward_intent.json',dict(count=1,reason='derive current contact constraints and actuator forces at restored state',ctrl_sha256=valhash(data.ctrl),pre_state_sha256=valhash(after_fk),allowed_warmstart_slice=[30,44],allowed_warmstart_writes=1,allowed_further_ctrl_writes=0))
mj.mj_forward(model,data)
after_forward=getstate()
diff=diffs(immediate,after_forward)
put('forward_readback.json',dict(indices_changed=diff,values=after_forward.tolist(),time_s=float(data.time),ctrl=data.ctrl.tolist(),warmstart=data.qacc_warmstart.tolist(),sha256=valhash(after_forward),warnings=[int(w.number) for w in data.warning]))
require(all(30<=i<44 for i in diff) and np.isfinite(after_forward).all() and not any(int(w.number) for w in data.warning) and all(all(x.values()) for x in callbacks().values()),'UNEXPECTED_FORWARD_CHANGE')
def geom_name(i): return mj.mj_id2name(model,mj.mjtObj.mjOBJ_GEOM,int(i))
contacts=[]
for idx in range(data.ncon):
    ct=data.contact[idx]
    force=np.zeros(6,dtype=np.float64)
    mj.mj_contactForce(model,data,idx,force)
    contacts.append(dict(geom_ids=[int(ct.geom1),int(ct.geom2)],geom_names=[geom_name(ct.geom1),geom_name(ct.geom2)],efc_address=int(ct.efc_address),dist_m=float(ct.dist),position_m=ct.pos.tolist(),normal=ct.frame[:3].tolist(),contact_frame_force_torque=force.tolist()))
put('forward_contact_actuator.json',dict(at='immediately_after_forward',ncon=data.ncon,nefc=data.nefc,contacts=contacts,activation=data.act.tolist(),actuator_force=data.actuator_force.tolist(),ctrl=data.ctrl.tolist(),time_s=float(data.time),new_dynamic_contact_events=0))
if diff:
    require(len(data.qacc_warmstart)==14 and valhash(source_state[30:44])==valhash(immediate[30:44]),'WARMSTART_SOURCE')
    np.copyto(data.qacc_warmstart,source_state[30:44],casting='no')
current=getstate()
require(not diffs(immediate,current) and not any(int(w.number) for w in data.warning) and all(all(x.values()) for x in callbacks().values()),'P3_UNEXPECTED_CHANGE')
np.savez(OUT/'state_vectors.npz',historical=source_state,fresh=fresh,immediate=immediate,after_fk=after_fk,after_forward=after_forward,final_readonly=current)
with (OUT/'146_readback.csv').open('x',encoding='utf-8-sig',newline='') as f:
    wr=csv.writer(f);wr.writerow(['index0','group','slot_in_group','source_f64','source_bits_hex','fresh_f64','import_f64','final_f64','final_bits_hex','import_bits_equal','final_bits_equal'])
    for group in layout:
        for j in range(int(group['size'])):
            ix=j+int(group['offset'])
            wr.writerow([ix,group['field'],j,repr(float(v[ix])),format(v.view('<u8')[ix],'016x'),repr(float(fresh[ix])),repr(float(immediate[ix])),repr(float(current[ix])),format(current.view('<u8')[ix],'016x'),v[ix:ix+1].tobytes()==immediate[ix:ix+1].tobytes(),v[ix:ix+1].tobytes()==current[ix:ix+1].tobytes()])
put('restore_receipt.json',dict(p2_pass=True,p3_pass=True,state_spec=spec,stages={'fresh':snapshot(fresh),'immediately_after_setState':im,'after_fk':snapshot(after_fk),'after_forward':snapshot(after_forward),'after_warmstart_reapplication':(snapshot(current) if diff else {'status':'NOT_NEEDED'}),'final_readonly':snapshot(current)},q8=data.qpos[:8].tolist(),qpos=data.qpos.tolist(),qvel=data.qvel.tolist(),carton_free_qpos=data.qpos[8:].tolist(),historical_ctrl=data.ctrl.tolist(),source_step=128,source_group_id=source['source_group_id'],model_sha256=source['model_sha256'],source_state_sha256=valhash(v),warnings=[int(w.number) for w in data.warning],integration_time_advance_s=float(current[0]-immediate[0]),fresh_to_import_clock_delta_s=float(immediate[0]-fresh[0]),calls={'full_setstate_attempts':1,'successful_setstate':1,'ctrl_restore_attempts':1,'ctrl_scalars_committed':8,'forward_on_restored_instance':1,'kinematics_calls':1,'warmstart_reapply':int(bool(diff)),'warmstart_only_scalars':14*int(bool(diff)),'mj_step':0,'external_actuator_dispatch':0,'hardware_connections':0,'ros_control_messages':0,'serial_commands':0,'renderer_instances':0,'rgbd_exposures':0,'yolo_inferences':0,'controllers':0,'formal_motion':0},derived_contact_solver_state='evaluated immediately after forward in forward_contact_actuator.json',forward_changed_slots=diff,source_file_unchanged_after=(sha(paths['settled'])==observed['fresh_state_sha256']),post_restore_stage_verified=True,q8_sha256_f64le=valhash(data.qpos[:8])))
