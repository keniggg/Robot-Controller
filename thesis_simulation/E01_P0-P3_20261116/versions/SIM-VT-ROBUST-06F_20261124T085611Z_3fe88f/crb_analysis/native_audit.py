"""Isolate static ABI checks; no physical stepping, actuator dispatch, devices, ROS or rendering."""
from pathlib import Path
import sys,json,hashlib,subprocess,os
R=Path(__file__).resolve().parents[1];V=R.parent;C=next(V.glob('SIM-VT-ROBUST-06C_*'));E=next(V.glob('SIM-VT-ROBUST-06E_*'));O=R/'crb_analysis'
if len(sys.argv)==1:
 L=next(V.glob('SIM-VT-ROBUST-03A_*'))/'restore_design/locked_inputs.json';p=Path(json.loads(L.read_text())['inputs']['runtime___init__.py']['path']).parent/'plugin';e=C/'interval_transition/empty'
 cmd=['/usr/bin/bwrap','--unshare-all','--die-with-parent','--new-session','--cap-drop','ALL','--ro-bind','/','/','--dev','/dev','--proc','/proc','--tmpfs','/tmp','--tmpfs','/var/tmp','--ro-bind',str(e),'/sys','--ro-bind',str(e),'/run','--ro-bind',str(e),str(p),'--bind',str(O),str(O),'--chdir',str(O),'/usr/bin/python3','-ISB',str(Path(__file__).resolve()),'--inner']
 sys.exit(subprocess.run(cmd,env=dict(PATH='/usr/bin:/bin',LANG='C.UTF-8',MUJOCO_GL='disable',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'),stdin=subprocess.DEVNULL).returncode)
sys.path.insert(0,str(C/'interval_transition'));import static_map as s
np=s.np;c=s.ctypes;m=s.m;j=s.mj;v=np.load(E/'terminal_candidates/shapes.npz');rng=np.random.default_rng(6206)
class DI(c.Structure):_fields_=[('f',c.c_char_p),('a',c.c_void_p),('s',c.c_char_p),('v',c.c_void_p)]
dl=c.CDLL('libdl.so.2');info=DI()
def locate(addr):
 assert dl.dladdr(c.c_void_p(addr),c.byref(info));return Path(info.f.decode()).resolve(),info.a
binary,base=locate(c.cast(getattr(s.so,'mju_mulQuat'),c.c_void_p).value);assert s.sha(binary)==s.inputs['runtime_libmujoco.so.3.2.3']['sha256']
reloc=subprocess.check_output(['readelf','-rW',str(binary)],text=True);resolved={}
for term,offset in [('cos','405d88'),('sin','405d90')]:
 assert any(offset in line and 'JUMP_SLOT' in line and term+'@' in line for line in reloc.splitlines())
 ptr=c.c_void_p.from_address(base+int(offset,16)).value;path,libbase=locate(ptr)
 resolved[term]=dict(module=str(path),sha=s.sha(path),offset=ptr-libbase,GOT=offset)
raw=[];args=[];cols={};I=np.linalg.inv(np.linalg.cholesky(v['A_P']).T)
mu=v['center'].copy()
collection=not (O/'same_state_witnesses.npz').exists()
for i in range(32):
 ix=[0,246,123,61,185][i%5];ref=v['refs'][ix].copy()
 a=mu.copy();a[0]=ref[0];y=rng.normal(size=24);amp=[0,.031,.015,.024][i%4]
 delta=v['D']*(I@(y/np.linalg.norm(y)))*amp;q=(a+delta)[:8];vel=(a+delta)[8:16];w=(a+delta)[16:]
 args.append([i,ix,amp]);
 if not collection:continue
 d=j.MjData(m);u=s.seed.copy();u[1:9]=q;u[9:17]=vel;u[17:25]=w;u[25:33]=ref
 j.mj_setState(m,d,u,s.spec);time0=d.time;j.mj_forward(m,d)
 assert d.time==time0 and np.array_equal(d.qpos,q) and np.array_equal(d.ctrl,ref) and d.ncon==0 and d.nefc==1
 M=np.empty((8,8));j.mj_fullM(m,M,d.qM)
 params=dict(M=M,bias=d.qfrc_bias,act=d.qfrc_actuator,free=d.qfrc_smooth,J=d.efc_J,D=d.efc_D[:1],aref=d.efc_aref[:1],xpos=d.xpos[1:9],xaxis=d.xaxis,cdof=d.cdof,cinert=d.cinert[1:9],r=ref,q=q,v=vel,w=w)
 for k,val in params.items():cols.setdefault(k,[]).append(np.array(val).copy())
if collection:np.savez_compressed(O/'same_state_witnesses.npz',**{k:np.array(rows) for k,rows in cols.items()})
names=['mju_axisAngle2Quat','mju_rotVecQuat','mju_mulQuat','mju_normalize4','mju_quat2Mat','mj_kinematics','mj_comPos','mj_comVel','mju_dot','mj_crb','mj_rne','mj_fwdAcceleration','mj_makeConstraint']
dis={}
for k in names:
 t=subprocess.check_output(['objdump','-M','intel','-d','--no-show-raw-insn','--disassemble='+k,str(binary)],text=True)
 assert '<'+k+'>:' in t,k
 dis[k]=t
assert '<sin@plt>' in dis['mju_axisAngle2Quat'] and '<cos@plt>' in dis['mju_axisAngle2Quat']
(O/'native_helper_disassembly.txt').write_text('\n'.join(dis.values()))
(O/'native_abi_audit.json').write_text(json.dumps(dict(native_sha=s.sha(binary),GOT=resolved,mxcsr_round=s.ctypes.CDLL(None).fegetround(),witnesses=args,sha256=s.sha(O/'same_state_witnesses.npz'),static_forwards=len(args),native_steps=0,dispatches=0,
 checks='radius validation in independent ideal-witness checker; directions are random regression only',helper_disassembly=s.sha(O/'native_helper_disassembly.txt')),indent=2))
print(resolved,len(args))
