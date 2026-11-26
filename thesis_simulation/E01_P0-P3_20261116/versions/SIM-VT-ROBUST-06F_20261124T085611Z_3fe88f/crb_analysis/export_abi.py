from pathlib import Path
import sys,json,hashlib,subprocess,os
R=Path(__file__).resolve().parents[1];V=R.parent
C=next(V.glob('SIM-VT-ROBUST-06C_*')); O=R/'crb_analysis'
if len(sys.argv)==1:
 L=next(V.glob('SIM-VT-ROBUST-03A_*'))/'restore_design/locked_inputs.json';p=Path(json.loads(L.read_text())['inputs']['runtime___init__.py']['path']).parent/'plugin'
 e=C/'interval_transition/empty'
 cmd=['/usr/bin/bwrap','--unshare-all','--die-with-parent','--new-session','--cap-drop','ALL','--ro-bind','/','/','--dev','/dev','--proc','/proc','--tmpfs','/tmp','--tmpfs','/var/tmp','--ro-bind',str(e),'/sys','--ro-bind',str(e),'/run','--ro-bind',str(e),str(p),'--bind',str(O),str(O),'--chdir',str(O),'/usr/bin/python3','-ISB',str(Path(__file__).resolve()),'--inner']
 sys.exit(subprocess.run(cmd,env=dict(PATH='/usr/bin:/bin',LANG='C.UTF-8',MUJOCO_GL='disable',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'),stdin=subprocess.DEVNULL).returncode)
sys.path.insert(0,str(C/'interval_transition'));import static_map as s
m=s.m
attrs=['body_parentid','body_rootid','body_sameframe','body_mass','jnt_pos','jnt_axis','qpos0','dof_armature','dof_simplenum','dof_damping','jnt_stiffness','body_gravcomp','jnt_actfrclimited','actuator_dyntype','actuator_gaintype','actuator_biastype','actuator_trntype','actuator_trnid','actuator_gainprm','actuator_biasprm','actuator_gear','actuator_ctrllimited','actuator_forcelimited','actuator_ctrlrange','actuator_forcerange','eq_data','eq_obj1id','eq_obj2id','dof_invweight0']
a={k:getattr(m,k).tolist() for k in attrs}
a.update(native_sha256=s.inputs['runtime_libmujoco.so.3.2.3']['sha256'],xml_sha256=s.sha(s.xml),FE_rounding=s.ctypes.CDLL(None).fegetround(),nplugin=m.nplugin,native_forwards=0,steps=0)
(O/'model_abi.json').write_text(json.dumps(a,indent=2))
