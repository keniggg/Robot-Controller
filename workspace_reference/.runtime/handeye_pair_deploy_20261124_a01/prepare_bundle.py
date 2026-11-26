"""Prepare the approved current-assembly pair and a separately bound simulation backend."""
import os,json,hashlib,shutil,re,importlib.util,math,difflib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
R=Path('/home/zhuyupei/alicia_wa_full');W=R/'.worktrees/protocol-v3-upgrade';P=Path(__file__).resolve().parent
C=R/'.runtime/handeye_current_wide_joint_20261124_a01/review_only_pair';D=W/'.runtime/candidate_models/current_assembly_20261124_a01';S=W/'.runtime/candidate_simulation_current_assembly_20261124_a01';OLD=W/'.runtime/candidate_simulation'
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();read=lambda p:json.loads(Path(p).read_text())
def save(p,d):
 with Path(p).open('x') as f:json.dump(d,f,indent=2,ensure_ascii=False,allow_nan=False)
assert sha(C/'current_assembly_effective78.urdf')=='636caf20c904a121d97e87914997f7329629b887a3b3a0ac649a369498e3c342'
assert sha(C/'current_assembly_effective78_eye_on_hand.yaml')=='daef70c87b25bc0f116b019973c4a45b53be26f67298b70ffd4b1b8be798f9a8'
D.mkdir();S.mkdir()
for name in ['current_assembly_effective78.urdf','current_assembly_effective78_eye_on_hand.yaml']:shutil.copy2(C/name,D/name);assert sha(C/name)==sha(D/name)
candidate=read(C.parent/'candidate_frozen.json');pair=dict(model_sha256=sha(D/'current_assembly_effective78.urdf'),handeye_sha256=sha(D/'current_assembly_effective78_eye_on_hand.yaml'),calibration_candidate_sha256=sha(C.parent/'candidate_frozen.json'))
pair_sha=hashlib.sha256(json.dumps(pair,sort_keys=True,separators=(',',':')).encode()).hexdigest();save(D/'pair_manifest.json',dict(pair_identity=pair,pair_identity_sha256=pair_sha,definition='SHA256 canonical sorted compact JSON of pair_identity',user_authorization='批准，并且使用新手眼＋配套运动学修正',scope='model origins and tool0<-camera_link; SDK, feedback, firmware zeros, limits unchanged'))
X=np.array(candidate['X_tool_camera_link']);q=Rotation.from_dcm(X[:3,:3]).as_quat() if not hasattr(Rotation,'from_matrix') else Rotation.from_matrix(X[:3,:3]).as_quat()
import yaml
old_cfg=W/'.runtime/candidate_models/expanded_metric_20260929/handeye_candidate_config.yaml';cfg=yaml.safe_load(old_cfg.read_text());cfg['handeye'].update(calibration_file=str(D/'current_assembly_effective78_eye_on_hand.yaml'),translation_xyz=X[:3,3].tolist(),rotation_xyzw=q.tolist())
with (D/'handeye_config.yaml').open('x') as f:yaml.safe_dump(cfg,f,sort_keys=False)
with (D/'pair_parameters.launch').open('x') as f:f.write('<launch>\n  <param name="/robot_description" textfile="'+str(D/'current_assembly_effective78.urdf')+'"/>\n  <rosparam command="load" file="'+str(D/'handeye_config.yaml')+'"/>\n</launch>\n')
pins=read(OLD/'pins.json')
for p,h in pins['files'].items():assert sha(p)==h,p
oldxml=(OLD/'candidate_absolute_meshdir.xml').read_text();xml=oldxml;body_changes=[]
for j in [2,3,5]:
 pattern=r'(<body\s+name="Link%d"[^>]*>)'%j;m=re.search(pattern,xml);assert m
 fragment=m.group(1);qm=re.search(r'quat="([^"]+)"',fragment);assert qm;wxyz=[float(x) for x in qm.group(1).split()]
 rot=Rotation.from_quat([*wxyz[1:],wxyz[0]]);axis=np.array([0,0,-1.]);rot=rot*Rotation.from_rotvec(axis*math.radians(candidate['effective_offsets_deg'][j-1]));xyzw=rot.as_quat();v=' '.join(format(float(z),'.17g') for z in [xyzw[3],*xyzw[:3]])
 replacement=fragment.replace(qm.group(0),'quat="'+v+'"');xml=xml[:m.start()]+replacement+xml[m.end():];body_changes.append(dict(body='Link%d'%j,old=fragment,new=replacement))
with (S/'candidate_absolute_meshdir.xml').open('x') as f:f.write(xml)
note='<!-- REVIEW ONLY: retains legacy TCP/frame mismatch; not deployable equivalence -->\n'
with (S/'derived_source.xml').open('x') as f:f.write(note+xml)
with (S/'model_derivation.patch').open('x') as f:f.write(''.join(difflib.unified_diff(oldxml.splitlines(True),xml.splitlines(True),fromfile=str(OLD/'candidate_absolute_meshdir.xml'),tofile=str(S/'candidate_absolute_meshdir.xml'))))
oldrun=(OLD/'run_candidate.py').read_text();newrun=oldrun.replace("HOST, PORT = '127.0.0.1', 8002","HOST, PORT = '127.0.0.1', 8003").replace("'http://127.0.0.1:8002'","'http://127.0.0.1:8003'")
for a,b in [(pins['candidate_model_sha256'],pair['model_sha256']),(pins['candidate_handeye_sha256'],pair['handeye_sha256']),(pins['candidate_pair_sha256'],pair_sha)]:newrun=newrun.replace(a,b)
with (S/'run_candidate.py').open('x') as f:f.write(newrun)
shutil.copy2(OLD/'start_candidate.sh',S/'start_candidate.sh')
replaced=[OLD/'run_candidate.py',OLD/'start_candidate.sh',Path(pins['source_candidate_xml']),Path(pins['model_xml']),W/'.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf',W/'.runtime/candidate_models/expanded_metric_20260929/d405_expanded_metric_candidate_eye_on_hand.yaml']
pins['files']={p:h for p,h in pins['files'].items() if p not in {str(x) for x in replaced}}
pins.update(candidate_model_sha256=pair['model_sha256'],candidate_handeye_sha256=pair['handeye_sha256'],candidate_pair_sha256=pair_sha,source_candidate_xml=str(S/'derived_source.xml'),source_candidate_xml_sha256=sha(S/'derived_source.xml'),model_xml=str(S/'candidate_absolute_meshdir.xml'),model_xml_sha256=sha(S/'candidate_absolute_meshdir.xml'),candidate_derivation='Only Link2/3/5 local body rotations encode the same approved effective SDK-coordinate offsets; all prior mesh/TCP/physics limitations retained; no new URDF-MJCF absolute-equivalence claim.')
for f in [S/'run_candidate.py',S/'start_candidate.sh',S/'derived_source.xml',S/'candidate_absolute_meshdir.xml',D/'current_assembly_effective78.urdf',D/'current_assembly_effective78_eye_on_hand.yaml']:pins['files'][str(f)]=sha(f)
save(S/'pins.json',pins)
manifest=read(OLD/'simulation_manifest.json');manifest.update(candidate_model_sha256=pair['model_sha256'],candidate_handeye_sha256=pair['handeye_sha256'],candidate_pair_sha256=pair_sha,model_xml_sha256=pins['model_xml_sha256'],server_url='http://127.0.0.1:8003',status='approved_current_assembly_pending_runtime_verification')
for key in ['candidate_model_sha256','candidate_handeye_sha256','candidate_pair_sha256','model_xml_sha256']:manifest['health_bindings']['digital_twin.'+key]=manifest[key]
manifest['health_bindings']['digital_twin.compiled_model_xml_sha256']=pins['model_xml_sha256'];save(S/'simulation_manifest.json',manifest)
startup=W/'.runtime/full_startup_candidate/candidate_simulation_startup.py';t=startup.read_text().replace("'.runtime/candidate_simulation/start_candidate.sh'","'.runtime/candidate_simulation_current_assembly_20261124_a01/start_candidate.sh'").replace("'.runtime/candidate_simulation/simulation_manifest.json'","'.runtime/candidate_simulation_current_assembly_20261124_a01/simulation_manifest.json'")
t=t.replace('56a2695340984b255a7a44dbf93550d22b8492b46ce5a330b2f5e62366bf9544',sha(S/'simulation_manifest.json')).replace('http://127.0.0.1:8002','http://127.0.0.1:8003').replace('alicia-candidate-simulation.service','alicia-current-assembly-simulation-20261124.service').replace('0100007F:1F42','0100007F:1F43').replace('port 8002','port 8003')
for a,b in [(manifest0,manifest1) for manifest0,manifest1 in [(read(OLD/'simulation_manifest.json')[k],manifest[k]) for k in ['candidate_model_sha256','candidate_handeye_sha256','candidate_pair_sha256','model_xml_sha256']]]:t=t.replace(a,b)
with (S/'current_startup.py').open('x') as f:f.write(t)
unit='''[Unit]\nDescription=Approved current-assembly MuJoCo companion (no robot interfaces)\n[Service]\nType=exec\nWorkingDirectory='''+str(W)+'''\nEnvironment=PYTHONNOUSERSITE=1\nEnvironment=PYTHONDONTWRITEBYTECODE=1\nExecStart=/usr/bin/python3 '''+str(S/'current_startup.py')+''' --serve\nRestart=no\n'''
with (S/'alicia-current-assembly-simulation-20261124.service').open('x') as f:f.write(unit)
save(P/'BUNDLE.json',dict(pair_dir=str(D),simulation_dir=str(S),pair_sha256=pair_sha,identity=pair,simulation_model_sha256=pins['model_xml_sha256'],simulation_contract_unchanged=pins['simulation_contract']==read(OLD/'pins.json')['simulation_contract'],body_changes=body_changes,source_pins_sha256=sha(OLD/'pins.json'),files={str(f):sha(f) for f in [*D.iterdir(),*S.iterdir()] if f.is_file()},physics_steps=0,physical_commands=0,active_configuration_changed=False))
print('PREPARED',D,S,pair_sha)
