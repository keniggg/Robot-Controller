"""Per-checkpoint native triangle diagnostics; no motion, controls or MuJoCo API."""
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import math
import os
import struct
import subprocess
import time

NAMES=tuple('Joint'+str(i) for i in range(1,7))+('left_finger','right_finger')
PAIR=['base_link','observed_support']
MODEL='f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57'
RUN='SIM-VT-SETTLE-03_20261119T161332Z_970a5b_physical'
FIXED={
    'observed_support': ([0.1550000011920929,0.1550000011920929,.04],[0.,0.,-.02]),
    'carton_work_support': ([.32,.26,.04],[-.07,-.32,-.02])}
N_OLD=128
T_OLD=.25600000000000017


def need(cond,msg):
    if not cond:
        raise ValueError(msg)


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()


def checked_ref(d):
    p=Path(d['path']).resolve(strict=True)
    need(sha(p)==d['sha256'],'FCL immutable input hash mismatch: '+str(p))
    return p


def ref(p):
    return {'path':str(p),'sha256':sha(p)}


def read(p):
    return json.loads(p.read_bytes())


def save(p,d):
    with p.open('x',encoding='utf-8') as f:
        json.dump(d,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')
        f.flush()
        os.fsync(f.fileno())


def f64(v):
    return struct.pack('<d',float(v))


def vec_exact(a,b):
    return len(a)==len(b) and all(f64(x)==f64(y) for x,y in zip(a,b))


def transform(x,y,z):
    return [1.,0.,0.,x,0.,1.,0.,y,0.,0.,1.,z,0.,0.,0.,1.]


def current_world(world):
    need(type(world) is list and len(world)==3,'FCL requires exact world object set')
    actual={o['id']:o for o in world}
    need(set(actual)=={'diagnostic_target',*FIXED},'FCL scene object identities differ')
    for i,o in actual.items():
        need(set(o)=={'id','type','size','transform'} and o['type']=='box' and
             len(o['size'])==3 and len(o['transform'])==16 and
             all(math.isfinite(v) for v in (*o['size'],*o['transform'])),'Invalid FCL object')
        if i in FIXED:
            size,xyz=FIXED[i]
            need(vec_exact(o['size'],size) and vec_exact(o['transform'],transform(*xyz)),i+' not fixed')
        else:
            need(vec_exact(o['size'],[.0784,.02571,.0125]) and o['transform'][11]>0.,'carton shape/height')
    return actual


def flag(r,k):
    v=r[k]
    need(v in (True,False,'true','false'),k+' must be boolean')
    return v is True or v=='true'


def allowed(mat):
    need(not mat['default_names'] and not mat['default_values'],'unexpected default ACM')
    return {(a,b) for a,row in zip(mat['names'],mat['entries']) for b,v in zip(mat['names'],row)
            if v in (True,'true')}


class HandoffFCL:
    """Strict named checkpoint checks; only legal inside original isolated worker."""
    def __init__(self,config_path,raw_dir,run_id,source_run_id):
        self.config=Path(config_path).resolve(strict=True)
        self.cfg=read(self.config)
        self.out=Path(raw_dir).resolve(strict=True)
        need(os.environ.get('INTEGRATED_SANDBOX')=='1','FCL requires original worker isolation')
        need(self.out==Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve(strict=True),'FCL output/owner mismatch')
        need(self.cfg['kind']=='control_handoff_static_fcl_profile' and self.cfg['model_sha256']==MODEL and
             self.cfg['source_run_id']==source_run_id==RUN and run_id.startswith('SIM-VT-CONTROL-HANDOFF-01_') and
             self.cfg['allowed_pair']==PAIR and self.cfg['max_queries']==3 and
             self.cfg['motion_authority'] is False,'FCL profile scope mismatch')
        self.run_id=run_id
        self.source_run_id=source_run_id
        self.src=checked_ref(self.cfg['settled_snapshot'])
        self.source_state=read(self.src)
        self.exe=checked_ref(self.cfg['native_binary'])
        self.urdf=checked_ref(self.cfg['urdf'])
        self.srdf=checked_ref(self.cfg['srdf'])
        self.compiled=checked_ref(self.cfg['compiled_geometry_receipt'])
        self.fk=checked_ref(self.cfg['fk_baseline_receipt'])
        self.mesh_root=Path(self.cfg['mesh_dir']).resolve(strict=True)
        self.build=checked_ref(self.cfg['build_receipt'])
        compilation=read(self.build)
        need(compilation['binary_sha256']==sha(self.exe) and compilation['returncode']==0,'FCL executable identity differs')
        for d in compilation['linked_dependencies']:checked_ref(d)
        for name,digest in self.cfg['mesh_sha256'].items():
            need(Path(name).name==name and sha(self.mesh_root/name)==digest,'FCL mesh identity mismatch '+name)
        need(read(self.fk)['triangle_representation_preflight']=='PASS' and
             read(self.compiled)['status']=='COMPILED_COLLISION_GEOMETRY_PASS','Frozen geometry prerequisite failed')
        self.index={}
        self.labels={}
        self.actual_calls=0
        self.root=self.out/'fcl'
        self.root.mkdir()
        save(self.root/'activation.json',dict(profile=ref(self.config),binary=ref(self.exe),run_id=run_id,
             inherited_geometry_qualification_is_not_a_rebound_FK_error_bound=True,
             no_historic_contract_reuse=True,motion_authority=False,max_queries=3))

    def check(self,label,source_step,time_s,snapshot_path,joint_positions,world_objects,deadline):
        """Return checked result; native failures or collisions are recorded then rejected."""
        need(label in ('start','mid','end') and label not in self.labels,'invalid/repeated FCL checkpoint label')
        need(type(source_step) is int and N_OLD<=source_step<=1128,'FCL source step out of bounds')
        step=source_step-N_OLD
        need((label=='start' and step==0 and not self.labels) or
             (label=='mid' and step==500 and self.labels=={'start':128}) or
             (label=='end' and 'start' in self.labels and 'end' not in self.labels),
             'FCL checkpoint schedule violated')
        derived=T_OLD
        for i in range(step):derived+=.002
        need(f64(time_s)==f64(derived),'FCL checkpoint time discontinuity')
        snapshot=Path(snapshot_path).resolve(strict=True)
        need(snapshot.parent==self.out,'checkpoint outside original worker output')
        cp=read(snapshot)
        need(cp['run_id']==self.run_id and cp['source_run_id']==self.source_run_id and
             cp['source_step']==source_step and cp['step']==step and
             f64(cp['simulation_time_s'])==f64(time_s) and cp['model_sha256']==MODEL and
             cp['state_spec']==self.source_state['state_spec']==8191 and len(cp['state'])==146 and
             len(cp['qpos'])==15 and len(cp['qvel'])==14 and len(cp['ctrl'])==8 and
             vec_exact(cp['ctrl'],self.source_state['ctrl']) and
             vec_exact(cp['state'][1:16],cp['qpos']) and vec_exact(cp['state'][16:30],cp['qvel']) and
             vec_exact(cp['state'][44:52],self.source_state['ctrl']),
             'FCL checkpoint does not preserve source state/continuation')
        expected=cp['robot_named_qpos']
        need(set(joint_positions)==set(expected)==set(NAMES) and
             all(f64(joint_positions[n])==f64(expected[n])==f64(cp['qpos'][i]) for i,n in enumerate(NAMES)),
             'FCL requires eight independent observed positions')
        need(cp['world_objects']==world_objects,'FCL world is not saved current state')
        world=current_world(world_objects)
        need(vec_exact([world['diagnostic_target']['transform'][i] for i in (3,7,11)],cp['qpos'][8:11]),
             'FCL actual carton pos does not match restored qpos')
        self.labels[label]=source_step
        if source_step in self.index:
            prev=self.index[source_step]
            need(vec_exact(prev['checkpoint_state_vector'],cp['state']) and prev['objects']==world_objects,
                 'one source step reused for different states')
            desc={k:v for k,v in prev.items() if k not in ('checkpoint_state_vector','objects')}
            desc.update(reused_same_sample=True,label=label,query_count=0,current_label_checkpoint=ref(snapshot))
            save(self.root/f'{label}_{source_step}_same_sample.json',desc)
            return desc
        need(len(self.index)<3,'FCL query budget exhausted')
        out=self.root/f'step_{source_step:04d}'
        out.mkdir()
        p=out/'scene.json'
        snapref=ref(snapshot)
        scene=dict(kind='control_handoff_current_static_scene',source_run_id=RUN,observation_run_id=self.run_id,
            source_step=source_step,simulation_time=time_s,checkpoint=snapref,objects=world_objects,motion_authority=False)
        save(p,scene)
        req=dict(operation='check_observed_state',state_kind='measured_bilateral_joint_state',model_hash=MODEL,
            scene_hash=sha(p),source_run_id=RUN,source_step=source_step,simulation_time=time_s,
            observation_run_id=self.run_id,checkpoint_sha256=snapref['sha256'],units={'prismatic':'m','revolute':'rad'},
            joint_positions=joint_positions,objects=world_objects)
        reqpath=out/'request.json';save(reqpath,req)
        token=out/'single_use_contract.json'
        latest=int(time.time())
        expires=latest+min(60,max(1,int(deadline-time.monotonic())+1))
        authority=dict(kind='same_state_static_fcl_single_use',authorized=True,operation=req['operation'],issued_unix=latest,
            expires_unix=expires,max_queries=1,motion_authority=False,binary_sha256=sha(self.exe),urdf_sha256=sha(self.urdf),
            srdf_sha256=sha(self.srdf),request_sha256=sha(reqpath),model_sha256=MODEL,scene_sha256=sha(p),scene_path=str(p),
            fk_receipt_sha256=sha(self.fk),fk_receipt_path=str(self.fk),compiled_geometry_receipt_sha256=sha(self.compiled),
            compiled_geometry_receipt_path=str(self.compiled),allowed_pair=PAIR,mesh_sha256=self.cfg['mesh_sha256'],
            world_objects=world_objects,joint_positions=joint_positions,consume_marker=str(out/'fcl_single_use.lock'),
            representation='measured_camera_triangle_mesh',checkpoint_sha256=snapref['sha256'],checkpoint_path=str(snapshot))
        result=dict(status='BLOCKED',label=label,source_step=source_step,simulation_time_s=time_s,
                    source_run_id=RUN,observation_run_id=self.run_id,query_count=0,reused_same_sample=False,
                    checkpoint=snapref,scene=ref(p),request=ref(reqpath),mode='discrete native triangle static check',
                    distance_robot_world_m=None,distance_robot_self_m=None,motion_authority=False)
        started=time.monotonic()
        try:
            max_wall=min(float(self.cfg['per_query_wall_s']),deadline-started)
            need(max_wall>0.,'FCL remaining wall budget exhausted before issue')
            save(token,authority)
            result['contract']=ref(token)
            args=[str(self.exe),str(self.urdf),str(self.srdf),req['operation'],str(self.mesh_root),str(token)]
            with (out/'native_stdout.log').open('xb') as stdout,(out/'native_stderr.log').open('xb') as stderr:
                run=subprocess.run(args,input=reqpath.read_bytes(),cwd=out,stdout=stdout,stderr=stderr,timeout=max_wall,
                    env={**os.environ,'SIMULATION_VALIDATION_OUTPUT':str(out)})
            result['native_returncode']=run.returncode
            marker=out/'fcl_single_use.lock'
            result['marker_consumed']=marker.is_file()
            need(run.returncode==0 and marker.is_file() and marker.read_text().strip()==sha(token),
                 'Native process or one-shot contract failed')
            lines=(out/'native_stdout.log').read_bytes().splitlines()
            objs=[p for p in lines if p.startswith(b'{')]
            need(len(objs)==1 and all(b'[INFO]' in p or b'[WARN]' in p for p in lines if p and not p.startswith(b'{')),
                 'Native output framing unexpected')
            data=json.loads(objs[0]); native=out/'native_result.json'
            with native.open('xb') as f:f.write(objs[0]+b'\n')
            result['native_result']=ref(native)
            need(int(data['fcl_invocation_count'])==1 and flag(data,'actual_fcl_executed') and
                 flag(data,'collision_result_available') and data['used_contract_sha256']==sha(token) and
                 data['checkpoint_sha256']==snapref['sha256'] and data['observation_run_id']==self.run_id and
                 data['moveit_version']=='1.1.16' and data['fcl_version_at_compile']=='0.6.1' and
                 data['wrist_collision_representation']==authority['representation'] and
                 f64(data['simulation_time'])==f64(time_s) and int(data['source_step'])==source_step and
                 set(data['joint_readback'])==set(joint_positions) and
                 all(f64(data['joint_readback'][n])==f64(v) for n,v in joint_positions.items()),
                 'Native exact checkpoint provenance mismatch')
            result['query_count']=1
            self.actual_calls+=1
            before=allowed(data['collision_acm_before']);after=allowed(data['collision_acm_after'])
            need(len(before)==58 and not before-after and after-before=={tuple(PAIR),tuple(PAIR[::-1])},
                 'Unexpected allowed pair changes')
            result.update(contact_count=int(data['contact_count']),collision=flag(data,'numerical_collision'),
                          collision_pairs=data['colliding_pairs'] or [],acm_extra_pair=PAIR,
                          world_world_queried=False,discrete_not_continuous=True,
                          cross_engine_equivalence_claim=False)
            for k in ('distance_robot_world','distance_robot_self'):
                dist=data[k]
                if flag(dist,'available'):
                    v=float(dist['distance_m'])
                    result[k+'_m']=v if math.isfinite(v) else None
                    result[k+'_nearest_pair']=[dist.get('first'),dist.get('second')]
            if result['collision']:
                result['reason']='NATIVE_FCL_COLLISION'
            elif flag(data,'contact_cap_reached') or any(result[k+'_m'] is None or result[k+'_m']<=0.
                                                           for k in ('distance_robot_world','distance_robot_self')):
                result.update(status='AMBIGUOUS',reason='NATIVE_FCL_NO_CERTIFIABLE_POSITIVE_NATIVE_DISTANCE')
            else:
                result['status']='PASS'
        except (ValueError, KeyError, OSError, subprocess.SubprocessError) as e:
            marker=out/'fcl_single_use.lock'
            result['marker_consumed']=marker.is_file()
            if marker.is_file() and not result['query_count']:
                result['query_count_unknown_after_marker']=True
            result.update(status='BLOCKED',reason=str(e))
        result['wall_s']=time.monotonic()-started
        if result['status']=='PASS' and time.monotonic()>=deadline:
            result.update(status='BLOCKED',reason='FCL_COMPLETED_AFTER_WALL_LIMIT')
        save(out/'result.json',result)
        self.index[source_step]=dict(result,checkpoint_state_vector=cp['state'],objects=world_objects)
        return result
