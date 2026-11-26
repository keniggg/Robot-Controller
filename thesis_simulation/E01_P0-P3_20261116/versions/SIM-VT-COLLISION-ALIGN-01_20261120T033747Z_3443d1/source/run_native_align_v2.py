"""Isolated only; preserve native output and never create a collision contract."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()


def read(p):
    return json.loads(p.read_bytes())


def new(path,obj):
    with path.open('x',encoding='utf-8') as f:
        f.write(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--operation',choices=('probe_observed_state','check_observed_state'),required=True)
    a=p.parse_args(); d=a.root
    assert os.environ.get('INTEGRATED_SANDBOX')=='1'
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    exe=d/'runtime/bin/native_collision_align'
    urdf=d/'models/research/observed_state_measured_camera_collision.urdf'
    srdf=d/'evidence/source_excerpt/native_srdf__alicia_d_descriptions.srdf'
    assets=d/'models/frozen_scene/assets'
    unified=read(d/'evidence/parent/bridge01_restore_identity.json')
    scene=d/'configs/observed_scene.json'
    cmd=[str(exe),str(urdf),str(srdf),a.operation,str(assets)]
    check=a.operation=='check_observed_state'
    request=d/('configs/check_candidate.json' if check else 'configs/probe_observed_state.json')
    val=read(request); assert val['model_hash']==unified['model_sha256']
    assert val['scene_hash']==sha(scene)
    assert val['simulation_time']==unified['simulation_time_s']
    assert val['source_run_id']==unified['source_run_id'] and val['source_step']==unified['source_step']
    assert val['operation']==a.operation and val['units']=={'prismatic':'m','revolute':'rad'}
    assert val['joint_positions']=={k:v['qpos'] for k,v in unified['robot_joints'].items()}
    info={k:{'path':str(p),'sha256':sha(p)} for k,p in [
          ('binary',exe),('urdf',urdf),('srdf',srdf),('request',request),('scene',scene)]}
    if check:
        contract=d/'configs/one_shot_static_fcl_contract.json'
        spec=read(contract)
        assert spec['kind']=='same_state_static_fcl_single_use' and spec['authorized']
        assert spec['max_queries']==1 and spec['issued_unix']<=time.time()<spec['expires_unix']
        assert spec['allowed_pair']==['base_link','observed_support'] and not spec['motion_authority']
        assert all(spec[k+'_sha256']==v['sha256'] for k,v in info.items())
        proof=read(d/'audit/one_shot_qualification.json')
        assert proof['token']['sha256']==sha(contract) and not proof['motion_authority']
        for k, r in proof['qualification_evidence'].items():
            assert sha(d/r['path'])==r['sha256'],k
        for item in proof['dependency_closure']:
            assert sha(Path(item['path']))==item['sha256'],item['path']
        # Unique output path is also guarded in the native program. Model/scene
        # inputs never change after token issuance.
        assert val['objects']==read(scene)['objects']
        info['contract']={'path':str(contract),'sha256':sha(contract)}
        cmd.append(str(contract))
    new(out/'invocation.json',dict(operation=a.operation,argv=cmd,sources=info,zero_physics=True,
        zero_controls=True,cpu_only=True,read_only_native_probe=not check))
    with (out/'native_stdout_raw.log').open('xb') as stdout,(out/'native_stderr.log').open('xb') as stderr:
        r=subprocess.run(cmd,input=request.read_bytes(),stdout=stdout,stderr=stderr,timeout=60,cwd=out)
    if r.returncode!=0:
        new(out/'native_error_receipt.json',dict(returncode=r.returncode,
            status='NATIVE_ERROR_NO_RETRY',collision_result=None))
        return r.returncode
    raw=(out/'native_stdout_raw.log').read_bytes()
    lines=[l for l in raw.splitlines() if l.startswith(b'{')]
    others=[l for l in raw.splitlines() if l and not l.startswith(b'{')]
    assert len(lines)==1 and all(b'[INFO]' in l or b'[WARN]' in l for l in others),'invalid native framing'
    data=json.loads(lines[0]); assert data['operation']==a.operation
    with (out/'native_result.json').open('xb') as f:f.write(lines[0]+b'\n')
    new(out/'native_receipt.json',dict(operation=a.operation,returncode=0,sources=info,
        native_sha256=sha(out/'native_result.json'),raw_sha256=sha(out/'native_stdout_raw.log'),
        motion_authority=False,actuator_writes=0,ctrl_writes=0,mujoco_steps=0,hardware_connections=0))
    return 0


if __name__=='__main__':raise SystemExit(main())
