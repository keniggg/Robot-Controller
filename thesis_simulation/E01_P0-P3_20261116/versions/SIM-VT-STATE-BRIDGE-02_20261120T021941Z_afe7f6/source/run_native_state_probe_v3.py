"""Read-only frontend for the native RobotState probes. No collision or planning."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess

def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def save(p,value):
    with p.open('x',encoding='utf-8') as f:
        f.write(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n')

def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--root',type=Path,required=True)
    a.add_argument('--kind',choices=('original','observed'),required=True)
    a.add_argument('--binary',type=Path,required=True)
    a.add_argument('--urdf',type=Path,required=True)
    a.add_argument('--srdf',type=Path,required=True)
    a.add_argument('--mesh-root',type=Path,required=True)
    options=a.parse_args()
    root=options.root
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise ValueError('Original offline isolation required')
    if options.kind=='observed':
        v=json.loads((root/'evaluation/original_model_decision.json').read_bytes())
        if v['observed_variant_needed'] is not True:
            raise ValueError('Original model decision has not qualified variant creation')
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    operation=f'probe_{options.kind}_state'
    req=root/'configs'/f'{operation}.json'
    value=json.loads(req.read_bytes())
    snapshot=json.loads((root/'evidence/parent/settled_snapshot.json').read_bytes())
    restore=json.loads((root/'evidence/parent/bridge01_restore_identity.json').read_bytes())
    if (value['operation']!=operation or value['units']!={'prismatic':'m','revolute':'rad'}
            or value['model_hash']!=snapshot['model_sha256'] or value['scene_hash']!=snapshot['scene']['sha256']
            or value['source_step']!=snapshot['source_step'] or value['source_run_id']!=snapshot['source_run_id']
            or value['simulation_time']!=snapshot['source_simulated_seconds']
            or value['joint_positions']!={n:snapshot['qpos'][j['qpos_address']] for n,j in restore['robot_joints'].items()}):
        raise ValueError('Lossless source state is required; rejecting probe')
    command=[str(options.binary),str(options.urdf),str(options.srdf),operation,str(options.mesh_root)]
    sources={k:{'path':str(p),'sha256':digest(p)} for k,p in [
        ('binary',options.binary),('urdf',options.urdf),('srdf',options.srdf),('request',req)]}
    save(out/'probe_invocation.json',dict(operation=operation,sources=sources,argv=command))
    with (out/'native_stdout_raw.log').open('xb') as so, (out/'native_stderr.log').open('xb') as se:
        result=subprocess.run(command,input=req.read_bytes(),stdout=so,stderr=se,timeout=45)
    if result.returncode:
        return result.returncode
    # A well-formed native return is captured verbatim; decision is independent.
    # Preserve native stdout as emitted. ROS console may print an INFO prefix.
    raw=(out/'native_stdout_raw.log').read_bytes()
    json_lines=[l for l in raw.splitlines() if l.startswith(b'{')]
    others=[l for l in raw.splitlines() if l and not l.startswith(b'{')]
    if len(json_lines)!=1 or any(b'[INFO]' not in l for l in others):
        raise ValueError('Unexpected native output framing')
    parsed=json.loads(json_lines[0])
    if parsed['operation']!=operation:
        raise ValueError('Native operation mismatch')
    with (out/'native_stdout.json').open('xb') as f:
        f.write(json_lines[0]+b'\n')
    save(out/'probe_receipt.json',dict(operation=operation, native_output_keys=sorted(parsed),
        observed_state=value,sources=sources,raw_sha256=digest(out/'native_stdout.json'),
        framed_stdout_sha256=digest(out/'native_stdout_raw.log'),returncode=result.returncode,observed_only=True,motion_authority=False,fcl_requested=False,
        new_mujoco_steps=0,ctrl_writes=0,actuator_target_writes=0,hardware_connections=0))
    return 0

if __name__=='__main__':
    raise SystemExit(main())
