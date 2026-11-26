"""Offline KDL IK and FK check for the 70 recorded tool poses. No ROS client."""
from pathlib import Path
import json
from collections import Counter
from xml.etree import ElementTree as ET

import numpy as np
import PyKDL as K
import yaml

root = Path('/home/zhuyupei/alicia_wa_full')
out = Path(__file__).resolve().parent
maintenance = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
archive = maintenance / 'handeye_pair_grasp_20261124T062039.820252Z_eb643972795f48b19e40b03fa7f4e8b4'
deployment = maintenance / 'handeye_pair_deployment_20261124_a01'
models = root / '.worktrees/protocol-v3-upgrade/.runtime/candidate_models/current_assembly_20261124_a01'
before = json.loads((deployment / 'parameters.before.json').read_text())
audit = json.loads((archive / 'observation_request_208_audit.json').read_text())
diag = audit['observation_failure_diagnostics']

def transform(cfg):
    return K.Frame(K.Rotation.Quaternion(*cfg['rotation_xyzw']), K.Vector(*cfg['translation_xyz']))

def chain(xml):
    c = K.Chain()
    limits = []
    for j in ET.fromstring(xml).findall('joint'):
        if j.get('name') in ('left_finger', 'right_finger'): continue
        origin = j.find('origin')
        vec = lambda key: list(map(float, origin.get(key).split()))
        rotation = K.Rotation.RPY(*vec('rpy'))
        trans = K.Vector(*vec('xyz'))
        frame = K.Frame(rotation, trans)
        if j.get('type') == 'fixed':
            joint = K.Joint()
        else:
            axis = K.Vector(*map(float,j.find('axis').get('xyz').split()))
            joint = K.Joint(j.get('name'), trans, rotation * axis, K.Joint.RotAxis)
            limits.append([float(j.find('limit').get(k)) for k in ('lower','upper')])
        c.addSegment(K.Segment(j.find('child').get('link'),joint,frame))
    return c, np.array(limits).T

def arr(q):
    a = K.JntArray(len(q))
    for i,v in enumerate(q): a[i]=float(v)
    return a

def kmat(m):
    m=np.asarray(m)
    return K.Frame(K.Rotation(*m[:3,:3].flatten()),K.Vector(*m[:3,3]))

def evaluate(xml, mounts, targets, start, trials=16):
    c,(lo,hi)=chain(xml)
    ik = K.ChainIkSolverPos_LMA(c,1e-8,240,1e-14)
    fk = K.ChainFkSolverPos_recursive(c)
    rng=np.random.RandomState(815)
    seeds=[arr(q) for q in [start,(lo+hi)/2,*rng.uniform(lo,hi,size=(trials-2,6))]]
    seen = []
    for goal in targets:
        target=kmat(goal)*mounts
        best=None
        hits=0
        for seed in seeds:
            q=K.JntArray(6)
            ik.CartToJnt(seed,target,q)
            values=(np.asarray(list(q))+np.pi)%(2*np.pi)-np.pi
            result=K.Frame(); fk.JntToCart(arr(values),result)
            err=K.diff(result,target)
            if err.vel.Norm()>1e-4 or err.rot.Norm()>1e-3: continue
            over = float(np.maximum(0, np.maximum(lo-values,values-hi)).max())
            if best is None or over < best['max_violation_rad']:
                best={'max_violation_rad':over,'worst_joint':int(np.argmax(np.maximum(lo-values,values-hi)))+1,'q':values.tolist()}
            hits += int(over==0)
            if hits: break
        seen.append({'within_limits':hits>0,'best':best})
    return seen

if __name__=='__main__':
    urdfs={'new':next(models.glob('*.urdf')).read_text(),'old':before['/robot_description']}
    xs={'new':transform(yaml.safe_load((models/'handeye_config.yaml').read_text())['handeye']), 'old':transform(before['/handeye'])}
    poses=[c['base_from_tool'] for c in diag['observation_candidates']]
    q=diag['joint_space_fk_search']['audit']['current_joint_positions']
    result={}
    for model,xml in urdfs.items():
        c,_=chain(xml); fk=K.ChainFkSolverPos_recursive(c); f=K.Frame(); fk.JntToCart(arr(q),f)
        mat=[[f[i,j] for j in range(4)] for i in range(3)]+[[0.,0.,0.,1.]]
        assert evaluate(xml,K.Frame(),[mat],q)[0]['within_limits']
        for eye,mount in xs.items():
            rows=evaluate(xml,xs['new']*mount.Inverse(),poses,q)
            result[model+'URDF_'+eye+'Eye']=rows
            print(model,eye,'exact_bounded',sum(r['within_limits'] for r in rows),'out_of_limit',dict(Counter(r['best']['worst_joint'] for r in rows if r['best'] and not r['within_limits'])),'unresolved',sum(r['best'] is None for r in rows),flush=True)
    (out/'ik_compare.json').write_text(json.dumps(result,indent=1)+'\n')
