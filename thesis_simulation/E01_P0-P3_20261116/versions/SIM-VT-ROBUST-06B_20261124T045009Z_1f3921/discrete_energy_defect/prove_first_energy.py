"""Evaluate a continuous mathematical energy by directed intervals on a certified native first image.
Reads endpoints; contains no transition operator and imports no physics execution API.
"""
import csv
import hashlib
import json
import math
from fractions import Fraction
from pathlib import Path

import mpmath as mp
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
PRE=ROOT.parent/'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20'
mp.iv.dps=70
iv=mp.iv
def read(p):return json.loads(p.read_bytes())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def exact(n):
    v=Fraction(n)
    return iv.mpf(v.numerator)/iv.mpf(v.denominator)
def box(v):
    if hasattr(v,'_mpi_'):return v
    if isinstance(v,list):return iv.mpf([exact(v[0]).a,exact(v[1]).b])
    return exact(v)
def enclose(v):
    return [float(np.nextafter(float(v.a),-np.inf)),float(np.nextafter(float(v.b),np.inf))]
def mv(A,v):return [sum(a*b for a,b in zip(row,v)) for row in A]
def add(a,b):return [x+y for x,y in zip(a,b)]
def scale(k,a):return [k*x for x in a]
def dot(a,b):return sum(x*y for x,y in zip(a,b))
def cross(a,b):return [a[(i+1)%3]*b[(i+2)%3]-a[(i+2)%3]*b[(i+1)%3] for i in range(3)]
def tq(q,v):
    a=q[1:];r=cross(a,v)
    return add(v,scale(2/dot(q,q),add(scale(q[0],r),cross(a,r))))
def quatR(q):return list(zip(*[tq(q,v) for v in ID]))
def mm(A,B):return list(zip(*[mv(A,col) for col in zip(*B)]))
def jointR(axis,angle):
    c=iv.cos(angle);s=iv.sin(angle)
    return list(zip(*[add(add(scale(c,w),scale(s,cross(axis,w))),scale((1-c)*dot(axis,w),axis)) for w in ID]))
ID=[[exact(int(i==j)) for j in range(3)] for i in range(3)]
ZERO=[exact(0)]*3
# Use data compiled from the same MJCF rather than rounded values printed in the XML.
# The helper reads only MjModel parameters; there are no MjData or dynamic API calls.
import os,sys
old=ROOT.parent/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04'
lock=read(old/'restore_design/locked_inputs.json')['inputs']
cfg=read(Path(lock['runtime_configuration']['path']))
assert sha(Path(lock['runtime_libmujoco.so.3.2.3']['path']))==lock['runtime_libmujoco.so.3.2.3']['sha256']
os.environ['MUJOCO_GL']='disable'
sys.path.insert(0,cfg['mujoco_path'])
import mujoco as mj
xml=PRE/'audit/frozen_parent/models/stop_bench/model.xml'
m=mj.MjModel.from_xml_path(str(xml))
local=read(PRE/'local_safe_domain/local_safe_domain_certificate.json')
s=read(ROOT/'soft_constraint_energy/whole_domain_storage.json')
boundary=read(ROOT/'interval_transition/first_boundary.json')
assert sha(xml)==s['model_sha256']==local['model_sha256']
assert boundary['initial']==s['source_state_sha256'] and boundary['path_sha256']==s['path_sha256']
assert np.all(m.jnt_pos==0) and np.all(m.qpos0==0) and not np.any(m.dof_armature)
qref=[exact(v) for v in boundary['state_step0']['ctrl']]
assert boundary['state_step0']['ctrl']==boundary['state_first_boundary']['ctrl']
def energy(sample,components=False):
    q=[box(x) for x in sample['q']]
    v=[box(x) for x in sample['v']]
    frames={0:(ZERO,ID,ZERO,ZERO)}
    bodies=[]
    grav=[exact(i) for i in m.opt.gravity]
    U=exact(0);T=exact(0)
    for j,b in enumerate(m.jnt_bodyid):
        p,R,vel,omega=frames[int(m.body_parentid[b])]
        base_rot=mm(R,quatR([exact(y) for y in m.body_quat[b]]))
        axis_local=[exact(y) for y in m.jnt_axis[j]]
        u=mv(base_rot,axis_local)
        lever=mv(R,[exact(y) for y in m.body_pos[b]])
        if j<6:
            rot=mm(base_rot,jointR(axis_local,q[j]))
            pt=add(p,lever);vb=add(vel,cross(omega,lever));wb=add(omega,scale(v[j],u))
        else:
            lever=add(lever,scale(q[j],u));rot=base_rot
            pt=add(p,lever);vb=add(add(vel,cross(omega,lever)),scale(v[j],u));wb=omega
        frames[b]=(pt,rot,vb,wb)
        rc=mv(rot,[exact(y) for y in m.body_ipos[b]])
        center=add(pt,rc);vc=add(vb,cross(wb,rc))
        principal=mm(rot,quatR([exact(y) for y in m.body_iquat[b]]))
        wb_local=mv(list(zip(*principal)),wb)
        mass=exact(m.body_mass[b]);inertia=[exact(y) for y in m.body_inertia[b]]
        bodies.append((mass,inertia,vc,wb_local))
        U-=mass*dot(center,grav)
        T+=(mass*sum(x**2 for x in vc)+sum(I*w**2 for I,w in zip(inertia,wb_local)))/2
    spring=sum(exact(k)*(x-r)**2 for k,x,r in zip(m.actuator_gainprm[:,0],q,qref))/2
    e=q[6]+q[7];klo,khi=s['k_position_N_m']
    storage=iv.mpf([exact(klo).a,exact(khi).b])*e**2/2
    return bodies if components else dict(kinetic=T,gravity=U,spring=spring,soft_position=storage)
def main():
    e0=energy(boundary['state_step0']);e1=energy(boundary['state_first_boundary'])
    d={k:e1[k]-e0[k] for k in e0};total=sum(d.values())
    assert float(total.b)<0 and float(total.a)>-.0001 and float(total.b)<-.00002
    out=dict(status='PASS_FIRST_NATIVE_EDGE_ONLY',scope='real analytic energy on the certified native binary64 coordinate/velocity image',
        image='interval_transition/first_boundary.json',image_sha256=sha(ROOT/'interval_transition/first_boundary.json'),model_sha256=sha(xml),
        source_state_sha256=boundary['initial'],path_sha256=boundary['path_sha256'],storage_bound_sha256=sha(ROOT/'soft_constraint_energy/whole_domain_storage.json'),
        interval_decimal_digits=iv.dps,mpmath_version=mp.__version__,dt_s=.002,native_edge_count=1,
        reference_change_J=0,external_work_J=0,delta_J={k:enclose(z) for k,z in d.items()},total_defect_J=enclose(total),
        positive_defect_strict_upper_J=0.0,remaining_edges_proved_by_this_energy_check=0,executed_mj_steps=0)
    (HERE/'first_native_energy.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
    with (HERE/'first_native_energy.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['quantity','lower_J','upper_J'])
        for k,x in out['delta_J'].items():w.writerow([k,*x])
        w.writerow(['total',*out['total_defect_J']]);w.writerow(['positive_part',0.,0.])
    print(out['total_defect_J'])

if __name__=='__main__':main()
