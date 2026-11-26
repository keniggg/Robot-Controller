"""Falsification check using an independent 65-digit world-frame energy/Jacobian model.
Inputs are already recorded native forward queries. No MuJoCo runtime is imported.
"""
import sys
from pathlib import Path
import mpmath as mp
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from common import *
mp.mp.dps=65
def real(x):return mp.mpf(float(x))
def vec(xs):return mp.matrix([real(a) for a in xs])
def cross(a,b):return mp.matrix([a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]])
def unit_rot(t):
    w,x,y,z=vec(t)
    n=w*w+x*x+y*y+z*z
    return mp.matrix([[1-2*(y*y+z*z)/n,2*(x*y-z*w)/n,2*(x*z+y*w)/n],[2*(x*y+z*w)/n,1-2*(x*x+z*z)/n,2*(y*z-x*w)/n],[2*(x*z-y*w)/n,2*(y*z+x*w)/n,1-2*(x*x+y*y)/n]])
def joint_rot(axis,q):
    x,y,z=axis
    S=mp.matrix([[0,-z,y],[z,0,-x],[-y,x,0]])
    return mp.eye(3)+mp.sin(q)*S+(1-mp.cos(q))*(S*S)
def high_precision(m,model,q,v,r):
    Z=mp.zeros(3,1);base=(mp.eye(3),Z,Z,Z,Z,[])
    nodes={-1:base};axes=[];origins=[]
    M=mp.diag([real(a) for a in model['dof_armature']]);bias=mp.zeros(8,1)
    for i,par in enumerate(m['parent']):
        R0,p0,w0,alpha0,a0,chain=nodes[par]
        axis=vec(m['axis'][i]);frame=R0*unit_rot(m['quat'][i]);ax=frame*axis
        d=R0*vec(m['pos'][i]);om=w0;alpha=alpha0
        if i<6:
            R=frame*joint_rot(axis,q[i]);om=w0+ax*v[i];alpha=alpha0+cross(w0,ax*v[i])
        else:
            R=frame;d+=ax*q[i]
        origin=p0+d;acc=a0+cross(alpha0,d)+cross(w0,cross(w0,d))
        if i>=6:acc+=2*cross(w0,ax*v[i])
        ancestors=chain+[i];nodes[i]=(R,origin,om,alpha,acc,ancestors)
        axes.append(ax);origins.append(origin)
        dcom=R*vec(m['ipos'][i]);com=origin+dcom
        acom=acc+cross(alpha,dcom)+cross(om,cross(om,dcom))
        E=R*unit_rot(m['iquat'][i]);I=E*mp.diag(list(vec(m['inertia'][i])))*E.T
        Jv=mp.zeros(3,8);Jw=mp.zeros(3,8)
        for k in ancestors:
            if k<6:Jw[:,k]=axes[k];Jv[:,k]=cross(axes[k],com-origins[k])
            else:Jv[:,k]=axes[k]
        mass=real(m['mass'][i]);M+=mass*Jv.T*Jv+Jw.T*I*Jw
        bias+=Jv.T*(mass*(acom-vec(m['gravity'])))+Jw.T*(I*alpha+cross(om,I*om))
    act=mp.matrix([real(k)*(t-x)+real(b[2])*y for k,t,x,b,y in zip(m['gains'],r,q,model['actuator_biasprm'],v)])
    smooth=act-bias-mp.matrix([real(k)*y for k,y in zip(model['dof_damping'],v)])
    return M,bias,act,smooth
def main():
    model=get(ROOT/'crb_analysis/model_abi.json')
    src=source('E','nonlinear_invariance/compiled.json');m=get(src)
    assert all(all(x==0 for x in p) for p in model['jnt_pos'])
    full=get(ROOT/'terminal_invariance/strip5_full_domain.json')
    P=mp.matrix([[real(x) for x in row] for row in full['P']]);S=vec(full['scale_D'])
    evidence=ROOT/'crb_analysis/same_state_witnesses.npz'
    receipt=get(ROOT/'crb_analysis/native_abi_audit.json');assert digest(evidence)==receipt['sha256']
    z=np.load(evidence,allow_pickle=False);out=[];bounds=get(ROOT/'roundoff_joint_bounds/joint_coefficient_error.json');violations=[]
    for i,ix,requested in receipt['witnesses']:
        q,v,w,r=[vec(z[k][i]) for k in ('q','v','w','r')]
        ctr=list(full['center_template']);ctr[0]=full['frozen_references'][ix][0]
        a=mp.matrix([(x-real(y))/scale for x,y,scale in zip([*q,*v,*w],ctr,S)])
        mu=(a.T*P*a)[0];assert mu<mp.mpf(1)/1024
        M,bias,act,free=high_precision(m,model,q,v,r)
        def err(a,b):return float(max(abs(x-real(y)) for x,y in zip(a,np.asarray(b).ravel())))
        for term,ideal,native,key in [('M',M,z['M'][i],'mass_abs'),('bias',bias,z['bias'][i],'bias_abs'),('act',act,z['act'][i],'servo_abs'),('free',free,z['free'][i],'free_abs')]:
            for k,(a0,n0,limit) in enumerate(zip(ideal,np.ravel(native),np.ravel(bounds[key]))):
                miss=abs(a0-real(n0))
                if miss>real(limit):
                    violations.append(dict(witness=i,channel=term,element=k,error=float(miss),limit=float(limit)))
        out.append(dict(witness=i,reference_row=ix,generator_radius=requested,P_norm=float(mp.sqrt(mu)),
                        mass_max_abs=err(M,z['M'][i]),bias_max_abs=err(bias,z['bias'][i]),act_max_abs=err(act,z['act'][i]),free_max_abs=err(free,z['free'][i])))
    table('terminal_invariance/independent_spot_checks.csv',out)
    keys=['mass_max_abs','bias_max_abs','act_max_abs','free_max_abs']
    put('terminal_invariance/independent_regression.json',dict(cases=len(out),maxima={k:max(row[k] for row in out) for k in keys},inputs={str(src.relative_to(VERS)):digest(src),str(evidence.relative_to(ROOT)):digest(evidence)},arithmetic='mpmath 65 decimal digits. Generalized forces assembled from body Jacobians, COM kinetic energy and world-axis inertial wrenches. Same compiled binary constants, unit quaternions. Numerical falsification check only.',component_violations=violations,bound_sha256=digest(ROOT/'roundoff_joint_bounds/joint_coefficient_error.json'),included_in_theorem=False,new_forward_calls=0,native_steps=0))
if __name__=='__main__':main()
