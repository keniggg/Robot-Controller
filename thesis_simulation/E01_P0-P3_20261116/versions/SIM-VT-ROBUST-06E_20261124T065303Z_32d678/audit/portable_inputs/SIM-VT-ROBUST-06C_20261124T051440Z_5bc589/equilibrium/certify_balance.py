"""Enclose the exact static force-balance root for the frozen binary reference.

Coordinates use rad and m as the declared numerical SI basis. Positive definiteness
is used for existence/uniqueness of a static root, not a time convergence claim.
"""
import json, math, sys
from fractions import Fraction as F
from pathlib import Path
import numpy as np
import mpmath as mp

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
sys.path.insert(0,str(ROOT/'geometry_binding'))
from common import model, mj, lo, hi, sha, XML
from design import read, save, sealed, PRE, B, write_table

iv=mp.iv
iv.dps=70
def p(x):return iv.mpf(float(x))
def vec(a):return iv.matrix([p(x) for x in a])
def norm2(a):return sum(x*x for x in a)
def cross(a,b):return iv.matrix([a[(i+1)%3]*b[(i+2)%3]-a[(i+2)%3]*b[(i+1)%3] for i in range(3)])
def skew(k):return iv.matrix([[0,-k[2],k[1]],[k[2],0,-k[0]],[-k[1],k[0],0]])
def rot_quat(quat):
    raw=vec(quat);raw=raw/iv.sqrt(norm2(raw));w,x,y,z=raw;K=skew([x,y,z])
    return iv.eye(3)+2*w*K+2*K*K
def joint_rotation(axis,q):
    K=skew(axis);return iv.eye(3)+iv.sin(q)*K+(1-iv.cos(q))*K*K
def endpoints(x):
    return [float(np.nextafter(float(x.a),-np.inf)),float(np.nextafter(float(x.b),np.inf))]

def gradient(q):
    """Differentiate the exact rigid-body gravitational potential, per compiled frame."""
    R=[iv.eye(3)];T=[vec([0,0,0])];line=[[]];grad=[p(0) for _ in range(8)]
    for b in range(1,model.nbody):
        parent=model.body_parentid[b]
        t=T[parent]+R[parent]*vec(model.body_pos[b])
        r=R[parent]*rot_quat(model.body_quat[b]);chain=list(line[parent])
        for j in range(model.body_jntadr[b],model.body_jntadr[b]+model.body_jntnum[b]):
            axis=vec(model.jnt_axis[j]);world=r*axis
            chain.append((j,t,world))
            qj=p(q[j])-p(model.qpos0[j])
            if j<6:r=r*joint_rotation(axis,qj)
            else:t=t+world*qj
        com=t+r*vec(model.body_ipos[b])
        for j,origin,direction in chain:
            deriv=cross(direction,com-origin)[2] if j<6 else direction[2]
            grad[j]+=p(model.body_mass[b])*p(-model.opt.gravity[2])*deriv
        R.append(r);T.append(t);line.append(chain)
    return grad

def curvature_lower():
    # Exact L1 overbounds for rigid segment lengths and all double angle derivatives.
    f=lambda x:F.from_float(float(x))
    l1=lambda a:sum(abs(f(x)) for x in a)
    h=[[F(0) for _ in range(8)] for _ in range(8)]
    joints={int(b):j for j,b in enumerate(model.jnt_bodyid)}
    def contribution(anc,val):
        for i in anc:
            for j in anc:h[i][j]+=val
    for b in range(1,model.nbody):
        mg=f(model.body_mass[b])*f(-model.opt.gravity[2]);up=b;chain=[]
        while up:
            chain.append(up);up=model.body_parentid[up]
        anc=[]
        for body in reversed(chain):
            contribution(anc,mg*l1(model.body_pos[body]))
            if body not in joints:continue
            j=joints[body]
            if j<6:anc.append(j)
            else:
                contribution(anc,mg*max(abs(f(lo[j])),abs(f(hi[j]))))
                for i in anc:h[i][j]+=mg;h[j][i]+=mg
        contribution(anc,mg*l1(model.body_ipos[b]))
    # No cancellation or gravity-yaw symmetry is needed for this weaker bound.
    k=model.actuator_gainprm[:,0]
    lower=min(f(k[j])-sum(h[j]) for j in range(8))
    return lower,[[float(np.nextafter(float(x),np.inf)) for x in row] for row in h]

def residual(q,ref):
    g=gradient(q)
    e=p(q[6])+p(q[7])
    dmin,dmax,w,mid,power=(p(x) for x in model.eq_solimp[0])
    assert float(abs(e).b)<float(w.a)/2 and model.eq_solimp[0,3]==.5 and model.eq_solimp[0,4]==2
    # First segment of the native two-sided impedance law. At rest Ja=Jv=0.
    imp=dmin+(dmax-dmin)*2*(e/w)**2
    w0=sum(p(x) for x in model.dof_invweight0[6:])
    reg=(1-imp)*w0/imp;tc=p(max(model.eq_solref[0,0],2*model.opt.timestep));z=p(model.eq_solref[0,1])
    restoring=e*imp/reg/(dmax*tc*z)**2
    return [g[i]+p(model.actuator_gainprm[i,0])*(p(q[i])-p(ref[i]))+(restoring if i>5 else 0) for i in range(8)]
def main():
    tag=read(HERE/'bound_candidate.json')
    expected=read(HERE/'three_equilibria.json')
    m,H=curvature_lower();mu=float(np.nextafter(float(m),-np.inf))
    assert mu>0
    result={};rows=[]
    for label in ['A_original_reference','B_adjusted_reference']:
        d=expected[label];q=np.array(d['q8']);ref=np.array(d['reference_q8'])
        rr=residual(q,ref)
        absres=iv.sqrt(sum(x**2 for x in rr))
        root_radius=endpoints(absres/p(mu))[1]
        # The numerical predecessor root of A is slightly inexact; this check
        # certifies both using the same operator and actual command identity.
        box_slack=np.min(np.minimum(q-lo,hi-q));assert root_radius*2<box_slack
        # In this open ball encoder/reference/actuator saturation, stops and contacts are absent.
        assert np.all((abs(q-ref)+2*root_radius)*model.actuator_gainprm[:,0] < model.actuator_forcerange[:,1])
        # Finite eq: -lambda(e) is odd nondecreasing globally as impedance increases
        # with |e|. Its derivative is nonnegative, so its rank-one Hessian is PSD.
        for i,val in enumerate(rr):
            l,u=endpoints(val);rows.append(dict(configuration=label,axis=i+1,force_lower=l,force_upper=u,units='Nm' if i<6 else 'N'))
        result[label]=dict(root_error_upper_coordinate_norm=root_radius,static_balance_residual_norm_upper=endpoints(absres)[1],
             unsaturated_verified_in_ball=True,min_distance_to_domain_face=float(box_slack),real_balance_root_in_domain=True)
    urdf=next(Path(z['path']) for z in read(sealed(PRE/'geometry/source_hashes.json')) if z['path'].endswith('.urdf'))
    srdf=next(Path(z['path']) for z in read(sealed(PRE/'geometry/source_hashes.json')) if z['path'].endswith('.srdf'))
    import xml.etree.ElementTree as ET
    u=ET.parse(sealed(urdf)).getroot()
    raw=[]
    for i in range(8):
        name=model.joint(i).name
        j=u.find("joint[@name='"+name+"']");limits=j.find('limit');mimic=j.find('mimic')
        assert [float(limits.attrib[k]) for k in ('lower','upper')]==list(model.jnt_range[i])
        raw.append(dict(joint=name,urdf_name=urdf.name,urdf_lower=limits.get('lower'),urdf_upper=limits.get('upper'),mujoco_low=model.jnt_range[i,0],
             mujoco_high=model.jnt_range[i,1],ref_low=model.actuator_ctrlrange[i,0],ref_high=model.actuator_ctrlrange[i,1],
             observed_state_urdf_mimic=str(mimic.attrib) if mimic is not None else 'absent',native_equality='A_urdf_finger_mimic' if i>=6 else ''))
    write_table('equilibrium_search/urdf_mechanical_command_limits.csv',raw)
    write_table('equilibrium/static_force_interval.csv',rows)
    save('equilibrium/root_certificate.json',dict(status='PASS_EXACT_REAL_STATIC_EQUILIBRIUM',model_sha256=sha(XML),
       actual_frozen_state=tag['state_vector_sha256'],domain_sha256=sha(ROOT/'geometry_binding/local_safe_domain.json'),
       source_urdf_sha256=sha(urdf),source_srdf_sha256=sha(sealed(srdf)),domain_Hg_abs_upper_exact_rounded_out=H,
       strong_monotonicity_lower_in_SI_coordinates=mu,uniform_bounds_scope='zero speed; finite static equality; specified frozen reference; inactive command and force clamps near each root',
       rationale='Gravity-plus-position-servo Hessian bounded below by Gershgorin using absolute chain lever sums. Elastic static equality contributes PSD rank-one because -lambda(e) is nondecreasing. On a ball of radius strictly greater than residual/mu the gradient points outward; continuous potential attains its minimum in the interior. Strong convexity implies uniqueness and the residual/mu error bound.',
       qualification='Exact real static force-balance equations in compiled geometry; float Newton/implicitfast discrete map at the selected binary64 representative separately audited. No finite-time stability or native bitwise fixed point is inferred.',
       numerical_point_native_qacc=tag['data']['qacc'],equality_flag=tag['eq_active'],certified_roots=result,interval_decimal_digits=iv.dps,
       staticFCL_sha256=sha(ROOT/'geometry_binding/fcl_readback.json'),pair_continuous_sha256=sha(ROOT/'geometry_binding/geometry_proof.json')))
    print(mu,result)
if __name__=='__main__':main()
