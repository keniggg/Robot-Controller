"""Static balance for the finite-impedance single equality; no dynamics or integration API."""
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from scipy.optimize import root
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from sources import j,verified,save,write_rows,sha

def matrix(rot):
    return rot.as_matrix() if hasattr(rot, "as_matrix") else rot.as_dcm()

def vector(node,key,default):
    return np.fromstring(node.attrib.get(key,default),sep=' ')

def gravity(q,tree):
    gq=np.zeros(8)
    def walk(node, op, rot, ancestors):
        a=node.find('joint')
        pos=op+rot@vector(node,'pos','0 0 0')
        w,x,y,z=vector(node,'quat','1 0 0 0')
        R=rot@matrix(Rotation.from_quat([x,y,z,w]))
        chain=list(ancestors)
        if a is not None:
            name=a.attrib['name'];i=int(name[5:])-1 if name.startswith('Joint') else {'left_finger':6,'right_finger':7}[name]
            axis=vector(a,'axis','0 0 1')
            assert np.array_equal(vector(a,'pos','0 0 0'),np.zeros(3))
            worldaxis=R@axis
            chain.append((i,pos.copy(),worldaxis))
            if i<6:R=R@matrix(Rotation.from_rotvec(axis*q[i]))
            else:pos=pos+worldaxis*q[i]
        inertia=node.find('inertial')
        if inertia is not None:
            com=pos+R@vector(inertia,'pos','0 0 0')
            for i,origin,direction in chain:
                dz=np.cross(direction,com-origin)[2] if i<6 else direction[2]
                gq[i]+=9.81*float(inertia.attrib['mass'])*dz
        for child in node.findall('body'):walk(child,pos,R,chain)
    for child in tree.find('worldbody').findall('body'):walk(child,np.zeros(3),np.eye(3),[])
    return gq

def main():
    p=verified('prep','models/stop_bench/model.xml');tree=ET.parse(p).getroot()
    d=j(verified('a','reachable_sets/zero_step_dynamics.json'))
    ref=np.array(d['reference_q8']);k=np.array(d['kp']);g0=gravity(ref,tree)
    assert np.max(abs(g0-d['static']['gravity_gradient_reference']))<2e-12
    H=np.array(j(verified('a','reachable_sets/reachable_set_model.json'))['hessian_upper_abs'])
    hw=np.array(j(verified('a','local_safe_domain/local_safe_domain_certificate.json'))['actual_half_width'])
    variation=H@hw
    J=np.array(d['static']['initial_constraint']['efc_J'][0]);assert list(J)==[0]*6+[1,1]
    lo,hi,width,mid,power=d['eq_solimp'][0];assert mid==.5 and power==2
    tc,zeta=d['eq_solref'][0]
    K=1/(hi*max(tc,2*d['timestep_s'])*zeta)**2
    R0=1/d['static']['initial_constraint']['efc_D'][0]
    diag=R0*lo/(1-lo)
    def force(e):
        x=min(abs(e)/width,1)
        imp=lo+(hi-lo)*(2*x*x if x<=.5 else 1-2*(1-x)**2)
        R=(1-imp)*diag/imp
        return -K*imp*e/R
    results=[]
    for label,shift in [('center',0.),('W1',.00015),('W2',-.00015)]:
        r=ref.copy();r[0]+=shift
        def balance(q):
            return gravity(q,tree)+k*(q-r)-J*force(J@q)
        ans=root(balance,r,tol=1e-12)
        q=ans.x; err=balance(q)
        assert np.linalg.norm(err)<1e-10 and np.all(abs(q-ref)<hw)
        assert np.all(abs(k*(q-r)) < np.array(d['force_range'])[:,1])
        results.append(dict(reference=label,shift_J1_rad=shift,root_q8=q.tolist(),
             offset_q8=(q-r).tolist(),e_m=float(J@q),lambda_N=float(force(J@q)),
             force_residual_Nm_N=err.tolist(),gravity_Nm_N=gravity(q,tree).tolist()))
    necessary=[]
    for i in range(6):
        # Conditional on predecessor gravitational Hessian envelope; central numeric calibration separately recorded.
        signed=(float(g0[i]-variation[i]),float(g0[i]+variation[i]))
        necessary.append(dict(axis=i+1,gravity_at_center_Nm=g0[i],gravity_variation_bound_Nm=variation[i],
            force_low_Nm=signed[0],force_high_Nm=signed[1],equilibrium_offset_low_rad=-signed[1]/k[i],
            equilibrium_offset_high_rad=-signed[0]/k[i],scope='exact-solve static force balance in frozen geometry; limits inactive'))
    write_rows('settling_bounds/arm_equilibrium_required.csv',necessary)
    save('settling_bounds/static_equilibrium.json',dict(model_sha256=sha(p),model='one soft bilateral equality, exact static force-balance only',
       governing='G(q)+Kp(q-r)-J^T*lambda=0; lambda=-K*I(e)*e/R(e) only when a=v=0; J=(0,..,0,1,1)',
       native_gravity_anchor_max_difference=float(max(abs(g0-d['static']['gravity_gradient_reference']))),
       equilibrium_points=results,all_prefix_argument='All lawful prefixes differ only in Joint1, whose rotation about the gravity axis preserves the gravity gradient in joint coordinates. Translate only Joint1 of the centre equilibrium.',
       force_saturated_at_equilibrium=False,strict_curvature_lower_scaled_inherited=j(verified('a','reachable_sets/reachable_set_model.json'))['beta_lower_with_rounding_cushion'],
       qualification='A numerical stationary solution for the exact constraint-balance equations. It supplies a target for a convergence proof, not a time bound or a dynamic rollout.',
       physical_settle_speed_contract=None,arm_settle_time_upper_s=None,finger_settle_time_upper_s=None,all_settled_upper_s=None,hold_end_upper_s=None,
       speed_envelope_all_native_phases=None,acceleration_envelope_all_native_phases=None,new_native_steps=0))
    print('static zero-speed finite-equality equilibrium, offsets:',results[0]['offset_q8'],'e (m)',results[0]['e_m'])

if __name__=='__main__':main()
