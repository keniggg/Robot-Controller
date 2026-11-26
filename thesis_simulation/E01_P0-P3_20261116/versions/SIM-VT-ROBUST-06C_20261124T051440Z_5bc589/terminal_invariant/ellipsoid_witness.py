"""Point falsifiers on the frozen P-ellipsoid; exact rational tests on all binary64 outputs."""
import csv, itertools, json, math, sys
from fractions import Fraction as F
from pathlib import Path
here=Path(__file__).resolve().parent
sys.path.insert(0,str(here.parent/'interval_transition'))
import static_map as sm
import numpy as np

def main():
    eq=sm.read(here.parent/'equilibrium/bound_candidate.json')
    ref=np.asarray(eq['reference_q8']);center=np.r_[eq['q8'],np.zeros(16)]
    config=sm.read(here/'ellipsoid_certificate.json')
    r=config['ellipsoid_radius'];tau=config['required_nonlinear_plus_binary_plus_center_offset_max_Pnorm']
    par=here/'ellipsoid_parameters.npz'
    with np.load(par) as f:P=f['P'];D=f['state_scale'];A=f['frozen_jacobian']
    assert np.array_equal(P,P.T)
    pr=[[F(float(v)) for v in row] for row in P];ar=[[F(float(v)) for v in row] for row in A]
    dr=[F(float(v)) for v in D];cr=[F(float(v)) for v in center]
    def squared(vec):
        z=[a/d for a,d in zip(vec,dr)]
        return sum(z[i]*sum(p*zz for p,zz in zip(row,z)) for i,row in enumerate(pr))
    def delta(a):return [F(float(y))-cx for y,cx in zip(a,cr)]
    def decimal_bounds(val):
        # Enclose sqrt rational by checking adjacent float squares exactly.
        s=math.sqrt(float(val))
        lo=s;hi=s
        while F(lo)**2>val:lo=np.nextafter(lo,0.)
        while F(hi)**2<val:hi=np.nextafter(hi,math.inf)
        return float(lo),float(hi)
    unit=np.eye(24)
    # Directions frozen by structure, before looking at any point output.
    directions=[('arm_q2',unit[1]),('arm_q3',unit[2]),('v1',unit[8]),('v2v3',unit[9]+unit[10]),
                ('v6',unit[13]),('sliders_v_common',unit[14]+unit[15]),('sliders_v_difference',unit[14]-unit[15]),
                ('sliders_q_common',unit[6]+unit[7]),('warm_sliders_common',unit[22]+unit[23]),
                ('warm_arm3',unit[18])]
    _,ep=np.linalg.eigh(P);L=np.linalg.cholesky(P).T
    As=A*D[None,:]/D[:,None]
    _,_,V=np.linalg.svd(L@As@np.linalg.inv(L))
    directions += [('P_lowest',ep[:,0]),('P_highest',ep[:,-1]),('max_linear_gain',np.linalg.solve(L,V[0]))]
    output=[];records=[];actual_outside=0;over=0
    for name,direction in directions:
        for sign in [1,-1]:
            z=sign*direction*(.999999*r)/np.sqrt(direction@P@direction)
            x=center+z*D;dx=delta(x);sxin=squared(dx)
            assert sxin<F(r)**2
            y=sm.evaluate(x[:8],x[8:16],x[16:],ref,0.)
            dy=delta(y);sqout=squared(dy)
            re=[a-sum(b*c for b,c in zip(row,dx)) for a,row in zip(dy,ar)]
            sqerr=squared(re)
            ins=decimal_bounds(sxin);outs=decimal_bounds(sqout);errs=decimal_bounds(sqerr)
            over+=sqerr>F(tau)**2;actual_outside+=sqout>F(r)**2
            tag=name+('+' if sign==1 else '-')
            rec=dict(direction=tag,source=sm.vhash(x),image=sm.vhash(y),input_Pnorm_lo=ins[0],input_Pnorm_hi=ins[1],
                image_Pnorm_lo=outs[0],image_Pnorm_hi=outs[1],remainder_Pnorm_lo=errs[0],remainder_Pnorm_hi=errs[1],
                exceeds_sufficient_remainder=bool(sqerr>F(tau)**2),exits_ellipsoid=bool(sqout>F(r)**2))
            output.append(rec);records.append((x,y))
    sm.csvout(here/'ellipsoid_witness_points.csv',output)
    np.savez_compressed(here/'ellipsoid_witness_points.npz',source=np.array([x for x,y in records]),image=np.array([y for x,y in records]),
                        ref=ref,center=center)
    worst=max(output,key=lambda a:a['remainder_Pnorm_lo']);farthest=max(output,key=lambda a:a['image_Pnorm_lo'])
    sm.write(here/'ellipsoid_witness_result.json',dict(reference_row=0,protocol='13 preselected directions, both signs, 0.999999 R; exact fractions of all 24 encoded input/output coordinates and all P,A,D elements; detached static queries only',
      parameters_sha256=sm.sha(par),operator_sha256=sm.sha(here.parent/'interval_transition/static_map.py'),
      source_design_sha256=sm.sha(here/'ellipsoid_witness.py'),frozen_certificate_sha256=sm.sha(here/'ellipsoid_certificate.json'),
      rows=len(output),points_with_remainder_above_sufficient_threshold=over,points_outside_ellipsoid=actual_outside,
      radius=r,sufficient_residual=tau,largest_tested_remainder=worst,largest_tested_image=farthest,
      consequence='Any strict excess disproves this model of uniform small remainder as a route to certification. Only a strict image outside directly disproves invariance. No finite all-inside sample certifies the ellipsoid.',
      additional_static_queries=sm.coef_calls,physical_integrations=0,external_dispatches=0))
    print('Rows',len(output),'above',over,'outside',actual_outside,'max error',worst,'largest image',farthest)
if __name__=='__main__':main()
