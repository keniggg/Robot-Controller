"""Independent exact-rational boundary checks for the represented ellipsoid and conservative Schur test."""
from fractions import Fraction as F
from pathlib import Path
import sys, math
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from io06d import ROOT,get,put,sha

def neighbors(square):
    value=math.sqrt(float(square))
    while F(value)**2>square: value=np.nextafter(value,-math.inf)
    while F(np.nextafter(value,math.inf))**2<=square: value=np.nextafter(value,math.inf)
    return value,np.nextafter(value,math.inf)

def main():
    path=ROOT/'nonlinear_invariance/quiet_parameters.npz'
    receipt=get(ROOT/'terminal_sets/terminal_set_certificate.json')
    with np.load(path,allow_pickle=False) as z:
        p=z['B_policy_scaled_P'];w=z['B_policy_scaled_W']
        rho,r=map(lambda n:F(float(n)),z['B_policy_scaled_gamma_R'])
    exact_budget=(1-rho**2)*r**2
    floor=F(receipt['required_full_set_quadratic_remainder_upper'])
    assert 0<floor<=exact_budget
    pairs=[]
    for name,m,threshold in [('set',p,r**2),('remainder',w,floor)]:
        for axis in range(24):
            k=F(float(m[axis,axis]))
            inside,outside=neighbors(threshold/k)
            assert k*F(inside)**2<=threshold<k*F(outside)**2
            pairs.append(dict(form=name,normalized_axis=axis,accepted=inside,rejected=outside,
                              adjacent_binary64=bool(np.nextafter(inside,math.inf)==outside)))
    assert receipt['actual_full_native_quadratic_remainder_upper'] is None
    put('tests/quadratic_edge_receipt.json',dict(source_sha256=sha(path),certificate_sha256=sha(ROOT/'terminal_sets/terminal_set_certificate.json'),
        adjacent_pairs=pairs,status='PASS',pairs=len(pairs),exact_mathematical_budget=str(exact_budget),
        conservative_schur_budget=float(floor),scope='membership and sufficient-cost tests on represented axes; no claim about the image of unqueried input states',
        native_steps=0))
if __name__=='__main__':main()
