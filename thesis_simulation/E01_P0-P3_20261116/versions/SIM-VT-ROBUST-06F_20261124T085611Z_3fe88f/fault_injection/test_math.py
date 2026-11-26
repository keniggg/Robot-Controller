"""Deterministic perturbations of registered numerical obligations; no control/physics imports."""
import math, sys
from fractions import Fraction as F
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from common import *
from proof_contract import *
def main():
    records=[]
    def test(i,name,evidence,actual,expected):
        if actual!=expected:raise AssertionError((i,name,actual,expected))
        records.append(dict(id=i,test=name,observed=str(actual),expected_behavior=str(expected),passed=True,source=evidence,
                            source_sha256=digest(ROOT/evidence)))
    sf='terminal_invariance/strip5_full_domain.json';df='terminal_invariance/strip5_interval_manifest.json'
    d=get(ROOT/sf);p=d['P'];e=get(ROOT/df);lower,upper=e['projection_outer_m']
    ratio=F(e['exact_squared_halfwidth_m2']);center=F(e['exact_center_m'])
    for end in [-1,1]:
        edge=lower if end==-1 else upper; q=float(edge)
        for _ in range(3):q=math_next(q,float(end)*float('inf'))
        assert (F(q)-center)**2>ratio
    test(1,'both sides of certified common-sum support',df,
         [r['strip_id'] for r in e['intervals'] if not r['empty_exact']],[5])
    test(2,'strict interior point within strip 5 and ellipsoid',df,
         (float(center)>lower and float(center)<upper and value([0]*24,p)==0),True)
    for id_,name,axis,sign in [(3,'common',6,1),(4,'differential',6,-1),(5,'warm',22,1)]:
        direction=[0.]*24;direction[axis]=1;direction[axis+1]=sign
        gain=value(direction,p)
        boundary=float(1/(32*math.sqrt(float(gain))))
        classifications=[]
        for s in [-1.,1.]:
            for amp in [.9999999,1.0000001]:
                z=[v*s*amp*boundary for v in direction]
                classifications.append(value(z,p)<=F(1,1024))
        test(id_,name+' opposite signs crossing exact quadratic in scaled coordinates',sf,
             classifications,[True,False,True,False])
    budget=get(source('E','terminal_candidates/solver_channel_budget.json'))['remaining_norm_budget_lower']
    num='terminal_invariance/signed_transfer.json'
    branches=dict(zero_direction=True,quotient=True,near_stationary=True)
    terms=dict(coefficient=0.,solver=0.,factor=0.,qvel=0.,qpos=0.,warmstart=0.)
    def check(**change):
        args=dict(mass=0.,force=0.,solver=branches,gradient=0.,pivot=1.,step_terms=terms,norm_reserve=budget)
        args.update(change);return numerical_acceptance(**args)
    assert check()=='COMPONENT_CHECK_ONLY'
    test(6,'mass transfer exceeds inherited Newton input hypothesis',num,check(mass=math_next(1e-7,float('inf'))),'MASS_TRANSFER_OUT_OF_RANGE')
    test(7,'only bias differs, all other generalized force errors zero',num,check(force=math_next(1e-5,float('inf'))),'FORCE_TRANSFER_OUT_OF_RANGE')
    witness=get(source('E','nonlinear_invariance/near_stationary_receipt.json'))
    assert set(witness['accepted_iterations'])=={'0','1'} and all(witness['accepted_iterations'].values())
    test(8,'drop zero-direction branch despite measured zero-iteration witnesses',num,check(solver=dict(quotient=True,near_stationary=True)),'LINE_SEARCH_BRANCH_UNPROVEN')
    test(9,'unproven quotient line search with unchanged Newton tolerance',num,check(solver=dict(branches,quotient=False)),'LINE_SEARCH_BRANCH_UNPROVEN')
    test(10,'nonpositive binary factorization pivot',num,check(pivot=0.),'LDL_PIVOT_UNPROVEN')
    for i,k in [(11,'qvel'),(12,'qpos'),(13,'warmstart')]:
        test(i,k+' error alone exceeds full available Schur reserve',num,
            check(step_terms=dict(terms,**{k:math_next(budget,float('inf'))})),'TOTAL_ERROR_EXCEEDS_RESERVE')
    z=[0.]*24;z[0]=1.0
    test(14,'synthetic successor outside exact A_R/32 set',sf,'ESCAPE' if value(z,p)>F(1,1024) else 'INSIDE','ESCAPE')
    rf='prefix_rebinding/alternative_subcases.csv'
    main_rows=[r for r in rows(ROOT/rf) if r['radius_denominator']=='32']
    pfx=sorted({int(r['prefix']) for r in main_rows})
    branch=sorted({(int(r['prefix']),int(r['last_reference_row'])-int(r['prefix'])) for r in main_rows})
    sc=[(int(r['prefix']),int(r['last_reference_row'])-int(r['prefix']),int(r['offset'])) for r in main_rows]
    assert source_roster(pfx,branch,sc)=='FINITE_IDENTITIES_ONLY'
    for i,name,args,expected in [(16,'missing prefix',(pfx[1:],branch,sc),'PREFIX_KEYS'),
                                 (17,'lost middle reference timing',(pfx,branch[:246]+branch[247:],sc),'REFERENCE_TIMINGS'),
                                 (18,'duplicate offset hides missing in-flight ordering',(pfx,branch,sc[:-1]+sc[-2:-1]),'IN_FLIGHT_KEYS')]:
        test(i,name,rf,source_roster(*args),expected)
    test(38,'published residual absent',num,check(step_terms={k:v for k,v in terms.items() if k!='solver'}),'MISSING_ERROR_CHANNEL')
    test(39,'nonfinite input',num,check(force=float('nan')),'UNKNOWN_INPUT')
    test(40,'Newton gradient exactly at strict tolerance',num,check(gradient=1e-8),'NEWTON_EXIT_UNPROVEN')
    table('fault_injection/math_cases.csv',records)
    print(len(records),'numerical and lineage tests passed')
def math_next(x,y):
    import numpy as np
    return float(np.nextafter(x,y))
if __name__=='__main__':main()
