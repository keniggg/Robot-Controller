"""Reevaluate the archived conditional Newton algebra at wider scalar error bounds, with zero native calls."""
from pathlib import Path
import csv,sys,json,hashlib
import numpy as np
O=Path(__file__).resolve().parent;F=O.parent;V=F.parent
E=V/'SIM-VT-ROBUST-06E_20261124T065303Z_32d678';D=V/'SIM-VT-ROBUST-06D_20261124T054956Z_b5ca3c'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text())
def tab(p):return list(csv.DictReader(p.open(encoding='utf-8-sig')))
def substitute(s,a,b):
    assert s.count(a)==1,a
    return s.replace(a,b)
def run():
    sys.path[:0]=[str(E/'terminal_candidates'),str(E/'nonlinear_invariance')]
    import warm_math
    bnd=read(F/'roundoff_joint_bounds/joint_coefficient_error.json')
    aref_cap=1e-12;R_cap=1e-13;recip_cap=2e-17
    assert bnd['aref_abs']<=aref_cap and bnd['R_abs']<=R_cap and max(bnd['free_abs'])<1e-5 and max(map(max,bnd['mass_abs']))<1e-7
    # The frozen math-only transfer script generates an analytical process() from the sealed microcell script.
    # Refuse an unfamiliar source; retain the analytic function, replacing exactly its documented scalar bounds.
    p=E/'nonlinear_invariance/native_newton_transfer.py'
    assert sha(p)=='be7de2741ec3f8ab73b0e36fba1c2943ecd3e20ad4f51616ac364095af8d7487'
    lower=E/'nonlinear_invariance/native_newton_allwarm.py';assert sha(lower)==read(E/'nonlinear_invariance/native_newton_transfer.json')['anchor_code']
    s=p.read_text();s=substitute(s,"eq=get(sealed(D,'admission/equality_submap_certificate.json'))['native_rounding_error_upper']",
        "eq=dict(regularizer=1e-13,reference_acceleration_m_s2=1e-12)")
    s=substitute(s,"Dval=inv(widen(vals['R',0,0],eq['regularizer']))","Dval=widen(inv(widen(vals['R',0,0],eq['regularizer'])),2e-17)")
    # Discard the archived output section; it has an exclusive writer addressed to the old E directory.
    s=s[:s.index("r=env['process']()")];env=dict(__file__=str(p),__name__='pinned_math_only');exec(compile(s,str(p)+'{06F_scoped_reader}','exec'),env)
    res=env['env']['process']()
    wcode=(E/'terminal_candidates/warm_math.py').read_text()
    w=wcode[wcode.index('def branch('):wcode.index('def main():')]
    w=substitute(w,'Di=inv(R);','Di=widen(inv(R),2e-17);')
    wc=dict(vars(warm_math));exec(compile(w,str(E/'terminal_candidates/warm_math.py')+'{06F_D_domain}','exec'),wc)
    x={(z['quantity'],int(z['i']),int(z['j'])):(float(z['lower']),float(z['upper'])) for z in tab(E/'terminal_candidates/warm_model_coefficients.csv')}
    widen=warm_math.widen;M=[[widen(x['M',i,j],1e-7)for j in range(8)]for i in range(8)]
    free=[widen(x['free',i,0],1e-5) for i in range(8)]
    sub={r['observable']:r for r in tab(E/'terminal_candidates/component_support.csv') if r['form']=='A'}
    warm=[widen((float(sub['warm'+str(i)]['lower'])/32,float(sub['warm'+str(i)]['upper'])/32),0)for i in range(8)]
    c1,c2,piv=wc['branch'](M,free,warm,widen(x['R',0,0],R_cap),widen(x['aref',0,0],aref_cap))
    assert c1[1]<c2[0] and min(piv)>1e-15 and res['computed_final_scaled_gradient_upper']<res['gradient_stop_tolerance']
    # Recalculate the scalar incremental constraint write error using widened hypotheses.
    u=2**-53;gm=64*u/(1-64*u);rmin=np.nextafter(x['R',0,0][0]-R_cap,-np.inf)
    dmax=np.nextafter(1/rmin+recip_cap,np.inf)
    w0=res['warm_2_upper'];motion=res['computed_search_2_upper']+res['alpha_minus_one_times_search_norm']
    force=float(np.nextafter((9*gm*dmax*(np.sqrt(2)*(w0+motion)+.062)+1e-285)*(1+1e-13),np.inf))
    assert max(abs(a)for a in x['aref',0,0])+aref_cap<.062
    res['conditional_total_domain']='every one of the 247 A_R/32 fibers, all eight q/v/warm coordinates including sides of every Newton exit; conditional hypotheses checked against current P1'
    for k in ['assumptions','quantifier','status','whole_native_set','conditional_schur_norm_contribution','available_native_norm']:
        res.pop(k,None)
    res.update(warm_cost_upper=c1[1],smooth_cost_lower=c2[0],warm_selector_margin=float(np.nextafter(c2[0]-c1[1],-np.inf)),warm_costs=[c1,c2],sparse_mass_pivot_lower=min(piv),
        widened_D_reciprocal_roundoff_cap=recip_cap,widened_aref_perturbation_cap=aref_cap,widened_R_perturbation_cap=R_cap,computed_constraint_force_incremental_error=force,
        source_transfer_code=sha(p),source_8d_kernel=sha(lower),source_warm=sha(E/'terminal_candidates/warm_math.py'),coefficient_source=sha(F/'roundoff_joint_bounds/joint_coefficient_error.json'),
        branch_modes=['WARM chosen by comparison with smooth','tiny search => no line step','initial-cost reset or vanishing quotient','accepted line quotient','gradient convergence after accepted line'],
        status='PASS_CONDITIONAL_BRANCH_PROOF_WITH_P1_POINTWISE_INPUT_CAPS_VERIFIED' if bnd['native_full_domain'] else 'CONDITIONAL',steps=0)
    (O/'native_newton_recheck.json').write_text(json.dumps(res,indent=2,allow_nan=False)+'\n')
    print(res['terminal_worst_acceleration_l2_error'],force,res['warm_selector_margin'],res['computed_final_scaled_gradient_upper'])
if __name__=='__main__':run()
