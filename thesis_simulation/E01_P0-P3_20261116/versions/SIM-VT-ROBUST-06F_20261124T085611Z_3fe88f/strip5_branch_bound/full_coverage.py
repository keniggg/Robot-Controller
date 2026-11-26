"""Close Schur, direct successor, and adaptive full-dimensional proofs. Bind exact parent hashes."""
from pathlib import Path
import sys,json,hashlib,csv
from collections import Counter
from fractions import Fraction as Q
O=Path(__file__).resolve().parent;F=O.parent;sys.path.insert(0,str(F/'implicitfast_error'))
from tail_bounds import get,save,rows,sha,E,B,D,V,F,ua,um,up,dn,sqrtup,floorq,np
def checks_manifest(files):
    ledgers={};results=[]
    for p in sorted(set(files)):
        rel=p.relative_to(V);v=V/rel.parts[0];name='/'.join(rel.parts[1:])
        if v not in ledgers:ledgers[v]=dict((l.split('  ',1)[1],l.split('  ',1)[0]) for l in (v/'SHA256SUMS').read_text().splitlines() if '  ' in l)
        got=sha(p);assert got==ledgers[v][name],rel
        results.append(dict(file=str(rel),sha256=got,parent_manifest_sha256=sha(v/'SHA256SUMS')))
    return results
def close():
    tr=F/'implicitfast_error/native_transfer.json';x=get(tr)
    for k,v in x['sources'].items():assert sha(V/k)==v,k
    trsha=sha(tr);med=O/'direct_metric_certificate.json';metric=get(med);info=get(F/'terminal_invariance/strip5_interval_manifest.json');g=next(r for r in get(E/'interval_branch_bound/generators.json') if r['candidate']=='A')
    npz=E/'terminal_candidates/shapes.npz';ss=np.load(npz)
    assert g['minimum_verified_positive_generator_pivot']>0 and g['ellipsoid_covered_by_generator_ball'] and g['symmetric_finger_cancellation_exact'] and g['sha256']==sha(npz)==metric['source_hash'] and g['text']==sha(E/'interval_branch_bound/model_A.dat')
    assert len(ss['refs'])==247 and len(np.unique(ss['refs'][:,1:],axis=0))==1 and ss['A_R']==1.0
    assert set(r['strip_id'] for r in info['intervals']if not r['empty_exact'])=={5}
    co=get(F/'roundoff_joint_bounds/joint_coefficient_error.json')
    assert sha(E/'nonlinear_invariance/native_newton_transfer.json')==get(E/'nonlinear_invariance/native_newton_complement.json')['source']
    nr=get(E/'nonlinear_invariance/native_newton_transfer.json')
    assert sha(E/'nonlinear_invariance/native_newton_transfer.py')==nr['code'] and sha(E/'nonlinear_invariance/native_newton_allwarm.py')==nr['anchor_code']
    assert sha(E/'terminal_candidates/warm_selector_conditional.json')==nr['conditional_selector'] and sha(E/'interval_branch_bound/branch_summary.json')==nr['ideal_receipt']
    wg=next(r for r in rows(E/'terminal_candidates/warm_selector_transfer.csv')if float(r['extra_mass_entry_uncertainty'])==1e-7 and float(r['extra_free_force_uncertainty'])==1e-5)
    assert wg['selector']=='WARM' and float(wg['strict_margin'])>0 and nr['computed_final_scaled_gradient_upper']<nr['gradient_stop_tolerance']
    nrnew=get(F/'implicitfast_error/native_newton_recheck.json');assert nrnew['coefficient_source']==sha(F/'roundoff_joint_bounds/joint_coefficient_error.json') and nrnew['warm_selector_margin']>0 and nrnew['computed_final_scaled_gradient_upper']<nrnew['gradient_stop_tolerance']
    assert max(co['free_abs'])<1e-5 and max(map(max,co['mass_abs']))<1e-7
    inherited=[V/k for k in x['sources'] if not k.startswith(F.name+'/')]+[V/k for k in get(F/'implicitfast_error/implicit_tail_receipt.json')['sources']]
    inherited=[p for p in inherited if F not in p.parents]
    inherited += [E/(q) for q in ['nonlinear_invariance/native_newton_transfer.py','nonlinear_invariance/native_newton_allwarm.py','nonlinear_invariance/native_newton_complement.py','terminal_candidates/warm_selector_conditional.json','interval_branch_bound/branch_summary.json','interval_branch_bound/taylor.cpp','interval_branch_bound/model_A.dat','interval_branch_bound/setup_model.py','interval_branch_bound/generators.json','terminal_candidates/shapes.npz','terminal_candidates/selected_shape_definition.json']]
    upstream=checks_manifest(inherited);save(O/'parent_source_verification.json',upstream)
    cells=get(O/'correlated_real_tree.json');idx={c['id']:c for c in cells};out=[];radii=[]
    for den in (32,40,48):
        subset=[c for c in cells if c['radius_den']==den];rt=next(c for c in subset if c['parent'] is None);cids=set()
        def visit(c):
            assert c['id'] not in cids;cids.add(c['id'])
            if not c['leaf']:
                a,b=[idx[i]for i in c['children']];key='common' if c['cut_axis']==0 else 'secondary';other='secondary' if key=='common' else 'common'
                assert a[key][0]==c[key][0] and a[key][1]==b[key][0] and b[key][1]==c[key][1] and a[other]==b[other]==c[other]
                assert a['parent']==b['parent']==c['id'];visit(a);visit(b)
        visit(rt);assert cids==set(c['id']for c in subset)
        for c in subset:
            # Valid bound from either the actual child or any ancestor that contains it.
            chain=[c]
            while chain[-1]['parent'] is not None:chain.append(idx[chain[-1]['parent']])
            bestw=min(chain,key=lambda z:z['real_cost_W']);bestp=min(chain,key=lambda z:z['direct_residual_P'])
            realw=sqrtup(bestw['real_cost_W']);fullw=ua(realw,x['final_upper']['Schur_W']);budget=rt['real_budget']
            upperA=um(fullw,fullw);passA=bool(x['native_coefficient_condition_verified'] and upperA<=budget)
            pv=ua(up(metric['rho_direct_upper']/den),ua(bestp['direct_residual_P'],x['final_upper']['terminal_P']));passB=bool(x['native_coefficient_condition_verified'] and Q(pv)<=Q(1,den))
            row=dict(id=c['id'],parent=c['parent'],radius_den=den,is_leaf=c['leaf'],strip=5,depth=c['depth'],u0_lo=c['common'][0],u0_hi=c['common'][1],secondary_generator=c['secondary_generator'],u2_lo=c['secondary'][0],u2_hi=c['secondary'][1],input_hash=c['input_hash'],real_output_hash=c['output_hash'],actual_cell_real_cost_W=c['real_cost_W'],effective_real_bound_id=bestw['id'],effective_direct_bound_id=bestp['id'],native_bound_W=x['final_upper']['Schur_W'],total_W_squared=upperA,budget_W_squared=budget,schur_slack_W_squared=dn(budget-upperA),direct_successor_P_norm_upper=pv,radius_lower=floorq(Q(1,den)),direct_slack_norm=dn(floorq(Q(1,den))-pv),status_A='PASS' if passA else 'UNKNOWN',status_B='PASS' if passB else 'UNKNOWN',reference_count=247)
            row['output_hash']=hashlib.sha256(json.dumps([row,trsha,sha(med)],sort_keys=True,separators=(',',':')).encode()).hexdigest();out.append(row)
        crows=[r for r in out if r['radius_den']==den];root=next(r for r in crows if r['parent'] is None);leaves=[r for r in crows if r['is_leaf']]
        rad=dict(radius_den=den,radius_exact='1/'+str(den),A_joint_schur=root['status_A'],A_W_squared_upper=root['total_W_squared'],A_W_squared_budget_lower=root['budget_W_squared'],A_W_squared_margin_lower=root['schur_slack_W_squared'],B_direct_successor=root['status_B'],B_P_norm_upper=root['direct_successor_P_norm_upper'],B_P_norm_margin_lower=root['direct_slack_norm'],C_adaptive='PASS' if all(r['status_A']=='PASS' or r['status_B']=='PASS' for r in leaves) else 'UNKNOWN',C_nodes=len(crows),C_leaves=len(leaves),C_unresolved=sum(r['status_A']!='PASS' and r['status_B']!='PASS' for r in leaves),C_leaves_passing_schur=sum(r['status_A']=='PASS' for r in leaves),C_leaves_passing_direct=sum(r['status_B']=='PASS' for r in leaves),C_effective_schur_margin_min=min(r['schur_slack_W_squared'] for r in leaves),C_local_W_cost_worst=max(r['actual_cell_real_cost_W'] for r in leaves),C_orientation_generator_counts=dict(Counter(str(r['secondary_generator']) for r in leaves)),whole_native_inclusion=root['status_A']=='PASS' or root['status_B']=='PASS' or all(r['status_A']=='PASS' or r['status_B']=='PASS' for r in leaves),prefix_membership='separate P4 obligation, never inferred from terminal inclusion')
        radii.append(rad)
    with (O/'strip5_cells.csv').open('w',newline='') as fp:
        w=csv.DictWriter(fp,fieldnames=out[0]);w.writeheader();w.writerows(out)
    save(O/'full_inclusion.json',dict(quantity='F_float(X) subseteq X, 24D frozen reference fibers',input_strip=5,index_base=0,empty_other_strips=7,coefficient_source_sha256=sha(F/'roundoff_joint_bounds/joint_coefficient_error.json'),domain_source_sha256=sha(F/'terminal_invariance/strip5_full_domain.json'),native_transfer_sha256=trsha,real_cells_sha256=sha(O/'correlated_real_tree.json'),closed_cells_sha256=sha(O/'strip5_cells.csv'),metric_sha256=sha(med),model_identity=co['model'],abi_identity=co['abi'],conditions=co['conditional_on'],reference_count=247,leaf_union='each binary split partitions parent strip in projected generator coordinates; the unsplit other coordinates retain the ball enclosure. All 8 warm/8 q/8 v retained. No finite-encoding extrapolation.',radii=radii,steps=0,exposures=0,dispatches=0))
    print([(v['radius_den'],v['A_joint_schur'],v['B_direct_successor'],v['C_adaptive'],v['A_W_squared_upper'],v['B_P_norm_upper'],v['C_unresolved'])for v in radii])
if __name__=='__main__':close()
