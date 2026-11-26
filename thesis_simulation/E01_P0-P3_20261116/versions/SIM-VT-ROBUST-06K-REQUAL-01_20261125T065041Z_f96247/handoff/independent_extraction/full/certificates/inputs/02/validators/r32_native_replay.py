# Derived from 06F strip5_branch_bound/verify_cover.py SHA-256 442b086f4e8d89081a83f6cf507d2ec5b5ab0f16f66f2ce662b6d3e286a2b24d
"""Standalone stdlib validator for directed scalar closure, graph partition and committed leaf records. Read-only by default."""
import argparse,csv,hashlib,json,math
from fractions import Fraction as Q
from pathlib import Path
def jsonfile(p):return json.loads(p.read_text(encoding='utf8'))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def digest(x):return hashlib.sha256(json.dumps(x,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
def require(ok,msg):
    if not ok:raise ValueError(msg)
def sqrt_plus_le(x,d,b):
    q=b-x-d*d
    return x>=0 and d>=0 and q>=0 and q*q>=4*x*d*d
def run(root,model_digest,oracle_digest):
    p=root/'strip5_branch_bound';summary=jsonfile(p/'full_inclusion.json')
    raw=jsonfile(p/'correlated_real_tree.json');idx={c['id']:c for c in raw}
    metrics=jsonfile(p/'direct_metric_certificate.json')
    trans=jsonfile(root/'implicitfast_error/native_transfer.json')
    oracle=jsonfile(p/'oracle_build.json')
    require(trans['native_coefficient_condition_verified'] and trans['upstream_real_acceleration_caps_verified'] and trans['all_warmstart_inputs'],'unbound coefficient or warmstart scope')
    require(oracle['model_sha256']==model_digest and oracle['binary_sha256']==oracle_digest,'current model / actual oracle binding')
    require(len(idx)==len(raw),'duplicate input node')
    expected_files={'closed_cells_sha256':p/'strip5_cells.csv','real_cells_sha256':p/'correlated_real_tree.json','metric_sha256':p/'direct_metric_certificate.json','native_transfer_sha256':root/'implicitfast_error/native_transfer.json','coefficient_source_sha256':root/'roundoff_joint_bounds/joint_coefficient_error.json','domain_source_sha256':root/'terminal_invariance/strip5_full_domain.json'}
    for k,src in expected_files.items():require(summary[k]==sha(src),'hash: '+k)
    cert=list(csv.DictReader((p/'strip5_cells.csv').open(encoding='utf-8-sig')));seen=set()
    rw=Q(trans['final_upper']['Schur_W']);rp=Q(trans['final_upper']['terminal_P']);qschur=Q(metrics['rho_schur']);rho=Q(9926,10000)
    def num(r,k):return Q(float(r[k]))
    counts={}
    for row in cert:
        cid=row['id'];c=idx[cid];require(cid not in seen,'repeated certificate row');seen.add(cid)
        den=c['radius_den'];radi=Q(1,den);counts.setdefault(den,[0,0]);counts[den][0]+=1
        require(den==int(row['radius_den']) and row['is_leaf']==str(c['leaf']) and row['parent']==(c['parent'] or ''),'row not bound to parent')
        require(row['real_output_hash']==c['output_hash'] and row['input_hash']==c['input_hash'],'cell source hash')
        expected_input=digest([oracle['model_sha256'],oracle['binary_sha256'],den,*c['common'],c['secondary_generator'],*c['secondary']])
        require(expected_input==c['input_hash'],'input bounds hash')
        integer_fields={'radius_den','strip','depth','secondary_generator','reference_count'}
        string_fields={'id','input_hash','real_output_hash','effective_real_bound_id','effective_direct_bound_id','status_A','status_B'}
        decoded={}
        for name,value in row.items():
            if name=='output_hash':continue
            if name=='is_leaf':decoded[name]=(value=='True')
            elif name=='parent':decoded[name]=value or None
            elif name in integer_fields:decoded[name]=int(value)
            elif name in string_fields:decoded[name]=value
            else:decoded[name]=float(value)
        require(row['output_hash']==digest([decoded,summary['native_transfer_sha256'],summary['metric_sha256']]),'output record hash')
        vec=[c['real_cost_W'],*c['normalized_abs_residual'],*c['constrained_acc_abs'],*c['implicit_acc_abs']]
        require(c['output_hash']==digest([c['input_hash'],vec]),'cell numeric payload changed')
        ancestors={cid};cur=c
        while cur['parent'] is not None:
            cur=idx[cur['parent']];require(cur['id'] not in ancestors,'cycle');ancestors.add(cur['id'])
        require(row['effective_real_bound_id'] in ancestors and row['effective_direct_bound_id'] in ancestors,'unrelated ancestor')
        rw2=Q(idx[row['effective_real_bound_id']]['real_cost_W']);re=Q(idx[row['effective_direct_bound_id']]['direct_residual_P'])
        require(sqrt_plus_le(rw2,rw,num(row,'total_W_squared')),'underapproximated sum')
        require(num(row,'total_W_squared')<=num(row,'budget_W_squared')<=(1-qschur*qschur)*radi*radi,'Schur budget')
        require(rho*radi+re+rp<=num(row,'direct_successor_P_norm_upper')<=radi,'direct P budget')
        require(row['status_A']==row['status_B']=='PASS' and int(row['reference_count'])==247,'status')
        if c['leaf']:counts[den][1]+=1;continue
        ch=[idx[i]for i in c['children']];key='common'if c['cut_axis']==0 else 'secondary';other='secondary'if key=='common'else 'common'
        require(len(ch)==2 and all(q['parent']==cid for q in ch),'broken tree')
        require(ch[0][key][0]==c[key][0] and ch[1][key][-1]==c[key][-1] and ch[0][key][1]==ch[1][key][0]==c['cut_at'] and all(q[other]==c[other] for q in ch),'projection partition')
    require(seen==set(idx),'orphan/missing row')
    require(counts=={32:[63,32]},'incomplete root coverage')
    for den in counts:require(len([c for c in raw if c['radius_den']==den and c['parent'] is None])==1,'missing root')
    require(len(metrics['schur_48_positive_pivots'])==48 and min(metrics['schur_48_positive_pivots'])>0 and len(metrics['contraction_24_positive_pivots'])==24 and min(metrics['contraction_24_positive_pivots'])>0,'invalid directed contraction report')
    return {'status':'PASS', 'checked_cells':len(seen),'checked_leaves':sum(v[1]for v in counts.values()),'exact_arithmetic':'rational replay of both published budget inequalities at every row, including square-root implication','integrations':0,'scope':'ledger and numerical inequality validation; does not substitute for parent coefficient, Taylor, solver and model proofs'}
