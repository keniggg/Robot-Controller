"""Priority subdivision of correlated ellipsoids by the original qL+qR coordinate."""
import sys, time, resource, math, subprocess, json, hashlib, os, heapq
from fractions import Fraction as F
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from io06e import *
out=R/'interval_branch_bound'
cfg=get(out/'protocol.json')
def lower(f):
 x=float(f);return math.nextafter(x,-math.inf) if hasattr(math,'nextafter') and F(x)>f else float(np.nextafter(x,-np.inf)) if F(x)>f else x
def upper(f):return -lower(-f)
def hh(x):return hashlib.sha256(json.dumps(x,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
def limit():
 cap=cfg['address_space_limit_bytes']
 resource.setrlimit(resource.RLIMIT_AS,(cap,cap));resource.setrlimit(resource.RLIMIT_CPU,(180,185))
def run(name,scale,archive,records):
 started=time.monotonic();scale=F(scale);key=name if scale==1 else name+'_'+str(scale.denominator)
 path=out/('model_'+name+'.dat');meta=next(x for x in get(out/'generators.json') if x['candidate']==name)
 assert sha(path)==meta['text']
 # Read the exact binary coefficient values written by setup_model.
 pars=np.load(src('D','nonlinear_invariance/quiet_parameters.npz') if name=='D' else R/'terminal_candidates/shapes.npz')
 D=pars['D'];P=pars['B_policy_scaled_P'] if name=='D' else pars['A_P']
 G=D[:,None]*np.linalg.inv(np.linalg.cholesky(P).T)
 a=G[6]+G[7];u=a/np.linalg.norm(a);v=u.copy();v[0]-=1
 orig=G@(np.eye(24)-2*np.outer(v,v)/np.dot(v,v))*(1.+1e-8)
 # Recover G from the serialized input rather than relying on an algebraically equivalent BLAS evaluation.
 total=np.loadtxt(path);tail=24*24*2+24+2
 G=total[-tail-24*24:-tail].reshape(24,24)
 ec=F(float(pars['center'][6]))+F(float(pars['center'][7]))
 g=(F(float(G[6,0]))+F(float(G[7,0])))*scale
 assert g>0 and np.array_equal(G[6,1:],-G[7,1:])
 # True support interval is stronger than the deliberately inflated generator ball for D.
 sup=get(src('D','admission/equality_submap_certificate.json'))['signed_position_residual_m'] if name=='D' else meta['common_physical_bounds']
 true_lo=max(ec-g,ec+(F(float(sup[0]))-ec)*scale)
 true_hi=min(ec+g,ec+(F(float(sup[1]))-ec)*scale)
 cap=lower((1-F(meta['rho'])**2)*scale**2)
 proc=subprocess.Popen([str(out/'taylor_local'),str(path)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,bufsize=1,preexec_fn=limit)
 q=[];cells={};seq=0;arithmetic_calls=0
 def add(root,lo,hi,depth,parent):
  nonlocal seq,arithmetic_calls
  seq+=1;node=key+':'+str(seq);xl=max(lo,true_lo);xh=min(hi,true_hi)
  ident=hh([meta['text'],str(scale),root,str(lo),str(hi)])
  raw=dict(id=node,parent=parent,strip=root,candidate=key,depth=depth,lo=lower(lo),hi=upper(hi),input_set_hash=ident,output_set_hash=None,real_cost_upper=None,budget=cap,containment_margin=None,native_remainder_upper=None,status=None,terminal_leaf=True,branch_reason='',normalized_left=None,normalized_right=None)
  if xl>xh:
   raw.update(status='EMPTY_PROVED',branch_reason='joint-sum support excludes complete input slice')
  else:
   ul=max(-1.,lower((xl-ec)/g));uh=min(1.,upper((xh-ec)/g));assert ul<=uh
   proc.stdin.write('%.17g %.17g %.17g\n'%(ul,uh,float(scale)));proc.stdin.flush()
   res=proc.stdout.readline().strip().split();arithmetic_calls+=1
   if not res:raise RuntimeError('oracle exited')
   cost=float(res[1]) if res[0]=='OK' else None
   raw.update(normalized_left=ul,normalized_right=uh,real_cost_upper=cost,containment_margin=None if cost is None else lower(F(cap)-F(cost)),status='UNKNOWN_NATIVE',branch_reason='real enclosure closed; native coefficient/finite-solver transfer unresolved' if cost is not None and cost<=cap else 'nonlinear enclosure too wide or native transfer unresolved')
   if depth<cfg['max_depth'] and (cost is None or cost>cap):
    # Priority accounts for residual and duration. Far-out regions already excluded get no budget.
    weight=float(xh-xl)*(1+math.log1p((cost if cost is not None else 1e4)/cap))
    heapq.heappush(q,(-weight,seq,node))
  raw['output_set_hash']=hh({k:raw[k] for k in ['input_set_hash','real_cost_upper','budget','status','native_remainder_upper']})
  records.append(raw);cells[node]=(raw,lo,hi)
 for i,r in enumerate(archive):add(i,F(float(r['e_lower_m'])),F(float(r['e_upper_m'])),0,'')
 try:
  while q and seq+2<=cfg['max_cells_per_set'] and time.monotonic()-started<cfg['wall_budget_s']:
   _,_,node=heapq.heappop(q);old,l,h=cells[node];old['terminal_leaf']=False;mid=(l+h)/2
   add(old['strip'],l,mid,old['depth']+1,node);add(old['strip'],mid,h,old['depth']+1,node)
 finally:proc.stdin.close();proc.wait(timeout=5)
 assert proc.returncode==0
 leaves=[r for r,l,h in cells.values() if r['terminal_leaf']]
 for root in range(8):
  a=sorted((l,h) for r,l,h in cells.values() if r['terminal_leaf'] and r['strip']==root)
  assert a[0][0]==F(float(archive[root]['e_lower_m'])) and a[-1][1]==F(float(archive[root]['e_upper_m'])) and all(b[1]==c[0] for b,c in zip(a,a[1:]))
 feasible=[r for r in leaves if r['status']!='EMPTY_PROVED'];assert feasible
 return dict(candidate=key,scale=float(scale),total_cells=len(cells),empty_leaves=len(leaves)-len(feasible),feasible_unclosed_native_leaves=len(feasible),native_proved_leaves=0,real_proved_leaves=sum(r['real_cost_upper'] is not None and r['real_cost_upper']<=cap for r in feasible),leaves=len(leaves),real_cost_max=max(r['real_cost_upper'] for r in feasible if r['real_cost_upper'] is not None),global_real_status='PASS' if all(r['real_cost_upper'] is not None and r['real_cost_upper']<=cap for r in feasible) else 'UNKNOWN',native_status='UNKNOWN',budget=cap,wall_seconds=time.monotonic()-started,oracle_calls=arithmetic_calls)
if __name__=='__main__':
 arc=rows(src('D','nonlinear_invariance/global_real_cells.csv'))
 records=[];ress=[run(k,s,arc,records) for k,s in [('D',1),('A',1),('A',F(1,8)),('A',F(1,16)),('A',F(1,32))]]
 tab('interval_branch_bound/cells.csv',records)
 put('interval_branch_bound/branch_summary.json',dict(protocol_sha256=sha(out/'protocol.json'),cpp_sha256=sha(out/'taylor.cpp'),binary_sha256=sha(out/'taylor_local'),compiler_flags='g++ -O2 -std=c++17 -fno-fast-math -ffp-contract=off -I/usr/include/eigen3',eight_parent_file=sha(src('D','nonlinear_invariance/global_real_cells.csv')),rows_sha256=sha(out/'cells.csv'),sets=ress,native_integrations=0))
 print([(r['candidate'],r['leaves'],r['real_cost_max'],r['global_real_status']) for r in ress])
