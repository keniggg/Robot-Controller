"""Adaptive abstract interpretation of finite Newton on the selected whole candidate, with explicit conditional native coefficient bounds."""
from pathlib import Path
import sys,math,time,heapq,json,hashlib,resource
import numpy as np
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root/'audit'),str(root/'terminal_candidates'),str(root/'nonlinear_invariance')]
from io06e import R,src,get,rows,sha,tab,put
from boxes import pt,add,sub,mul,div,dot,mag,up,dn
from warm_math import factor_solve
# Coefficient and cell budgets are protocol inputs, kept separate from the archived 790-node real enclosure.
cfg=get(R/'interval_branch_bound/native_solver_protocol.json')
resource.setrlimit(resource.RLIMIT_AS,(cfg['memory_bytes'],cfg['memory_bytes']))
x={(r['quantity'],int(r['i']),int(r['j'])):(float(r['lower']),float(r['upper'])) for r in rows(R/'terminal_candidates/warm_model_coefficients.csv')}
par=get(R/'terminal_candidates/solver_channel_budget.json')
ww=get(R/'terminal_candidates/warm_all8_native_receipt.json')['warm_eight_outer_intervals']
eq=get(src('D','admission/equality_submap_certificate.json'))['native_rounding_error_upper']
def expand(i,e):return dn(i[0]-e),up(i[1]+e)
def inv(a):return div(pt(1),a)
def neg(a):return (-a[1],-a[0])
def absmin(a):return 0. if a[0]*a[1]<=0. else min(abs(a[0]),abs(a[1]))
def interval_norm(v):
 return dn(math.sqrt(sum(absmin(a)**2 for a in v))*(1-1e-13)),up(math.sqrt(sum(mag(a)**2 for a in v))*(1+1e-13)+1e-300)
M=[[expand(x['M',i,j],cfg['assumed_native_coefficient_error_mass']) for j in range(8)] for i in range(8)]
f=[expand(x['free',i,0],cfg['assumed_native_coefficient_error_free']) for i in range(8)]
ar=expand(x['aref',0,0],eq['reference_acceleration_m_s2']);dd=inv(expand(x['R',0,0],eq['regularizer']))
H=[[add(a,dd) if min(i,j)>=6 else a for j,a in enumerate(row)] for i,row in enumerate(M)]
L=[r[:] for r in H];pivs=[]
for j in range(8):
 tmp=sub(H[j][j],dot(L[j][:j],L[j][:j]));assert tmp[0]>1e-15
 pivs.append(tmp);L[j][j]=(dn(math.sqrt(tmp[0])),up(math.sqrt(tmp[1])))
 z=inv(L[j][j])
 for i in range(j+1,8):L[i][j]=mul(sub(H[i][j],dot(L[i][:j],L[j][:j])),z)
sm,p=factor_solve(M,f)
def runbox(w):
 jr=sub(add(w[6],w[7]),ar)
 ma=[dot(row,w) for row in M]
 g=[sub(sub(v,f[i]),neg(mul(dd,jr)) if i>=6 else pt(0)) for i,v in enumerate(ma)]
 s=list(g)
 for i in range(8):s[i]=div(sub(s[i],dot(L[i][:i],s[:i])),L[i][i])
 for i in reversed(range(8)):
  for j in range(i+1,8):s[i]=sub(s[i],mul(L[j][i],s[j]))
  s[i]=div(s[i],L[i][i])
 s=list(map(neg,s));sn=interval_norm(s);mv=[dot(r,s) for r in M];jv=add(s[6],s[7])
 q1=add(sub(dot(s,ma),dot(f,s)),mul(jv,mul(dd,jr)))
 q2=mul(pt(.5),add(dot(s,mv),mul(mul(jv,dd),jv)))
 # Spectral lower bound for the dense rounded quadratic, conditional on mass transfer.
 # Dot/matrix product roundoff scales as epsilon * bound(M) * ||s||^2; eight terms and
 # J=[0...1,1]. The extra 1e-11 in the eigenvalue is deliberately above that error.
 mu=dn(par['M_lower']-8*cfg['assumed_native_coefficient_error_mass']-1e-11)
 assert mu>0 and max(sum(mag(a) for a in r) for r in M)<1 and mag(dd)<1.
 l=dn(.5*mu*max(0.,sn[0])**2*(1.-1e-14)-1e-299)
 q2=(max(q2[0],l),q2[1]);A=None;condition='initial search norm may touch solver zero exit';endgrad=None
 if sn[0]>1.01e-15 and q2[0]>0:
  A=div(neg(q1),mul(pt(2),q2))
  condition='first search direction sign or accepted cost unresolved'
  if q1[1]<0 and A[0]>0:
   gain=neg(add(mul(mul(A,A),q2),mul(A,q1)))[0]
   if gain>1e-11*(1+mag(A)**2*mag(q2)+mag(A)*mag(q1)):
    condition='additional finite Newton iterations or solver exit possible'
    mn=[add(a,mul(A,b)) for a,b in zip(ma,mv)];jn=add(jr,mul(A,jv));endgrad=interval_norm([sub(sub(v,f[i]),neg(mul(dd,jn)) if i>=6 else pt(0)) for i,v in enumerate(mn)])[1]
 # Distinct from final state inclusion: even a proved branch does not settle q,v coefficient transfer.
 return dict(initial_search_norm=sn,curvature=q2,linear=q1,first_alpha=A,possible_zero_search_exit=sn[0]<=1.01e-15,unresolved_at=condition,final_unscaled_gradient_upper=endgrad)
def h(o):return hashlib.sha256(json.dumps(o,separators=(',',':'),sort_keys=True).encode()).hexdigest()
queue=[];rs=[];t=time.monotonic()
def node(w,parent,depth):
 i=len(rs);z=runbox(w);id0='N%03d'%i;source=h([cfg,w,'A_32:6']);rec=dict(id=id0,parent=parent,source_real_cell='A_32:6',depth=depth,terminal_leaf=True,warm_bounds=w,input_set_hash=source,output_set_hash=h([source,z]),native_defect_upper=None,native_containment_margin=None,status='UNKNOWN_NATIVE',**z);rs.append(rec)
 # Split the direction with largest possible change in the initial gradient per remaining interval.
 scores=[(w[k][1]-w[k][0])*max(mag(H[j][k]) for j in range(8)) for k in range(8)]
 axis=int(np.argmax(scores));heapq.heappush(queue,(-max(scores)*(1.25 if z['possible_zero_search_exit'] else 1),i,axis))
node(ww,'',0)
while len(rs)+2<=cfg['node_budget'] and time.monotonic()-t<cfg['time_budget_s']:
 _,i,k=heapq.heappop(queue);r=rs[i];w=r['warm_bounds'];r['terminal_leaf']=False
 a,b=w[k];m=a+(b-a)*.5
 if not a<m<b:raise ArithmeticError('subdivision stagnation')
 for hi in ([a,m],[m,b]):
  q=[list(p) for p in w];q[k]=hi;node(q,r['id'],r['depth']+1)
leaves=[r for r in rs if r['terminal_leaf']]
assert len(rs)==2*len(leaves)-1
tab('interval_branch_bound/native_solver_cells.csv',rs)
put('interval_branch_bound/native_solver_cover.json',dict(config_sha=sha(R/'interval_branch_bound/native_solver_protocol.json'),rows=sha(R/'interval_branch_bound/native_solver_cells.csv'),nodes=len(rs),leaves=len(leaves),native_unresolved=len(leaves),conditional_pivots=pivs,conditional_mass_positive_all=True,possible_zero_search_leaves=sum(r['possible_zero_search_exit'] for r in leaves),stopping_obligations={t:sum(r['unresolved_at']==t for r in leaves) for t in set(r['unresolved_at'] for r in leaves)},wall_s=time.monotonic()-t,real_ancestor='A_32:6',native_full_state_certified=False,dependency='Mass/free bands assumed; original common-mode Taylor and coupled 24-D ellipsoid retained at source; subdivide outer projection of warm only, a conservative cover',native_steps=0))
