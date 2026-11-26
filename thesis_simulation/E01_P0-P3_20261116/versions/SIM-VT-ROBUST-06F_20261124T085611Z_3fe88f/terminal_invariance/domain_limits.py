"""Certify coordinatewise containment of every fixed-reference terminal ellipsoid."""
from rebuild_domain import Q,ldl_solve,bounds,ROOT,source,get,put,table,digest
from itertools import chain
a=get(ROOT/'terminal_invariance/strip5_full_domain.json')
local=get(source('C','geometry_binding/local_safe_domain.json'))
policy=get(source('D','settling_criteria/policy.json'))
P=[[Q(x) for x in row] for row in a['P']];D=list(map(Q,a['scale_D']))
def component(i,coeff):
    e=[Q(0)]*24
    for j,w in zip(i,coeff):e[j]=D[j]*Q(w)
    s,_=ldl_solve(P,e)
    return s/1024
out=[];cent=a['center_template'];refs=a['frozen_references']
def add(name,indices,coeff,limits,span=None):
    v=component(indices,coeff)
    csum=lambda yaw:sum(Q(yaw if j==0 else cent[j])*Q(w) for j,w in zip(indices,coeff))
    centers=[csum(ref[0]) for ref in refs]
    lo=bounds(min(centers),v)[0];hi=bounds(max(centers),v)[1]
    width=bounds(Q(0),4*v)[1]
    ok=lo>=limits[0] and hi<=limits[1] and (span is None or width<=span)
    assert ok,(name,lo,hi,width,limits,span)
    out.append(dict(channel=name,minimum=lo,maximum=hi,lower_limit=limits[0],upper_limit=limits[1],width_within_frozen_row=width,drift_limit=span,pass_check=ok))
for i in range(8):
    add('q'+str(i+1),[i],[1.],[local['lower'][i],local['upper'][i]],policy['maximum_drift_by_axis'][i])
    b=(policy['arm_speed_rad_s']+policy['finger_speed_m_s'])[i];add('v'+str(i+1),[8+i],[1.],[-b,b])
for name,indices,coefs,key in [('finger position sum',[6,7],[1,1],'coupling_residual_m'),('finger common velocity',[14,15],[.5,.5],'common_speed_m_s'),('finger differential velocity',[14,15],[-.5,.5],'differential_speed_m_s'),('finger relative velocity',[14,15],[-1,1],'relative_slider_speed_m_s')]:
 b=policy[key];add(name,indices,coefs,[-b,b])
table('terminal_invariance/domain_limits.csv',out)
put('terminal_invariance/domain_limits.json',dict(all=True,linear_functionals=len(out),radius='1/32',fibers=len(refs),policy=digest(source('D','settling_criteria/policy.json')),local_domain=digest(source('C','geometry_binding/local_safe_domain.json')),quantifier='arbitrary points in the same fixed-reference ellipsoid, conservative width compared to drift limit; when latched fixed reference is unchanged',implementation='rational positive definite LDL and directed endpoints'))
