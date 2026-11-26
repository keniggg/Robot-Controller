"""Same-state whole-domain transfer from native 3.2.3 CRB/RNE to normalized real rigid-body model."""
from pathlib import Path
import sys,json,csv,hashlib
from fractions import Fraction as F
import numpy as np,mpmath as mp
R=Path(__file__).resolve().parents[1]; E=next(R.parent.glob('SIM-VT-ROBUST-06E_*'));D=next(R.parent.glob('SIM-VT-ROBUST-06D_*'));C=R/'crb_analysis';B=R/'bias_force';O=R/'roundoff_joint_bounds';sys.path.insert(0,str(C))
from round_model import *
mp.iv.dps=70;iv=mp.iv
def exact(c):
 z=F(float(c));return iv.mpf(z.numerator)/iv.mpf(z.denominator)
def ivx(a):return X(LOW(float(a.a)),HIGH(float(a.b)))
def ivspan(a,b):return iv.mpf([exact(a),exact(b)])
def j(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def dump(p,o):p.write_text(json.dumps(o,indent=2,allow_nan=False))
m=j(E/'nonlinear_invariance/compiled.json');abi=j(C/'model_abi.json');tr=j(C/'trig_tight.json');abic=j(C/'native_abi_audit.json')
assert all(rec['sha']==tr['libm_sha256'] and rec['offset']==tr['offsets'][k] for k,rec in abic['GOT'].items())
t=tr['absolute_sin_cos_error_upper']
assert m['model_sha256']==abi['xml_sha256'] and abi['FE_rounding']==0
for kind in ['dof_armature','dof_simplenum','dof_damping','jnt_stiffness','body_gravcomp','qpos0','jnt_pos']:assert not np.any(abi[kind])
assert abi['body_rootid'][1:9]==[1]*8 and abi['body_sameframe'][1:9]==[0]*8
assert abi['body_parentid'][1:9]==[0,1,2,3,4,5,6,6] and all(a==0 for a in abi['body_parentid'][9:])
assert np.array_equal(abi['actuator_trntype'],np.zeros(8)) and np.array_equal(abi['actuator_gear'],[[1,0,0,0,0,0]]*8) and np.array_equal(abi['actuator_trnid'],[[i,-1] for i in range(8)])
assert np.array_equal(abi['actuator_dyntype'],np.zeros(8)) and np.array_equal(abi['actuator_gaintype'],np.zeros(8)) and np.array_equal(abi['actuator_biastype'],np.ones(8))
assert np.array_equal(np.array(abi['actuator_gainprm'])[:,0],m['gains']) and np.array_equal(np.array(abi['actuator_biasprm'])[:,:3],np.array([[0,-a,-b] for a,b in zip(m['gains'],m['damps'])]))
SUP={r['observable']:float(r['radius_upper']) for r in csv.DictReader((E/'terminal_candidates/component_support.csv').open(encoding='utf-8-sig')) if r['form']=='A'}
refs=np.load(E/'terminal_candidates/shapes.npz')['refs'];assert refs.shape==(247,8)
def support(c,name):
 v=SUP[name]/32; return X(LOW(min(c)-v),HIGH(max(c)+v))
def normalized(raw):
 vals=list(map(exact,raw));n=iv.sqrt(sum(t*t for t in vals));f=[ivx(t/n) if v else X(0) for t,v in zip(vals,raw)]
 e=grow(float(abs(n-1).b)+1e-72)
 if all(v==0 or abs(v)==1 for v in raw):e=0
 return f,e
def qjoin(a,ea,b,eb):
 # Exact quaternion multiplication is an isometry for each unit input (norm multiplication).
 # Each native component has four products and at most three adds, absolute sum <=||a||2 ||b||2.
 # The 2-norm of local rounding errors <= 2*gamma(7)*||a||2||b||2.
 v=qmul(a,b)
 e=grow(ea+eb+ea*eb+2*gamma(7)*(1+ea)*(1+eb))
 return [u.reset(e) for u in v],e
def qnormalized(q,e):
 # Normalization has local condition <=1/(1-e) along segment; handles both branches.
 # Formed norm^2 uses 4 products, 3 adds, sqrt, reciprocal and 4 scales.
 z=grow(e/(1-e)+gamma(12)*(1+e)/(1-e))
 assert z<1e-8
 return [u.reset(z) for u in q],z
q=[support(refs[:,0] if i==0 else [c],'q'+str(i)) for i,c in enumerate(m['center'])]
v=[support([0],'v'+str(i)) for i in range(8)]
ref=[X(float(min(refs[:,i])),float(max(refs[:,i]))) for i in range(8)]
parents=m['parent'];qr=[];axes=[];anchors=[];px=[];pi=[];ri=[];body_trace=[]
ident=[X(1),X(0),X(0),X(0)]
for i,p in enumerate(parents):
 ab=list(map(x,m['axis'][i]));bp=list(map(x,m['pos'][i]));qb,eb=normalized(m['quat'][i]);base=[e.reset(eb) for e in qb]
 if p>=0:
  base,eb=qjoin(qr[p][0],qr[p][1],base,eb)
  origin=add(px[p],mv(mat(qr[p][0]),bp))
 else:origin=bp
 axis=rot(base,ab)
 if p<0 and m['quat'][i]==[1,0,0,0]:axis=ab.copy()
 axes.append(axis);anchors.append(origin)
 if i<6:
  angle=ivspan(q[i].l,q[i].h)*iv.mpf('0.5')
  c=ivx(iv.cos(angle));s=ivx(iv.sin(angle));loc=[c]+[s*a for a in ab]
  real_pre,en=qjoin(base,eb,loc,grow(math.sqrt(2)*t))
 else:
  real_pre,en=base,eb;origin=add(origin,scale(axis,q[i]))
 Q,en=qnormalized(real_pre,en);qr.append((Q,en));px.append(origin)
 loc=mv(mat(Q),list(map(x,m['ipos'][i])));pi.append(add(origin,loc))
 qu,eu=normalized(m['iquat'][i]);qi,ei=qjoin(Q,en,qu,eu);ri.append(mat(qi))
 body_trace.append(dict(body=i+1,quaternion_norm2_error=en,global_pos_abs=[z.e for z in origin],inertial_pos_abs=[z.e for z in pi[-1]],inertial_rot_abs=[[z.e for z in row] for row in ri[-1]],axis_abs=[z.e for z in axis]))
# Source adds masses and first moments from children before normalizing each node.
mass=list(map(x,m['mass']));tms=zero(8);weighted=[zero(3) for _ in mass]
for i in reversed(range(8)):
 tms[i]=tms[i]+mass[i];weighted[i]=add(weighted[i],scale(pi[i],mass[i]))
 p=parents[i]
 if p>=0:tms[p]=tms[p]+tms[i];weighted[p]=add(weighted[p],weighted[i])
com=scale(weighted[0],tms[0].reciprocal())
I=[];S=[]
for i in range(8):
 off=sub(pi[i],com);z=inert(ri[i],off,list(map(x,m['inertia'][i])),mass[i])
 z=[a.symbol(i*10+j) for j,a in enumerate(z)]
 I.append(z)
 di=axes[i]+cross(axes[i],sub(com,anchors[i])) if i<6 else zero(3)+axes[i]
 S.append([s.symbol(80+6*i+j) for j,s in enumerate(di)])
cr=[z.copy() for z in I]
for i in reversed(range(8)):
 if parents[i]>=0:cr[parents[i]]=add(cr[parents[i]],cr[i])
M=[zero(8) for _ in range(8)]
for i in range(8):
 bv=inertvec(cr[i],S[i]);idx=i
 while idx>=0:
  M[i][idx]=M[idx][i]=dot(S[idx],bv)
  idx=parents[idx]
vv=[];aa=[];ff=[]
for i,p in enumerate(parents):
 pv=vv[p] if p>=0 else zero(6);pa=aa[p] if p>=0 else zero(3)+list(map(x,[-h for h in m['gravity']]))
 sdot=xmotion(pv,S[i]);vel=add(pv,scale(S[i],v[i]));acc=add(pa,scale(sdot,v[i]))
 vv.append(vel);aa.append(acc)
 f=add(inertvec(I[i],acc),xforce(vel,inertvec(I[i],vel)));ff.append(f)
for i in reversed(range(8)):
 p=parents[i]
 if p>=0:ff[p]=add(ff[p],ff[i])
bias=[dot(S[i],ff[i]) for i in range(8)]
servo=[g*ref[i]+((-g)*q[i]+(-d)*v[i]) for i,(g,d) in enumerate(zip(m['gains'],m['damps']))]
for i,(s,(l,h),(a,b)) in enumerate(zip(servo,abi['actuator_forcerange'],abi['actuator_ctrlrange'])):
 assert s.l-s.e>l and s.h+s.e<h and a<=ref[i].l<=ref[i].h<=b
free=[s-z for s,z in zip(servo,bias)]
# Same q,v and common uncertain post-FK primitive for each matrix & force contraction.
# The exact acceleration of interest lies in known centered independent component intervals.
acc_abs=[.032,.118,.104,.112,.153,.154,.00182,.00182]
def joint_residual(a):
 from itertools import product
 out=[];signs=[]
 for row in range(8):
  # Convex sum of absolute affine coefficients and independent residuals: reaches maximum at an acceleration box vertex.
  worst=max(( (free[row]-sum((M[row][j]*val for j,val in enumerate(av)),X(0))).e,av) for av in product(*[[-u,u] for u in a]))
  out.append(worst[0]);signs.append(worst[1])
 return out,signs
kr,ks=joint_residual(acc_abs)
# Computed residual construction adds fresh rounding although bound compares separately stored coefficients.
# This extra allowance is harmless and can be removed from a future sharper analysis.
# Decompose ideal bias for attribution; authoritative full-torque error above follows the single native RNE pass.
def bias_part(gravity,velocity):
 vs=[];acs=[];f=[]
 for i,p in enumerate(parents):
  vv0=vs[p] if p>=0 else zero(6);aa0=acs[p] if p>=0 else zero(3)+list(map(x,gravity))
  v1=add(vv0,scale(S[i],velocity[i]));a1=add(aa0,scale(xmotion(vv0,S[i]),velocity[i]));vs.append(v1);acs.append(a1)
  f.append(add(inertvec(I[i],a1),xforce(v1,inertvec(I[i],v1))))
 for i,p in reversed(list(enumerate(parents))):
  if p>=0:f[p]=add(f[p],f[i])
 return [dot(S[i],f[i]) for i in range(8)]
grav=bias_part([-a for a in m['gravity']],zero(8));cori=bias_part([0]*3,v)
D_eq=j(D/'admission/equality_submap_certificate.json')
assert j(E/'terminal_candidates/solver_channel_budget.json')['A_inside_parent']
eq0=D_eq['native_rounding_error_upper'];rl=D_eq['native_regularizer_lower'];d_abs=grow(eq0['regularizer']/(rl*(rl-eq0['regularizer']))+U/(rl-eq0['regularizer']))
# Parent scalar computation bounds arithmetic around stored native K,B. The ideal Taylor model
# uses exact K,B at the same binary input constants. Add that last coefficient conversion explicitly.
i1=F(m['eq_solimp'][0][1]);tc,zeta=map(F,m['eq_solref'][0]);Ki=1/(i1**2*tc**2*zeta**2);Bi=2/(i1*tc)
deltaK=abs(F(D_eq['stored_K_s2'])-Ki);deltaB=abs(F(D_eq['stored_B_s'])-Bi)
ep=max(abs(F(a)) for a in D_eq['signed_position_residual_m']);ve=F(D_eq['sum_slider_velocity_abs_m_s']);imp=F(D_eq['impedance_range'][1])
ae=grow(float(F(eq0['reference_acceleration_m_s2'])+deltaB*ve+deltaK*imp*ep))
sout=dict(scope='all 247 A_R/32 input ellipsoids, at identical q,v,ref; also all subsets; compiled 3.2.3 under pinned IFUNC/ISA and RNE',
 mass_abs=[[a.e for a in r] for r in M],mass_range=[[[a.l,a.h] for a in r] for r in M],free_abs=[a.e for a in free],free_range=[[a.l,a.h] for a in free],bias_abs=[a.e for a in bias],servo_abs=[a.e for a in servo],kkt_residual_abs=kr,kkt_acc_abs=acc_abs,kkt_acceleration_vertex=ks,
 residual_definition='delta free - delta M a (pre-equality). Shared 128 cinert/cdof symbols propagated; 256 vertices of ideal acceleration box; KKT equality error to be added by P2.',J_abs=[0]*8,D_abs=d_abs,aref_abs=ae,R_abs=eq0['regularizer'],
 model=abi['xml_sha256'],abi=abi['native_sha256'],real_reference='06E normalized real rotations and rigid-body real ideal at the very same state, yaw invariance only in the exact model',
 steps=0,dispatches=0,native_full_domain=True,conditional_on=['pinned libm/CPU and RN-nearest x86 ABI with no underflow flushing of relevant normal operations','06D equality transfer plus 06E A subset nesting','immutable single bilateral equality, no contact, no actuator saturation or other supplied force','acceleration bounds taken from the same ideal Taylor kernel; separate P2 output checks this premise'])
dump(O/'joint_coefficient_error.json',sout)
dump(C/'crb_matrix_roundoff.json',dict(bodywise=body_trace,composite_spatial_inertia_abs=[[x.e for x in row] for row in cr],local_spatial_inertia_abs=[[x.e for x in row] for row in I],dof_axis_abs=[[x.e for x in row] for row in S],sparse_mass_parents=parents,assembly='mass entries on ancestor chain only, two sibling slide columns have exactly zero cross term',subtree_com_abs=[t.e for t in com],M_abs=sout['mass_abs'],M_range=sout['mass_range'],same_point=True))
dump(B/'bias_force_roundoff.json',dict(gravity_ideal_range=[[a.l,a.h] for a in grav],velocity_centrifugal_coriolis_ideal_range=[[a.l,a.h] for a in cori],gravity_separate_pass_error=[a.e for a in grav],velocity_separate_pass_error=[a.e for a in cori],native_cvel_abs_by_link=[[x.e for x in row] for row in vv],native_bias_acceleration_abs_by_link=[[x.e for x in row] for row in aa],native_accumulated_wrench_abs_by_link=[[x.e for x in row] for row in ff],field_semantics='Two component recursions describe ideal contributions; bias_abs covers native single-pass sum with all shared ancestors and roundoff.',pdamping_range=[[(-m['damps'][i]*v[i]).l,(-m['damps'][i]*v[i]).h] for i in range(8)],stored_vs_real_K=HIGH(float(deltaK)),stored_vs_real_B=HIGH(float(deltaB)),bias_abs=sout['bias_abs'],servo_abs=sout['servo_abs'],bias_ranges=[[u.l,u.h] for u in bias],servo_ranges=[[u.l,u.h] for u in servo],free_abs=sout['free_abs'],free_ranges=sout['free_range'],D_abs=d_abs,aref_abs=sout['aref_abs'],R_abs=sout['R_abs']))
print('maximum M',np.max(sout['mass_abs']),'free',sout['free_abs'],'KKT',kr)
