"""Exact rational optimum and KKT residual on stored native coefficients of six physical fibers."""
from pathlib import Path
import sys,math
from fractions import Fraction as F
import itertools,collections
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'audit'))
from io06e import *
srcfile=src('C','interval_transition/static_map.py');sys.path.insert(0,str(srcfile.parent));import static_map as sm
import numpy as np
from math import sqrt
f=np.load(R/'terminal_candidates/shapes.npz');P=f['A_P'];D=f['D'];center=f['center'];ref=f['refs']
m=rows(R/'nonlinear_invariance/near_stationary_candidates.csv')
with np.load(R/'nonlinear_invariance/near_stationary_witnesses.npz') as ar:x=ar['x'];y=ar['y']
assert len(m)==len(x)==len(y)==len(set(r['input_hash'] for r in m))
assert all(sm.vhash(i)==r['input_hash'] and sm.vhash(j)==r['image_hash'] for i,j,r in zip(x,y,m))
def lo(a):
 z=float(a);return float(np.nextafter(z,-np.inf)) if F(z)>a else z
def hi(a):return -lo(-a)
def sqrtbound(k):
 d=sqrt(float(k));l=d;h=d
 while F(l)**2>k:l=float(np.nextafter(l,-np.inf))
 while F(h)**2<k:h=float(np.nextafter(h,np.inf))
 return l,h
def exact_system(q,v,r):
 u=sm.seed.copy();u[:33]=np.r_[0.,q,v,np.zeros(8),ref[r]]
 d=sm.mj.MjData(sm.m);sm.mj.mj_setState(sm.m,d,u,8191);sm.mj.mj_forward(sm.m,d)
 assert d.nefc==1 and d.ne==1 and not d.ncon and d.time==0
 J=list(map(F,d.efc_J.reshape(8)));w=F(d.efc_D[0]);a=F(d.efc_aref[0])
 M=np.empty((8,8));sm.mj.mj_fullM(sm.m,M,d.qM)
 K=[[F(M[i,j])+J[i]*w*J[j] for j in range(8)] for i in range(8)]
 rhs=[F(d.qfrc_smooth[i])+J[i]*w*a for i in range(8)]
 A=[row[:]+[b] for row,b in zip(K,rhs)]
 for i in range(8):
  assert A[i][i]>0
  A[i]=[v/A[i][i] for v in A[i]]
  for j in range(8):
   if j!=i:
    t=A[j][i];A[j]=[v-t*p for v,p in zip(A[j],A[i])]
 star=[r[-1] for r in A];assert all(sum(a*b for a,b in zip(row,star))==v for row,v in zip(K,rhs))
 return K,rhs,star
def form(z,xc):
 z=[(F(a)-F(b))/F(s) for a,b,s in zip(z,xc,D)]
 return sum(F(P[i,j])*z[i]*z[j] for i in range(24) for j in range(24))
a_cap=F(get(R/'terminal_candidates/solver_channel_budget.json')['if_all_budget_used_for_solver_acceleration_l2_error_cap'])
k_cap=F(get(R/'terminal_candidates/solver_channel_budget.json')['if_all_budget_used_for_exact_shared_coefficient_solver_KKT_residual_l2_cap'])
systems={};per=[];out=[]
for rec,srcx,dsty in zip(m,x,y):
 r=int(rec['row']);xc=center.copy();xc[0]=ref[r,0];k=(r,int(rec['mode']))
 if k not in systems:systems[k]=exact_system(srcx[:8],srcx[8:16],r)
 K,rhs,star=systems[k];a=[F(v) for v in dsty[16:]]
 de=[v-b for v,b in zip(a,star)];gr=[sum(i*j for i,j in zip(row,a))-b for row,b in zip(K,rhs)]
 e2=sum(v*v for v in de);g2=sum(v*v for v in gr)
 elo,ehi=sqrtbound(e2);glo,ghi=sqrtbound(g2)
 per.append(dict(idx=int(rec['idx']),reference_row=r,mode=k[1],accepted_iterations=int(rec['accepted_newton_iterations']),input_sha=rec['input_hash'],stored_binary_optimum_l2_lower=elo,stored_binary_optimum_l2_upper=ehi,exact_kkt_l2_lower=glo,exact_kkt_l2_upper=ghi,exceeds_accel_sufficient_target=e2>a_cap*a_cap,exceeds_residual_sufficient_target=g2>k_cap*k_cap,inside=rec['inside_input']=='True',image_contained=rec['inside_image']=='True'))
for it in sorted(set(t['accepted_iterations'] for t in per)):
 records=[s for s in per if s['accepted_iterations']==it and s['inside']]
 for basis in ['exact_kkt_l2_lower','stored_binary_optimum_l2_lower']:
  w=max(records,key=lambda a:a[basis]);i=w['idx'];xc=center.copy();xc[0]=ref[w['reference_row'],0];iv=form(x[i],xc);ov=form(y[i],xc)
  assert iv<F(1,1024) and ov<F(1,1024)
  out.append(dict(criterion=basis,representative=w,source_x=x[i].tolist(),source_y=y[i].tolist(),input_V_upper=hi(iv),output_V_upper=hi(ov),strictly_in_selected_domain=True,claim_scope='quadratic optimum on the same stored M, D, free, aref only'))
tab('nonlinear_invariance/exact_exit_residuals.csv',per)
put('nonlinear_invariance/near_stationary_receipt.json',dict(unique_static_cases=len(per),source_forward_calls_at_probe=len(per)+6,additional_coefficient_audit_static_forwards=len(systems),accepted_iterations=dict(collections.Counter(str(r['accepted_iterations']) for r in per)),in_selected_domain=sum(bool(r['inside']) for r in per),images_inside=sum(bool(r['image_contained']) for r in per),all_concrete_cases_inclusion=True,acceleration_sufficient_target=float(a_cap),exceed_accel_target=sum(r['exceeds_accel_sufficient_target'] for r in per),residual_sufficient_target=float(k_cap),exceed_residual_target=sum(r['exceeds_residual_sufficient_target'] for r in per),representatives=out,source_sha256={n:sha(R/'nonlinear_invariance'/n) for n in ['near_stationary.py','near_stationary_candidates.csv','near_stationary_witnesses.npz','exact_exit_residuals.csv','assess_exit.py']},native_steps=0,notes='Output accelerations of the original finite solver, measured on disconnected static state copies. Number of accepted iterations alone does not identify exact internal CGsearch return code. Caps are sufficient, not necessary.'))
