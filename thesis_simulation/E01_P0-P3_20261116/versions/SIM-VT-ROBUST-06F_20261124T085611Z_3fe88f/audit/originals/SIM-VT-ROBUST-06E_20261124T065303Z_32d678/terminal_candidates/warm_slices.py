"""Compare native costs on every admissible 8D warm input at many exact frozen q,v,r fibers."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent))
from base import *
sys.path.insert(0,str(C/'interval_transition'))
import static_map as sm
from static_map import np
from warm_math import branch,pt,widen
def main():
 assert list(sm.m.dof_parentid)==[-1,0,1,2,3,4,5,5] and not np.any(sm.m.dof_simplenum)
 f=np.load(T/'shapes.npz');d=f['D'];ref=f['refs'];xc=f['center']
 candidates=[]
 for row,rr in enumerate(ref):
  q=xc.copy();q[0]=rr[0];candidates.append(('center',row,q.copy()))
 src=np.load(T/'selected_point_states.npz')['x']
 for r,x in zip(readrows(T/'selected_points.csv'),src):candidates.append(('directional',int(r['ref']),x.copy()))
 with np.load(C/'interval_transition/finite_states.npz') as old,np.load(D/'nonlinear_invariance/extended_graph.npz') as ext:graph=np.concatenate([old['frozen'],ext['states']],axis=1)
 reach=np.load(T/'membership_A_R32.npz')
 for row,j in enumerate(reach['first_final_suffix']):
  candidates.append(('first_finite_entry',row,graph[row,j].copy()))
 support={(r['form'],r['observable']):r for r in readrows(T/'component_support.csv')};w=[widen((float(support['A','warm'+str(i)]['lower'])/32,float(support['A','warm'+str(i)]['upper'])/32),0.) for i in range(8)]
 cb={(r['quantity'],int(r['i']),int(r['j'])):(float(r['lower']),float(r['upper'])) for r in readrows(T/'warm_model_coefficients.csv')}
 cache={};recs=[];frecord=[]
 for kind,i,x in candidates:
  q=x[:8];v=x[8:16];refi=ref[i];key=sm.vhash(np.r_[q,v,refi])
  if key not in cache:
   data=sm.mj.MjData(sm.m);u=sm.seed.copy();u[0]=0.;u[1:9]=q;u[9:17]=v;u[17:25]=x[16:];u[25:33]=refi;sm.mj.mj_setState(sm.m,data,u,sm.spec);sm.mj.mj_forward(sm.m,data)
   assert data.time==0 and data.ncon==0 and data.nefc==1 and np.array_equal(data.efc_J,[0]*6+[1,1])
   M=np.empty((8,8));sm.mj.mj_fullM(sm.m,M,data.qM)
   # Projected ellipsoid supports define a superset of every legal warm vector at this q,v.
   Fsup=[pt(t) for t in data.qfrc_smooth];asi=[pt(t) for t in data.qacc_smooth]
   R=pt(data.efc_R[0]);ar=pt(data.efc_aref[0]);b=pt(data.efc_b[0])
   mw=[[pt(t) for t in row] for row in M]
   cw,cs,piv=branch(mw,Fsup,w,R,ar,asi,b)
   cw2,cs2,piv=branch(mw,Fsup,w,R,ar)
   selector='WARM' if cw[1]<=cs[0] else ('SMOOTH' if cw[0]>cs[1] else 'UNKNOWN')
   dM=max(max(0.,m-cb['M',j,k][1],cb['M',j,k][0]-m) for j,line in enumerate(M) for k,m in enumerate(line))
   dF=max(max(0.,v0-cb['free',j,0][1],cb['free',j,0][0]-v0) for j,v0 in enumerate(data.qfrc_smooth))
   cache[key]=dict(cw_lo=cw[0],cw_hi=cw[1],cs_lo=cs[0],cs_hi=cs[1],margin=cs[0]-cw[1],selector=selector,native_unconditional_eight_warm=True,source_round_sparse_recompute_warm_hi=cw2[1],source_round_sparse_recompute_smooth_lo=cs2[0],M_outside_analytic_band=dM,free_outside_analytic_band=dF,coef_row=len(frecord))
   frecord.append(np.r_[q,v,refi,M.ravel(),data.qfrc_smooth,data.qacc_smooth,data.efc_R[0],data.efc_aref[0],data.efc_b[0]])
  recs.append(dict(kind=kind,ref_row=i,fiber_hash=key,**cache[key]))
 table(T/'warm_all8_native_slices.csv',recs)
 with (T/'warm_all8_native_coefs.npz').open('xb') as o:np.savez_compressed(o,rows=np.array(frecord),columns='q8 v8 ref8 dense_M64 row_major f_smooth8 a_smooth8 R aref efc_b')
 save(T/'warm_all8_native_receipt.json',dict(actual_native_static_forward_calls=len(cache),requested_rows=len(recs),all_247_reference_rows=True,sources=['247 frozen equilibrium fiber rows','189 directed selected small-ellipsoid witnesses','247 finite first terminal-entrance fiber rows'],
   quantified='every admissible 8D warmstart for each fixed q,v,ref; 16 remaining physical q/v coordinates fixed at these fibers',identified_warm_fibers=sum(v['selector']=='WARM' for v in cache.values()),unresolved_fibers=sum(v['selector']=='UNKNOWN' for v in cache.values()),
   global_outer_warm_hi=max(r['cw_hi'] for r in cache.values()),global_outer_smooth_lo=min(r['cs_lo'] for r in cache.values()),smallest_matched_fiber_margin=min(r['margin'] for r in cache.values()),actual_measured_coefficient_outside_m=max(r['M_outside_analytic_band'] for r in cache.values()),actual_measured_coefficient_outside_free=max(r['free_outside_analytic_band'] for r in cache.values()),warm_eight_outer_intervals=w,
   model=sm.sha(sm.xml),binary=sm.inputs['runtime_libmujoco.so.3.2.3']['sha256'],output=sha(T/'warm_all8_native_coefs.npz'),full_native_QV_continuum=False,warmstart_selector_only=True,integrations=0,dispatches=0))
if __name__=='__main__':main()
