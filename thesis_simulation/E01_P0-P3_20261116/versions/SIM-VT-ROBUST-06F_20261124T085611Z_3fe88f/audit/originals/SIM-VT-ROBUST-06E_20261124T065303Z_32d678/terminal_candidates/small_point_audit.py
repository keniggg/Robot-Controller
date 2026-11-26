"""Actual binary one-boundary witnesses at the selected radius, with exact stored-force residuals."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent))
from base import *
from fractions import Fraction as F
sys.path.insert(0,str(C/'interval_transition'))
import static_map as sm
from static_map import np
from mathematics_stub import exact_v
def main():
 f=np.load(T/'shapes.npz');P=f['A_P'];d=f['D'];refs=f['refs'];u=np.eye(24);r=1/32
 L=np.linalg.cholesky(P).T;_,_,v=np.linalg.svd(L@f['As']@np.linalg.inv(L))
 dirs=[('axis'+str(i),c) for i,c in enumerate(u)]
 dirs.extend([('gain',np.linalg.solve(L,v[0])),('warm_common',u[22]+u[23]),('warm_diff',u[23]-u[22]),('q_common',u[6]+u[7]),('q_diff',u[7]-u[6]),('v_common',u[14]+u[15]),('v_diff',u[15]-u[14])])
 rows=[];states=[]
 for j in [0,int(refs[:,0].argmin()),int(refs[:,0].argmax())]:
  ref=refs[j];xc=f['center'].copy();xc[0]=ref[0]
  for label,dirs0 in [('center',u[0])]+dirs:
   for alpha in ([0.] if label=='center' else [-.99999999,.99999999]):
    x=xc+d*(alpha*r/np.sqrt(dirs0@P@dirs0)*dirs0);y,co=sm.evaluate(x[:8],x[8:16],x[16:],ref,0.,details='graph')
    mi,der,ff,fc,acc,aw,nit=co
    H=[[F(0) for _ in range(8)] for _ in range(8)]
    for i in range(8):
     ix=int(sm.m.dof_Madr[i]);jj=i
     while jj>=0:
      H[i][jj]=H[jj][i]=F(float(mi[ix]));ix+=1;jj=int(sm.m.dof_parentid[jj])
    rg=[sum(h*F(float(t)) for h,t in zip(row,aw))-F(float(fi))-F(float(ci)) for row,fi,ci in zip(H,ff,fc)]
    # Physical coordinates, center and scales are binary64 rational values exactly.
    def val(state):
     z=[(F(float(a))-F(float(b)))/F(float(c)) for a,b,c in zip(state,xc,d)]
     return sum(t*sum(F(float(v))*s for v,s in zip(pr,z)) for pr,t in zip(P,z))
    vin=val(x);vout=val(y);assert vin<F(1,1024)
    # sqrt conversion for reporting is outward inflated by one ULP after forming the exact square.
    residual=float(np.nextafter(np.sqrt(float(sum(a*a for a in rg))),np.inf))
    rows.append(dict(ref=j,direction=label,alpha=alpha,source_ratio=float(vin*1024),target_ratio=float(vout*1024),source_exact_inside=True,image_exact_inside=bool(vout<=F(1,1024)),finite_Newton=nit,stored_force_balance_residual_l2_upper=residual))
    states.append((x,y))
 with (T/'selected_point_states.npz').open('xb') as o:np.savez_compressed(o,x=np.array([p[0] for p in states]),y=np.array([p[1] for p in states]))
 table(T/'selected_points.csv',rows)
 save(T/'selected_point_receipt.json',dict(point_pairs=len(rows),distinct_reference_rows=3,signed_common_differential=True,frozen_model=sm.sha(sm.xml),source=sha(C/'interval_transition/static_map.py'),actual_static_forward_calls=sm.coef_calls,new_integration=0,
   image_exact_inside=sum(q['image_exact_inside'] for q in rows),max_image_ratio=max(q['target_ratio'] for q in rows),largest_stored_force_residual_l2=max(q['stored_force_balance_residual_l2_upper'] for q in rows),iteration_counts=sorted(set(q['finite_Newton'] for q in rows)),scope='exact rational evaluation of native rounded qM, qacc warmstart, smooth and constraint force residual. Does not cover model coefficient perturbations or whole-set branches.'))
if __name__=='__main__':main()
