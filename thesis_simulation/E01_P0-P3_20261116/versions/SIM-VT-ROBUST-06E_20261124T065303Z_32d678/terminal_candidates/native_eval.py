"""Actual native coefficient/finite Newton witnesses at new terminal boundaries; no native advancement."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent))
from base import *
sys.path.insert(0,str(C/'interval_transition'))
import static_map as sm
from static_map import np
def main():
 f=np.load(T/'shapes.npz');d=f['D'];center=f['center'];refs=f['refs'];as_=f['As'];rho=float(f['A_rho'])
 P0=f['D_P'];P=f['A_P'];b=f['D_common_vector'];u=f['D_direction'];sig=float(f['D_common_support'])
 rows=[];inputs=[];outputs=[];probes=[];local=[];yy={}
 unit=np.eye(24)
 def native(x,r):return sm.evaluate(x[:8],x[8:16],x[16:],r,0.,details='graph')
 bases={'A':[(P,1.)],'B':[(P,1.)]+[(f[k],float(f['B_R'])) for k in f.files if k.startswith('B_') and k.endswith('_P')],'C':[(P,float(f['phase_level'][-1]))],'D':[(P0,1.)]}
 dbase=[('axis'+str(j),h) for j,h in enumerate(unit)]
 for j in [6,14,22]:
  for tag,v in [('common',unit[j]+unit[j+1]),('differential',unit[j]-unit[j+1])]:dbase.append((tag+str(j),v))
 dbase.extend([('arm23',unit[1]+unit[2]),('coupled_qw',unit[6]+unit[7]+unit[22]-unit[23])])
 for k,forms in bases.items():
  px=forms[0][0];l=np.linalg.cholesky(px).T
  _,_,v=np.linalg.svd(l@as_@np.linalg.inv(l))
  dirs=dbase+[('critical_gain'+str(i),np.linalg.solve(l,v[i])) for i in range(3)]+[('common_support',np.linalg.solve(px,b))]
  rng=np.random.default_rng(6060)
  dirs.extend(('sphere'+str(i),np.linalg.solve(l,rng.standard_normal(24))) for i in range(80))
  for row in [0,int(refs[:,0].argmax()),int(refs[:,0].argmin())]:
   xc=center.copy();xc[0]=refs[row,0]
   for label,direction in [('center',unit[0])]+dirs:
    norm=max(float(np.sqrt(direction@pm@direction)/rad) for pm,rad in forms)
    for alpha in [0.] if label=='center' else [-.99999999,.99999999]:
     z=alpha*direction/norm;x=xc+d*z;y,co=native(x,refs[row])
     yy[k,row,label,alpha]=y
     inputs.append(x);outputs.append(y)
     rows.append(dict(candidate=k,ref=row,label=label,alpha=alpha,newton=co[-1]))
     if label=='center':local.append(dict(candidate=k,ref=row,type='actual_native_center_drift',image_scaled_inf=float(np.max(np.abs((y-xc)/d)))))
 # Distinct regional expansion centers and centered differences cover all 24 argument columns.
 dx=np.r_[[1e-6]*6,[1e-8]*2,[1e-5]*6,[1e-6]*2,[1e-4]*6,[1e-6]*2]
 for side in [-1,1]:
  row=0;xc=center.copy();xc[0]=refs[row,0];zr=side*.2*u;xr=xc+d*zr
  yc=native(xr,refs[row])[0];jr=np.empty((24,24))
  for j in range(24):
   delta=dx[j]*unit[j];jr[:,j]=(native(xr+delta,refs[row])[0]-native(xr-delta,refs[row])[0])/(2*dx[j])
  probes.append(jr)
  local.append(dict(candidate='D',ref=0,type='left_expansion_J' if side<0 else 'right_expansion_J',image_scaled_inf=float(np.max(abs((jr-f['A'])*d[None,:]/d[:,None])))))
 # all probes are detached native static queries, no call to a native integration entry point.
 with (T/'native_probe_states.npz').open('xb') as o:np.savez_compressed(o,x=np.array(inputs),y=np.array(outputs),jac_D=np.array(probes))
 table(T/'native_probe_index.csv',rows);table(T/'regional_jacobians_and_drift.csv',local)
 save(T/'native_probe_receipt.json',dict(native_coeff_calls=sm.coef_calls,point_pairs=len(rows),outside_solver_iterations=sorted(set(i['newton'] for i in rows)),model=sm.sha(sm.xml),kernel=sha(C/'interval_transition/static_map.py'),native_binary=sm.inputs['runtime_libmujoco.so.3.2.3']['sha256'],shape=sha(T/'shapes.npz'),new_integrator_calls=0,controller_dispatches=0,hypothesis='finite points only; actual native coefficients and final solver state bound to detached transition arithmetic'))
if __name__=='__main__':main()
