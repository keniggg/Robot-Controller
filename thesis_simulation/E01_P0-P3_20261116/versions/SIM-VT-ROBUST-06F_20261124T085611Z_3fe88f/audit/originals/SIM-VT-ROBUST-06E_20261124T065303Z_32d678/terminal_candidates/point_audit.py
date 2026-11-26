"""Outward quadratic tests on actual native output and source; quantify second differences for each direction."""
from base import *
import numpy as np,sys
sys.path.insert(0,str(D/'nonlinear_invariance'))
from membership import neg,pos,signed_form
from point_forms import product
def main():
 f=np.load(T/'shapes.npz');raw=np.load(T/'native_probe_states.npz');rawindex=readrows(T/'native_probe_index.csv')
 xx=raw['x'];yy=raw['y'];ref=np.array([int(r['ref']) for r in rawindex]);c=np.tile(f['center'],(len(xx),1));c[:,0]=f['refs'][ref,0];d=f['D'];A=f['A']
 zl=neg(neg(xx-c)/d);zu=pos(pos(xx-c)/d);yl=neg(neg(yy-c)/d);yu=pos(pos(yy-c)/d)
 ai=neg(neg(A*d[None,:])/d[:,None]);aj=pos(pos(A*d[None,:])/d[:,None]);ml=np.zeros_like(zl);mu=ml.copy()
 for j in range(24):
  a,b=product(ai[:,j],aj[:,j],zl[:,j:j+1],zu[:,j:j+1]);ml=neg(ml+a);mu=pos(mu+b)
 el=neg(yl-mu);eu=pos(yu-ml)
 rho=float(f['A_rho']);forms={k[:-2]:(f[k],f[k[:-2]+'_W']) for k in f.files if k.endswith('_P')}
 idx=np.arange(len(ref));out=[];ex=[];curv=[];rows_by={}
 for k in ['A','B','C','D']:
  active=np.array([r['candidate']==k for r in rawindex]);indices=idx[active];pnum=0;stats=[]
  maplist=dict(A=[('A',1.)],B=[('A',1.)]+[(l,float(f['B_R'])) for l in forms if l.startswith('B_')],C=[('A',float(f['phase_level'][-1]))],D=[('D',1.)])[k]
  score=[[],[],[]];imgs=[];normcost=[]
  for fid,rad in maplist:
   areas=np.where(active);pm,wm=forms[fid];v0,v1=signed_form(zl[areas],zu[areas],pm);u0,u1=signed_form(yl[areas],yu[areas],pm);w0,w1=signed_form(el[areas],eu[areas],wm)
   area_low=neg(rad*rad);area_high=pos(rad*rad);budget=neg(neg(1-pos(rho*rho))*area_low)
   assert np.all(v1<=area_low)
   score[0].append(pos(v1/area_low));score[1].append(pos(u1/area_low));score[2].append(pos(w1/budget));imgs.append(neg(u0/area_high));normcost.append(neg(w0/pos(pos(1-neg(rho*rho))*area_high)))
  vmax,umax,wmax=map(lambda v:np.maximum.reduce(v),score)
  ulow=np.maximum.reduce(imgs);wlow=np.maximum.reduce(normcost)
  for j,i in enumerate(indices):
   r=rawindex[i];outi=dict(**r,source_V_hi=float(vmax[j]),image_V_hi=float(umax[j]),image_V_lo=float(ulow[j]),normalized_cost_hi=float(wmax[j]),normalized_cost_lo=float(wlow[j]),inside_verified=bool(umax[j]<=1),strict_native_exit=bool(ulow[j]>1))
   if k=='D':
    t=((xx[i]-c[i])/d)@f['D_common_vector']/float(f['D_common_support'])
    ty=((yy[i]-c[i])/d)@f['D_common_vector']/float(f['D_common_support'])
    outi.update(region_before='LR' if abs(t)<=.05 else 'L' if t<0 else 'R',region_after='LR' if abs(ty)<=.05 else 'L' if ty<0 else 'R')
   else:outi.update(region_before='',region_after='')
   out.append(outi);rows_by[k,int(r['ref']),r['label'],float(r['alpha'])]=(i,outi)
  if np.any(ulow>1):
   ids2=np.where(ulow>1)[0];j=int(ids2[np.argmax(ulow[ids2])]);ex.append(dict(claim='full native closure '+k,pair=int(indices[j]),evidence=float(ulow[j]),meaning='inside candidate input; output strict outside',second_pair=''))
 # For C, one step X1->X2 is a distinct stronger claim than fifty individual conditional contractions.
 old_r=float(f['phase_level'][50])
 cases=[(i,o) for i,o in rows_by.values() if o['candidate']=='A' and o['ref']=='0' and o['image_V_lo']>pos(old_r*old_r)]
 assert cases
 i,o=max(cases,key=lambda t:t[1]['image_V_lo'])
 ex.append(dict(claim='unconditional X1 to X2 on a single native edge',pair=i,evidence=o['image_V_lo'],meaning='actual contained X1 image above X2 squared radius %.17g; scheduled C uses 50 edges'%old_r,second_pair=''))
 # Strict native counterexample to "holding qL+qR fixed uniquely determines successor".
 i,a=rows_by['A',0,'axis1',-.99999999];j,b=rows_by['A',0,'axis1',.99999999]
 assert np.array_equal(xx[i,6:8],xx[j,6:8]) and np.any(yy[i,22:24]!=yy[j,22:24])
 ex.append(dict(claim='one scalar qL+qR uniquely determines native common/differential slider output',pair=i,evidence=float(np.max(abs(yy[i,22:24]-yy[j,22:24]))),meaning='same finger positions, velocities and warmstart, different arm state; resulting finger warmstart differs',second_pair=j))
 # Rigorous evidence that removing the finite Newton warm input does not preserve every final bit in this model.
 for rr in [0,int(ref[ref!=0][0])]:
  pairs=[]
  for l in ['axis'+str(h) for h in range(16,24)]+['common22','differential22']:
   i,a=rows_by['A',rr,l,-.99999999];j,b=rows_by['A',rr,l,.99999999]
   if np.array_equal(xx[i,:16],xx[j,:16]) and not np.array_equal(yy[i],yy[j]):pairs.append((np.max(abs(yy[i]-yy[j])),i,j))
  if pairs:
   dist,i,j=max(pairs);ex.append(dict(claim='warmstart may be deleted without changing native binary successor',pair=i,evidence=float(dist),meaning='identical reference, q, v; only warmstart sign differs',second_pair=j));break
 for (k,r,label,a),(i,o) in rows_by.items():
  if a<=0:continue
  j=rows_by[k,r,label,-a][0];ic=rows_by[k,r,'center',0.][0]
  # Directed even residual: second difference using actual rounded inputs, remove non-symmetry in source via precomputed e.
  dl=neg(neg(el[i]+el[j])-pos(2*eu[ic]));du=pos(pos(eu[i]+eu[j])-neg(2*el[ic]))
  curv.append(dict(candidate=k,ref=r,direction=label,positive_pair=i,negative_pair=j,center_pair=ic,even_second_defect_inf_lower=float(np.max(np.maximum(0,np.maximum(dl,-du)))),even_second_defect_inf_upper=float(np.max(np.maximum(abs(dl),abs(du))))))
 table(T/'native_point_bounds.csv',out);table(T/'directional_second_differences.csv',curv);table(T/'terminal_counterexamples.csv',ex)
 save(T/'native_point_summary.json',dict(candidates={k:dict(points=sum(a['candidate']==k for a in out),max_image=max(a['image_V_hi'] for a in out if a['candidate']==k),max_directional_cost_ratio=max(a['normalized_cost_hi'] for a in out if a['candidate']==k),exact_point_exits=sum(a['strict_native_exit'] for a in out if a['candidate']==k)) for k in 'ABCD'},directional_second_differences=len(curv),counterexamples=len(ex),source=sha(T/'native_probe_states.npz')))
if __name__=='__main__': main()
