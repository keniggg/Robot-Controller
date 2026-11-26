"""Directed forms on finite witness pairs, with signed directional curvatures and native branch labels."""
from common import *
from membership import signed_form,neg,pos
import numpy as np
def product(a,b,c,d):
    s=[a*c,a*d,b*c,b*d]
    return neg(np.minimum.reduce(s)),pos(np.maximum.reduce(s))
def main():
    allrows=[];curves=[];contracts={}
    for file,params,probes in [('native','design_parameters','native_probes'),('quiet','quiet_parameters','quiet_probes')]:
        ar=rows(N/(probes+'.csv'))
        nn='native_probe_states' if file=='native' else 'quiet_probe_states'
        with np.load(N/(nn+'.npz')) as f:xs=f['x'];ys=f['y'];labels=f['labels']
        z=np.load(N/(params+'.npz'));d=z['D'];A=z['A'];cent=z['center'];refs=z['refs']
        Aslo=neg(neg(A*d[None,:])/d[:,None]);Ashi=pos(pos(A*d[None,:])/d[:,None])
        for key in set(a['candidate'] for a in ar):
            idx=[i for i,a in enumerate(ar) if a['candidate']==key];xr=xs[idx];yr=ys[idx]
            cr=np.tile(cent,(len(idx),1));cr[:,0]=refs[labels[idx,0].astype(int),0]
            lo=neg(neg(xr-cr)/d);hi=pos(pos(xr-cr)/d);yl=neg(neg(yr-cr)/d);yh=pos(pos(yr-cr)/d)
            linlo=np.zeros_like(lo);linhi=np.zeros_like(lo)
            for j in range(24):
                a,b=product(Aslo[:,j],Ashi[:,j],lo[:,j:j+1],hi[:,j:j+1])
                linlo=neg(linlo+a);linhi=pos(linhi+b)
            P=z[key+'_P'];W=z[key+'_W'];rho,R=z[key+'_gamma_R']
            ei,ea=neg(yl-linhi),pos(yh-linlo)
            a,b=signed_form(ei,ea,W);v0,v1=signed_form(lo,hi,P);u0,u1=signed_form(yl,yh,P)
            caplo=neg(neg(1-pos(rho*rho))*neg(R*R));caphi=pos(pos(1-neg(rho*rho))*pos(R*R))
            xlo=neg(R*R);xhi=pos(R*R)
            assert np.all(v1<xlo)
            records=[]
            for k,i in enumerate(idx):
                r=ar[i];out=dict(candidate=key,reference=int(r['reference']),direction=r['direction'],radius_fraction=r['radius_fraction'],newton_iterations=int(r['newton_iterations']),
                    input_V_over_R2_hi=float(pos(v1[k]/xlo)),image_V_over_R2_hi=float(pos(u1[k]/xlo)),
                    Schur_cost_ratio_lo=float(neg(a[k]/caphi)),Schur_cost_ratio_hi=float(pos(b[k]/caplo)),
                    inside_image_proved=bool(u1[k]<xlo),violates_sufficient_cost=bool(a[k]>caphi))
                records.append(out)
            allrows.extend(records)
            # This finite central secant describes directional even nonlinear curvature; it is not a global Hessian enclosure.
            for iref in sorted({a['reference'] for a in records}):
                chosen=[k for k,a in enumerate(records) if a['reference']==iref]
                c=next(k for k in chosen if records[k]['direction']=='centre')
                for name in sorted({records[k]['direction'] for k in chosen}-{'centre'}):
                    kk=[k for k in chosen if records[k]['direction']==name]
                    for rad in [.5,.99999999]:
                        plus=next(k for k in kk if float(records[k]['radius_fraction'])==rad)
                        minus=next(k for k in kk if float(records[k]['radius_fraction'])==-rad)
                        e2lo=neg(neg(yl[plus]+yl[minus])-pos(2*yh[c]))/(rad*R)**2
                        e2hi=pos(pos(yh[plus]+yh[minus])-neg(2*yl[c]))/(rad*R)**2
                        curves.append(dict(candidate=key,reference=iref,direction=name,radius_fraction=rad,
                          observed_second_difference_scaled_linf=float(np.max(np.maximum(abs(e2lo),abs(e2hi)))),
                          newton_counts=[records[i]['newton_iterations'] for i in (minus,c,plus)]))
            contracts[key]=dict(rows=len(records),all_point_images_inside=all(x['inside_image_proved'] for x in records),upper_largest_point_cost_ratio=max(x['Schur_cost_ratio_hi'] for x in records),lower_largest_point_cost_ratio=max(x['Schur_cost_ratio_lo'] for x in records),
                largest_point_image_ratio_upper=max(x['image_V_over_R2_hi'] for x in records),sufficient_cost_failures=sum(x['violates_sufficient_cost'] for x in records),
                newton_iterations=sorted(set(x['newton_iterations'] for x in records)),whole_native_cost_upper=None)
    allrows.sort(key=lambda r:(r['candidate'],r['reference'],r['direction'],float(r['radius_fraction'])))
    curves.sort(key=lambda r:(r['candidate'],r['reference'],r['direction'],r['radius_fraction']))
    csvout(N/'directed_probe_forms.csv',allrows);csvout(N/'directional_second_differences.csv',curves)
    dump(N/'directed_point_certificates.json',dict(results=contracts,states=len(allrows),meaning='individual binary input/output points with outward cross terms for P and W; finite-difference second differences do not enclose the full Jacobian or Hessian'))
if __name__=='__main__':main()
