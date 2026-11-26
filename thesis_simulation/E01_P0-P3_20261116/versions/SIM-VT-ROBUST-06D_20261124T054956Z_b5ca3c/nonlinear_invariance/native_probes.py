"""Native scratch coefficients. All boundary values are formed on detached arrays. No integrator."""
from pathlib import Path
import sys,os
sys.path.insert(0,str(Path(__file__).resolve().parent))
from common import *
sys.path.insert(0,str(C/'interval_transition'))
import static_map as sm
from static_map import np
def main():
    eq=read(C/'equilibrium/bound_candidate.json')
    with np.load(C/'equilibrium_search/bench_path.npz') as f: refs=f['ref']
    with np.load(C/'terminal_invariant/ellipsoid_parameters.npz') as f: P0=f['P'];D0=f['state_scale']
    old=read(C/'terminal_invariant/ellipsoid_certificate.json')
    R0=old['ellipsoid_radius'];cent=np.r_[eq['q8'],np.zeros(16)]
    def native(x,r):
        return sm.evaluate(x[:8],x[8:16],x[16:],r,0.,details='graph')
    rowsref=[0,int(refs[:,0].argmin()),int(refs[:,0].argmax())]
    jac={};drifts=[];dx=np.r_[[1e-6]*6,[1e-8]*2,[1e-5]*6,[1e-6]*2,[1e-4]*6,[1e-6]*2]
    for i in rowsref:
        xc=cent.copy();xc[0]=refs[i,0]
        y,coeff=native(xc,refs[i]);drifts.append(y-xc)
        mat=[]
        for j in range(24):
            d=np.zeros(24);d[j]=dx[j]
            mat.append((native(xc+d,refs[i])[0]-native(xc-d,refs[i])[0])/(2*d[j]))
        jac[i]=np.asarray(mat).T
    A=jac[0];As=A*D0[None,:]/D0[:,None]
    opt=read(T/'protocol.json');alpha=opt['discount_design']
    power=As/alpha
    P=np.eye(24)
    for k in range(16):
        P+=power.T@P@power
        power=power@power
        if np.linalg.norm(power)<1e-15:break
    P=(P+P.T)/2
    Rbase=R0*np.sqrt(np.linalg.inv(P0)[0,0]/np.linalg.inv(P)[0,0])
    shapes={'A_original_P_R':(P0,R0,opt['old_gamma']),'B_discount_P_R':(P,Rbase,opt['young_proof_gamma']),
            'B_discount_P_half':(P,Rbase/2,opt['young_proof_gamma']),'B_discount_P_quarter':(P,Rbase/4,opt['young_proof_gamma'])}
    mats={};all_rows=[];xx=[];yy=[];metadata=[]
    for key,(P,R,gamma) in shapes.items():
        Q=gamma**2*P-As.T@P@As
        Q=(Q+Q.T)/2
        W=P+P@As@np.linalg.solve(Q,As.T@P)
        W=(W+W.T)/2
        W=W*1.03+np.eye(24)
        mats[key+'_P']=P;mats[key+'_W']=W;mats[key+'_gamma_R']=np.array([gamma,R])
        uni=np.eye(24);direct=[('axis'+str(k),kvec) for k,kvec in enumerate(uni)]
        for k,p in enumerate([6,14,22]):
            direct.extend([('sliders_common_'+str(k),uni[p]+uni[p+1]),('sliders_diff_'+str(k),uni[p]-uni[p+1])])
        L=np.linalg.cholesky(P).T
        _,_,right=np.linalg.svd(L@As@np.linalg.inv(L));gain=np.linalg.solve(L,right[0])
        direct.extend([('gain'+str(j),np.linalg.solve(L,right[j])) for j in range(3)])
        up=lambda d:d/np.sqrt(d@P@d)
        for k in [6,14]:
            for frac in [0.1,0.5,1.0]:
                for sign in [-1,1]:
                    direct.append((f'mix{k}:{sign*frac:.2f}',up(gain)+sign*frac*up(uni[k]+uni[k+1])))
        direct.extend([('arm_q2/q3',uni[1]+uni[2]),('v2v3',uni[9]+uni[10]),('P_highest',np.linalg.eigh(P)[1][:,-1]),('P_lowest',np.linalg.eigh(P)[1][:,0])])
        for i in rowsref:
            xc=cent.copy();xc[0]=refs[i,0]
            for name,d in [('centre',uni[0])]+direct:
                values=[0.] if name=='centre' else [-.99999999,-.5,.5,.99999999]
                for fraction in values:
                    x=xc+D0*(fraction*R*up(d));y,co=native(x,refs[i])
                    z=(x-xc)/D0;zy=(y-xc)/D0;e=zy-As@z
                    inp=z@P@z/R**2;out=zy@P@zy/R**2;cost=e@W@e/((1-gamma**2)*R**2)
                    all_rows.append(dict(candidate=key,reference=i,direction=name,radius_fraction=fraction,input_quadratic_ratio=inp,
                          image_quadratic_ratio=out,schur_cost_ratio=cost,residual_Pnorm=np.sqrt(e@P@e),newton_iterations=co[-1]))
                    xx.append(x);yy.append(y);metadata.append((i,fraction))
    np.savez_compressed(N/'design_parameters.npz',D=D0,A=A,Aref=np.array([jac[i] for i in rowsref]),reference_rows=rowsref,
        center=cent,refs=refs,drift=np.array(drifts),**mats)
    np.savez_compressed(N/'native_probe_states.npz',x=np.array(xx),y=np.array(yy),labels=np.array(metadata))
    csvout(N/'native_probes.csv',all_rows)
    dump(N/'native_probe_receipt.json',dict(source_map_sha256=sha(C/'interval_transition/static_map.py'),
         source_path_sha256=sha(C/'equilibrium_search/bench_path.npz'),model=sm.sha(sm.xml),source_state=eq['state_vector_sha256'],
         num_reference_centers=rowsref,calls_static=sm.coef_calls,probes=len(all_rows),rows=list(shapes),raw_matrix_units='q8 v8 warmstart8',
         spectral_radius=[float(max(abs(np.linalg.eigvals(jac[i])))) for i in rowsref],
         max_reference_difference=[float(np.max(abs((jac[i]-A)*D0[None,:]/D0[:,None]))) for i in rowsref],
         max_warmstart_column_euclidean=[float(np.linalg.norm((jac[i]*D0[None,:]/D0[:,None])[:,16:],2)) for i in rowsref],
         max_center_drift=[float(np.max(abs(x/D0))) for x in drifts],integrations=0,control_dispatches=0))
if __name__=='__main__': main()
