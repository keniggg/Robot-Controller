"""Offline one-axis geometric screen for idealized stops. Measured poses take precedence."""
import itertools
import json
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation
import analyze as a

threshold=20.
unit=np.radians(360./4096.)
physical_limits=json.loads((a.archive.parent.parent/'gen5_fixed_board_followthrough_chBsdaby/limits.json').read_bytes())
lo=np.maximum(a.fk.limits[:,0],physical_limits['joint_min_rad'])
hi=np.minimum(a.fk.limits[:,1],physical_limits['joint_max_rad'])
world=a.world.reshape(-1,3)
S=np.linalg.norm(world,axis=1)+sum(np.linalg.norm(o[:3,3]) for o,_,_ in a.fk.chain)+np.linalg.norm(a.X[:3,3])
co=np.array([[a.cam['fx'],0.,a.cam['cx']-threshold],[-a.cam['fx'],0.,a.cam['width']-1-a.cam['cx']-threshold],[0.,a.cam['fy'],a.cam['cy']-threshold],[0.,-a.cam['fy'],a.cam['height']-1-a.cam['cy']-threshold],[0,0,1.]])
norm=np.linalg.norm(co,axis=1)
def bound(cs,half):
    F=np.broadcast_to(np.eye(4),(len(cs),4,4)).copy()
    origins=np.zeros((len(cs),6,3));axes=origins.copy()
    for origin,i,axis in a.fk.chain:
        F=F@origin
        if i is not None:
            ax=F[:,:3,:3]@axis;axes[:,i]=ax;origins[:,i]=F[:,:3,3]
            F[:,:3,:3]=F[:,:3,:3]@Rotation.from_rotvec(cs[:,i,None]*axis).as_dcm()
    C=F@a.X
    P=(world-C[:,None,:3,3])@C[:,:3,:3]
    # For any vector v in camera coordinates, each second derivative of
    # v dot C(q)^-1 P is bounded by |v| times S(P). The inverse FK is
    # a sum of rotated constants; each joint factor occurs once per term.
    G=co[None]@C[:,:3,:3].transpose(0,2,1)
    cross=np.cross(axes[:,:,None,:],world-origins[:,:,None,:])
    jac=np.einsum('sjpi,ski->skpj',cross,G)
    first=np.sum(np.abs(jac)*half[:,None,None,:],axis=-1)
    rem=.5*(np.sum(half,axis=1)**2)[:,None,None]*S[None,None]*norm[None,:,None]+1e-8
    projected=np.einsum('spi,ki->skp',P,co)
    lower=projected-first-rem
    maxz=P[:,:,2]+first[:,-1]+rem[:,-1];minz=lower[:,-1]
    # g/z is pixel clearance above threshold (when positive).
    g=lower[:,:4]
    pixel=threshold+np.minimum(g/maxz[:,None],g/minz[:,None]).min(axis=(1,2))
    cad_w=a.cad[None]@F[:,:3,:3].transpose(0,2,1)+F[:,None,:3,3]
    clr=np.einsum('sanj,aj->san',cad_w[:,None]-a.br[None,:,None,:3,3],a.normals)
    clr-=np.einsum('cj,sj->sc',a.cad_r,half)[:,None,:]+1e-8
    return np.stack([pixel,1000*minz.min(axis=1),1000*clr.min(axis=(1,2))],axis=1)
def step_bounds(q,j,sgn):
    q=np.asarray(q)
    full_lo=q-np.radians(.4);full_hi=q+np.radians(.4)
    full_lo[j]=q[j]-np.radians(.5 if sgn>0 else 4.8)
    full_hi[j]=q[j]+np.radians(4.8 if sgn>0 else .5)
    if min((full_lo-lo).min(),(hi-full_hi).min()) <0:return None
    division=4
    half=(full_hi-full_lo)/2
    center=(full_hi+full_lo)/2
    cs=np.tile(center,(division,1))
    cs[:,j]=np.linspace(full_lo[j],full_hi[j],2*division+1)[1::2]
    half[j]/=division
    return np.min(bound(cs,np.tile(half,(division,1))),axis=0)
def lattice_goal(start,place):
    return np.rint((place-start)/unit).astype(int)
def move_sequence(q,goals):
    out=[];errors=[];seg=0
    for target in goals:
        start=q.copy();last=q.copy();words=lattice_goal(q,target);total=words*unit;progress=0
        for _ in range(150):
            remaining=np.rint((last+words*unit-q)/unit).astype(int)
            if max(abs(remaining))<=(12 if seg==1 else 1):break
            opts=[];bad=[]
            for j in np.flatnonzero(abs(remaining)>1):
                n=min(22,abs(remaining[j]))
                if abs(remaining[j])-n==1:n-=1
                inc=n*int(np.sign(remaining[j]));v=q.copy();v[j]+=inc*unit
                result=step_bounds(q,j,np.sign(inc))
                if result is None:bad.append({'joint':j+1,'reason':'response_box_outside_limits'});continue
                if np.min(result-[20.,120.,20.])<0:
                    bad.append(dict(joint=int(j+1),continuous_lower=result.tolist()));continue
                proj=np.clip(np.dot(v-start,total)/max(1e-15,total@total),0.,1.)
                # Adjust centerline order only among candidates passing the full box.
                err=np.degrees(v-start-proj*total); cost=err@err-.15*min(result[0]-20.,40.)
                opts.append((cost,j,inc,v,result))
            if not opts:return out,dict(segment=seg,at_q_deg=np.degrees(q).tolist(),remaining_words=remaining.tolist(),rejected=bad)
            cost,j,inc,q,result=min(opts,key=lambda x:x[0])
            out.append(dict(segment=seg,joint=int(j+1),nominal_wire_delta=int(inc),q_deg=np.degrees(q).tolist(),continuous_response_lower_px_mm_mm=result.tolist()))
        else:raise RuntimeError('waypoint iteration guard')
        seg+=1
    return out,None
def endpoint(E):
    J=np.array([0,1,3,5]);q=a.qb.copy()
    def state(v):
        p=q.copy();p[J]+=v;return p
    def con(v):
        p=state(v)
        C=a.batch_fk(np.array([p]))[0]@a.X
        P=(world-C[:3,3])@C[:3,:3]
        f=co.copy();f[:4,2]-=E-threshold
        proj=P@f.T
        return np.r_[(proj[:,:4]/20.).ravel(),(P[:,2]-.154)*10.]
    b=[(max(lo[i]-q[i],-.5),min(hi[i]-q[i],.5)) for i in J]
    fits=[minimize(lambda z:z@z,seed,method='SLSQP',bounds=b,constraints=[dict(type='ineq',fun=con)],options=dict(maxiter=75,ftol=1e-9)) for seed in [np.zeros(4),np.full(4,.03)]]
    good=[r for r in fits if r.success and con(r.x).min()>-1e-6]
    return None if not good else state(min(good,key=lambda r:r.fun).x)
def waypoint(end,e):
    ts=np.linspace(.1,.87,7)[:,None]
    def con(v):
        m=v[:6];q=np.vstack([a.qa+ts*(m-a.qa),m+ts*(end-m),m[None]])
        return ((a.values(q)-[v[6],143.,50.])/[1.,3.,3.]).ravel()
    b=[(max(lo[i],m-.31),min(hi[i],m+.31)) for i,m in enumerate(a.mid_old)]+[(0.,e)]
    fit=minimize(lambda v:-v[6]+140.*np.dot(v[:6]-a.mid_old,v[:6]-a.mid_old),np.r_[a.mid_old,38.],method='SLSQP',bounds=b,constraints=[dict(type='ineq',fun=con)],options=dict(maxiter=60,ftol=1e-7))
    return fit.x[:6]
if __name__=='__main__':
    reports={}
    for name,e in [('exact_raw',None),('robust60',60),('robust75',75),('robust85',85)]:
        goal=a.qb if e is None else endpoint(e)
        if goal is None:continue
        m=waypoint(goal,70.)
        rows,fail=move_sequence(a.q0,[a.qa,m,goal])
        reports[name]=dict(goal=a.describe(goal),delta_from_exact_deg=np.degrees(goal-a.qb).tolist(),mid_deg=np.degrees(m).tolist(),lower_px_mm_mm=np.min([r['continuous_response_lower_px_mm_mm'] for r in rows],axis=0).tolist() if rows else None,stops=len(rows),failure=fail,steps=rows)
        print(name,len(rows),reports[name]['lower_px_mm_mm'],fail,flush=True)
        a.save('one_axis_routes.json',reports)
        if not fail:break
