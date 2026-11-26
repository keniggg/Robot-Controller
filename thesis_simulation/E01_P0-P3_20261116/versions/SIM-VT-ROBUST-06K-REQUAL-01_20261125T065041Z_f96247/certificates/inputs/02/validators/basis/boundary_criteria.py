"""Outward finite-interval predicate on the exact archived binary graph."""
import numpy as np
def up(x):return np.nextafter(x,np.inf)
def down(x):return np.nextafter(x,-np.inf)
class Bounds:
    def __init__(self,x,box,p):
        # Each successor enclosure is ordered (q_lo,q_hi,v_lo,v_hi).
        self.lo=np.concatenate([x[:,0:1,:8],box[...,0]],axis=1)
        self.hi=np.concatenate([x[:,0:1,:8],box[...,1]],axis=1)
        vlo=box[...,2];vhi=box[...,3]
        assert np.all(self.lo<=x[...,:8]) and np.all(x[...,:8]<=self.hi)
        assert np.all(vlo<=x[:,1:,8:16]) and np.all(x[:,1:,8:16]<=vhi)
        lo=np.minimum(vlo,down(down(self.lo[:,1:]-self.hi[:,:-1])*500))
        hi=np.maximum(vhi,up(up(self.hi[:,1:]-self.lo[:,:-1])*500))
        absolute=lambda a,b:np.maximum(abs(a),abs(b))
        self.speed=absolute(lo,hi)
        self.common=absolute(down(down(lo[...,6]+lo[...,7])*.5),up(up(hi[...,6]+hi[...,7])*.5))
        self.relative=absolute(down(lo[...,7]-hi[...,6]),up(hi[...,7]-lo[...,6]))
        self.differential=up(self.relative*.5)
        self.residual=absolute(down(self.lo[...,6]+self.lo[...,7]),up(self.hi[...,6]+self.hi[...,7]))
        self.quiet_arm=np.all(self.speed[...,:6]<=p['arm_speed_rad_s'],axis=-1)
        self.quiet_finger=np.all(self.speed[...,6:]<=p['finger_speed_m_s'],axis=-1)&(self.common<=p['common_speed_m_s'])&(self.relative<=p['relative_slider_speed_m_s'])&(self.differential<=p['differential_speed_m_s'])
        self.p=p
    def span(self,j,a,b):
        return up(self.hi[j,a:b+1].max(axis=0)-self.lo[j,a:b+1].min(axis=0))
    def dwell(self,j,off,arm):
        n=self.p['dwell_ns']//self.p['dt_ns'];mask=self.quiet_arm if arm else self.quiet_finger
        indices=np.arange(6) if arm else np.array([6,7]);limits=np.array(self.p['maximum_drift_by_axis'])[indices]
        for b in range(off+n,self.lo.shape[1]):
            a=b-n
            if mask[j,a:b].all() and np.all(self.span(j,a,b)[indices]<=limits):
                return b
        return None
    def hold(self,j,s,e):
        return bool((self.span(j,s,e)<=self.p['maximum_drift_by_axis']).all() and self.quiet_arm[j,s:e].all()
           and self.quiet_finger[j,s:e].all() and (self.residual[j,s:e+1]<=self.p['coupling_residual_m']).all())
