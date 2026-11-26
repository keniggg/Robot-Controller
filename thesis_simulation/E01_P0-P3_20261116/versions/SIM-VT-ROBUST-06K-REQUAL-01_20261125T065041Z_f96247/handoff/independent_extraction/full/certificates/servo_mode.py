"""Check actuator clipping, joint limits and controls using actual MJB and outer-domain extrema."""
import json,csv,numpy as np
from fractions import Fraction as Q
from pathlib import Path
from bind_terminal import O,PRIMARY,put,read,sha
def main():
    m=read(PRIMARY/'compiled_fields.json')
    z=np.load(O/'inputs/graph.npz',allow_pickle=False)
    b=z['box'];x=z['x'];ref=z['references']
    assert np.isfinite(b).all()
    lim=list(csv.DictReader((O/'operational_binding/terminal_limits.csv').open(encoding='utf-8-sig')))
    entries=[]
    # Global min/max across rows discards correlation, producing a conservative product box.
    for i,(j,s) in enumerate(zip(m['joints'],m['servos'])):
        qlo=min(float(lim[2*i]['lower']),float(b[:,:,i,0].min()),float(x[:,0,i].min()))
        qhi=max(float(lim[2*i]['upper']),float(b[:,:,i,1].max()),float(x[:,0,i].max()))
        vlo=min(float(lim[2*i+1]['lower']),float(b[:,:,i,2].min()),float(x[:,0,i+8].min()))
        vhi=max(float(lim[2*i+1]['upper']),float(b[:,:,i,3].max()),float(x[:,0,i+8].max()))
        c0,c1=map(Q,[ref[:,i].min(),ref[:,i].max()]);kp,kd=map(Q,[s['gain_parameters'][0],-s['bias_parameters'][2]])
        assert kp>0 and kd>=0 and j['range'][0]<qlo<=qhi<j['range'][1] and s['control_range'][0]<c0<=c1<s['control_range'][1]
        fl=kp*(c0-Q(qhi))-kd*Q(vhi);fh=kp*(c1-Q(qlo))-kd*Q(vlo)
        # Pessimistic upper bound for six rounded sum/product operations in any assembly order.
        total=kp*(max(abs(c0),abs(c1))+max(abs(Q(qlo)),abs(Q(qhi))))+kd*max(abs(Q(vlo)),abs(Q(vhi)))
        eps=Q(1,2**53);pad=6*eps/(1-6*eps)*total+Q(16,2**1074)
        lb,ub=fl-pad,fh+pad
        assert all(lb>q[0] and ub<q[1] for q in [s['force_range'],j['joint_actuator_force_range']])
        entries.append(dict(axis=j['name'],q_m_or_rad=[qlo,qhi],v_m_or_rad_per_s=[vlo,vhi],control=[float(c0),float(c1)],effort_lower=float(np.nextafter(float(lb),-np.inf)),effort_upper=float(np.nextafter(float(ub),np.inf)),force_limit=s['force_range'],rounding_allowance=float(pad)))
    put(O/'operational_binding/servo_mode.json',dict(status='PASS',model_fields_sha256=sha(PRIMARY/'compiled_fields.json'),finite_enclosure_sha256=sha(O/'inputs/graph.npz'),terminal_limits_sha256=sha(O/'operational_binding/terminal_limits.csv'),axes=entries))
if __name__=='__main__':main()
