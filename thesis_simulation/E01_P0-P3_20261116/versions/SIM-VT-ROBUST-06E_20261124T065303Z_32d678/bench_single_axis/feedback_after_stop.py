"""Expose six-arm, two-slider feedback through the normal stop and largest-extra-J1 stop."""
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'controller_integration'))
from source06e import *
def main():
    _,_,x,_,_=graph()
    j_worst=np.unravel_index(abs(x[:,:,0]-x[:,:1,0]).argmax(),x.shape[:2])[0]
    data=[];summary=[]
    for name,j in [('normal_stop',246),('largest_J1_extra_motion',int(j_worst))]:
        for off in (0,1):
            y=x[j,off:];dt=.002
            for n,yj in enumerate(y):
                data.append(dict(case=name,last_reference_row=j,inflight_native_offset=off,elapsed_after_freeze_s=n*dt,
                   q6_rad=json.dumps(yj[:6].tolist()),qL_m=yj[6],qR_m=yj[7],v6_rad_s=json.dumps(yj[8:14].tolist()),
                   vL_m_s=yj[14],vR_m_s=yj[15],v_common_m_s=(yj[14]+yj[15])*.5,v_diff_m_s=(yj[15]-yj[14])*.5))
            # Independent axes can change direction; report peaks and direct trace for all eight.
            v=y[:,8:16]
            summary.append(dict(case=name,last_reference_row=j,inflight_native_offset=off,
                source_clock='2 ms per recorded mathematical edge',edges=len(v)-1,
                max_arm_speed_at_freeze_rad_s=float(np.max(np.abs(v[0,:6]))),
                max_arm_speed_in_first_0p2s_rad_s=float(np.max(np.abs(v[:101,:6]))),
                max_arm_speed_at_0p2s_rad_s=float(np.max(np.abs(v[100,:6]))),
                max_arm_speed_at_0p402s_rad_s=float(np.max(np.abs(v[201,:6]))),
                max_arm_speed_at_final_rad_s=float(np.max(np.abs(v[-1,:6]))),
                max_finger_speed_at_freeze_m_s=float(np.max(np.abs(v[0,6:8]))),
                max_finger_speed_at_0p402s_m_s=float(np.max(np.abs(v[201,6:8]))),
                max_finger_speed_at_final_m_s=float(np.max(np.abs(v[-1,6:8]))),
                arm_speed_monotone_nonincreasing_all_axes=bool((np.diff(abs(v[:,:6]),axis=0)<=0).all()),
                measured_native_integration_steps=0))
    csvtable('bench_single_axis/normal_and_stress_stop_feedback.csv',data);csvtable('bench_single_axis/post_freeze_velocities.csv',summary)
    print(summary[0])
if __name__=='__main__':main()
