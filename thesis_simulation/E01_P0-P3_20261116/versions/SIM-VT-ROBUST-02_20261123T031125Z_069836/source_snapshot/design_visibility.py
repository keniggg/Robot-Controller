"""Test original geometric observation contract at both waypoints, independently for every archived error."""
from design_core import *
def main():
    q,phase,t,e,st,A,B=data();gm=Geometry(st);error=e['e6']
    reg=read(D/'candidate_paths/legs.json')['candidates'];area=gm.optical(A)['full_area_px2'];rows=[]
    arr=np.row_stack((np.zeros((1,6)),e['sampled'],e['corners'],error))
    groups=np.repeat(['nominal','pre_25','corners_64','synchronous_22835'],[1,25,64,len(error)])
    ids=np.r_[0,e['sampled_steps'],np.arange(64),e['local_step']].astype('i')
    for k in ('A','B'):
        w=np.array(reg[k]['waypoints_q8'][1][:6]); metrics=np.full((len(arr),4),np.nan);qualified=np.zeros(len(arr),'?')
        for i,err in enumerate(arr):
            a=w+err;o=gm.optical(a)
            if o is None:continue
            metrics[i]=[o['fov_ratio'],o['full_area_px2']/area,o['range_m'],o['in_frame_area_px2']]
            qualified[i]=bool(metrics[i,0]>=.5 and metrics[i,1]>=.4 and .08<=metrics[i,2]<=.22 and np.all(a>=gm.g.qlo)&np.all(a<=gm.g.qhi))
        p=D/'candidate_paths'/k/'waypoint_visibility.npz'
        np.savez_compressed(p,group=groups,index_within_original_collection=ids,delta_q_rad=arr,metrics=metrics,metric_columns=np.array(['fov_ratio','full_area_fraction_nominal_A','range_m','in_frame_area_px2']),meets_observation_condition=qualified)
        for grp in ['nominal','pre_25','corners_64','synchronous_22835']:
            m=groups==grp;sub=metrics[m]
            rows.append(dict(candidate=k,set_name=grp,physical_sources=1,n=int(m.sum()),passed=int(qualified[m].sum()),fov_min=np.nanmin(sub[:,0]),fov_max=np.nanmax(sub[:,0]),area_fraction_min=np.nanmin(sub[:,1]),area_fraction_max=np.nanmax(sub[:,1]),range_min_m=np.nanmin(sub[:,2]),range_max_m=np.nanmax(sub[:,2]),visible_area_min_px2=np.nanmin(sub[:,3]),visible_area_max_px2=np.nanmax(sub[:,3]),input_arrays=str(p.relative_to(D)),sha256=sha(p)))
    csv_write(D/'results/design_observation_samples.csv',rows)
    assert np.array_equal(gm.ctrl_at_init,gm.g.d.ctrl) and gm.g.d.time==0
if __name__=='__main__':main()