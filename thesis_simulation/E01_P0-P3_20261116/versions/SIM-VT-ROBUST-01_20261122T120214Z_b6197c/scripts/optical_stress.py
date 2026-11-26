"""Independently project the same 12 carton appearance vertices at observed arm-error offsets; no images."""
import csv
import numpy as np
from scene import D,setup,get,sha,dump,jsonread,csvwrite

def main():
    m,d,pr,_=setup()
    shortlist=jsonread(D/'candidate_poses/shortlist.json')
    sets=np.load(D/'error_sets/sets.npz',allow_pickle=False)
    groups=[('nominal',np.zeros((1,6)),[0]),('history',sets['e6'],sets['local_step']),('single',sets['single'],range(12)),('corners',sets['corners'],range(64))]
    poses={'original_A':shortlist['original_A'],'original_B':shortlist['original_B']}
    poses.update({r['name']:r for r in shortlist['candidates']})
    width,height=pr.k[-2:]
    summaries=[]
    for name,reg in poses.items():
        q=np.asarray(reg['q_rad'])
        o=get(m,d,pr,q);assert abs(o['fov_ratio']-reg['optics']['fov_ratio'])<1e-9
        data={}
        for kind,errors,ids in groups:
            tab=[]
            for off in errors:
                o=get(m,d,pr,q+off)
                box=o['projected_box_uvuv']
                bottom_only=box is not None and box[0]>=-.5 and box[1]>=-.5 and box[2]<=width-.5 and box[3]>height-.5
                fov=np.nan if o['fov_ratio'] is None else o['fov_ratio']
                tab.append((fov,float(bottom_only),o['full_area_px2'],np.linalg.norm(d.cam_xpos[pr.camera]-d.xpos[pr.body])))
            arr=np.asarray(tab,dtype=float);data[kind]=arr
            ids=np.array(ids)
            for sub,index in [(kind,np.arange(len(arr)))]+([('registered25',sets['sampled_steps']-1)] if kind=='history' else []):
                a=arr[index];indices=ids[index]
                enough=(a[:,0]>=.2)&(a[:,0]<=.24)&(a[:,1]==1) if name!='original_B' else a[:,0]>=.9
                summaries.append(dict(pose=name,group=sub,n=len(a),min_fov=float(np.nanmin(a[:,0])),max_fov=float(np.nanmax(a[:,0])),valid_projection=int(np.isfinite(a[:,0]).sum()),nonzero_projected_area=int((a[:,0]>0).sum()),bottom_only=int(a[:,1].sum()),in_nominal_task_band=int(enough.sum()),min_id=int(indices[np.nanargmin(a[:,0])]),max_id=int(indices[np.nanargmax(a[:,0])]),min_range_m=float(np.min(a[:,3])),max_range_m=float(np.max(a[:,3]))))
        np.savez_compressed(D/('geometry/optical_stress_'+name+'.npz'),**data)
    csvwrite(D/'geometry/optical_stress_summary.csv',list(summaries[0]),[list(row.values()) for row in summaries])
    dump(D/'geometry/optical_stress_contract.json',dict(quantities=['projected_area_in_frame_over_full_area','bottom_only','full_projected_area_px2','range_m'],target='fixed at archived settled source',fingers_m=[-.025,.025],projection='sealed analytic box plus printed face, same intrinsics and extrinsics; no occlusion, inference or exposure measurement',sets_source=sha(D/'error_sets/sets.npz'),shortlist_source=sha(D/'candidate_poses/shortlist.json'),selection='post-search corroboration; all shortlisted poses and unchanged B reported',A_nominal_band=[.20,.24],B_nominal_lower=.90))
if __name__=='__main__':main()
