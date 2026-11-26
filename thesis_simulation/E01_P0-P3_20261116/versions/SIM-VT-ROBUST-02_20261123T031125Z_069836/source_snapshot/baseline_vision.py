"""Exact nominal wrist and tool frames plus zero-motion joint-error sensitivity at fixed endpoints."""
import sys,os
import numpy as np
from xml.etree import ElementTree as ET
from baseline_io import D,R,RE,C,L,PATH,P,verified,rd,save,writecsv
def H(p,r):
    t=np.eye(4);t[:3,:3]=r;t[:3,3]=p
    return t
def main():
    verified()
    sys.path.insert(0,str(R/'scripts'))
    from scene import setup,get,mj
    m,d,pr,_=setup();short=rd(R/'candidate_poses/shortlist.json');geo=rd(R/'geometry/pose_geometry_inputs.json')
    urdf=ET.parse(RE/'models/research/observed_state_measured_camera_collision.urdf').getroot()
    tool_offset=np.zeros(3)
    for parent,child in [('Link6','Grasp_base'),('Grasp_base','tool0')]:
        j=next(j for j in urdf.findall('joint') if j.find('parent').get('link')==parent and j.find('child').get('link')==child)
        assert j.get('type')=='fixed' and np.all(np.fromstring(j.find('origin').get('rpy'),sep=' ')==0)
        tool_offset+=np.fromstring(j.find('origin').get('xyz'),sep=' ')
    K=np.array(geo['intrinsics_fxfycxcywh']);clip=np.array(geo['near_far_m']);cv=np.array(geo['T_cameraGL_opticalCV']);link=m.body('Link6').id
    q=np.load(PATH/'offline_reference.npz');E=np.load(R/'error_sets/sets.npz')
    offsets=[('nominal',np.zeros((1,6))),('history',E['e6']),('single',E['single']),('corners',E['corners'])]
    data={};summary=[]
    defs=['frustum_fraction','bottom_clip_only','full_area_px2','range_m','camera_translation_from_nominal_mm','camera_rotation_from_nominal_deg','axial_m','projected_width_px','projected_height_px','in_frame_area_px2','tool0_translation_from_nominal_mm']
    for role,name,reg in [('A','SMALL_CORRECTION',next(x for x in short['candidates'] if x['name']==L)),('B','original_B',short['original_B'])]:
        phase='hold_'+role;ii=np.flatnonzero(q['phase']==phase);q0=q['q8'][ii[0]];assert np.all(q['q8'][ii]==q0) and np.array_equal(q0,np.r_[reg['q_rad'],[-.025,.025]])
        o=get(m,d,pr,q0[:6]);v=reg['optics']
        wcam=H(d.cam_xpos[pr.camera],d.cam_xmat[pr.camera].reshape(3,3)@cv)
        wlink=H(d.xpos[link],d.xmat[link].reshape(3,3));wtool=wlink@H(tool_offset,np.eye(3))
        assert np.max(abs(wcam[:3,:3]-v['rotation_world_from_optical_cv']))<1e-10 and np.linalg.norm(wcam[:3,3]-v['camera_world_m'])<1e-10
        assert np.allclose(np.linalg.inv(wlink)@wcam,np.asarray(geo['T_Link6_cameraGL_verified'])@H([0,0,0],cv),rtol=0,atol=3e-15)
        assert d.time==0
        data[role]=dict(identity=name,q8=q0.tolist(),hold_ref_range=ii[[0,-1]].tolist(),Link6_T_tool0=H(tool_offset,np.eye(3)).tolist(),world_T_Link6=wlink.tolist(),world_T_tool0=wtool.tolist(),world_T_camera_optical_cv=wcam.tolist(),optics=v)
        archive=np.load(R/('geometry/optical_stress_'+name+'.npz'))
        groups={}
        for group,err in offsets:
            rows=np.empty((len(err),len(defs)))
            for i,e in enumerate(err):
                obs=get(m,d,pr,q0[:6]+e)
                ca=d.cam_xpos[pr.camera];rot=d.cam_xmat[pr.camera].reshape(3,3)@cv
                delta=rot.T@wcam[:3,:3];angle=np.degrees(np.arccos(np.clip((np.trace(delta)-1)/2,-1,1)))
                if np.all(e==0):angle=0.
                lo,top,hi,bottom=obs['projected_box_uvuv'];rg=d.xpos[pr.body]-ca
                tool=d.xpos[link]+d.xmat[link].reshape(3,3)@tool_offset
                rows[i]=[obs['fov_ratio'],lo>=-.5 and top>=-.5 and hi<=K[4]-.5 and bottom>K[5]-.5,obs['full_area_px2'],np.linalg.norm(rg),1000*np.linalg.norm(ca-wcam[:3,3]),angle,rg@rot[:,2],hi-lo,bottom-top,obs['in_frame_area_px2'],1000*np.linalg.norm(tool-wtool[:3,3])]
            assert np.allclose(rows[:,:4],archive[group],rtol=0,atol=1e-8)
            groups[group]=rows
        groups['registered25']=groups['history'][E['sampled_steps']-1]
        for group,rows in groups.items():
            if role=='A':select=(rows[:,0]>=.20)&(rows[:,0]<=.24)&(rows[:,1]==1)
            else:select=rows[:,0]>=.90
            rr=dict(role=role,pose=name,group=group,n=len(rows),visual_design_band_rows=int(select.sum()))
            for j,k in enumerate(defs):
                rr['min_'+k]=float(rows[:,j].min());rr['max_'+k]=float(rows[:,j].max())
            summary.append(rr)
        np.savez_compressed(D/('results/baseline_optical_'+role+'.npz'),fields=defs,**groups)
    assert d.time==0
    scene=rd(R/'models/scene_semantics.json')
    save(D/'configs/frozen_sources_fixed_AB.json',dict(poses=data,target_free_qpos=short['target_free_qpos'],frozen_model_sha256=short['source_model_sha256'],target_and_support=scene['scene_objects'],fingers_m=[-.025,.025],image_size=K[-2:].astype(int).tolist(),intrinsics=K[:4].tolist(),near_far_m=clip.tolist(),source_sha=geo['sources'],scope='frozen rigid optical and tool0 FK; no new exposure, renderer or detector; projection is a clipped ideal outline of carton and printed face ignoring occluders and depth validity'))
    writecsv(D/'results/baseline_optical_summary.csv',summary)
if __name__=='__main__':main()
