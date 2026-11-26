"""Post-seal per-exposure geometry and 3x3 matched checks. Uses actual same-run inputs only."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import geometric_pair as g
import numpy as np

def verified(root,rel,expected):
    p=(root/rel).resolve()
    if root.resolve() not in p.parents:raise ValueError("escaped source root")
    if hashlib.sha256(p.read_bytes()).hexdigest()!=expected:raise ValueError("input hash mismatch: "+str(rel))
    return p
def checked_qpos(frame):
    if "qpos" in frame:
        q=np.asarray(frame["qpos"],float)
    elif "capture_state_path" in frame:
        p=verified(g.ROOT/"raw/vision",frame["capture_state_path"],frame["capture_state_sha256"])
        state=np.load(p,allow_pickle=False)
        spec=g.mj.mjtState.mjSTATE_INTEGRATION
        assert state.shape==(g.mj.mj_stateSize(g.m,spec),)
        sf=g.mj.MjData(g.m);g.mj.mj_setState(g.m,sf,state,spec)
        assert abs(sf.time-float(frame["source_time_s"]))<1e-9
        q=sf.qpos.copy()
    else:
        raise ValueError("missing actual synchronized FK joint/free-body state")
    assert q.shape==(g.m.nq,) and np.isfinite(q).all()
    return q
def geometry(frame,truth):
    q=checked_qpos(frame)
    g.d.qpos[:]=q;g.mj.mj_forward(g.m,g.d)
    p=g.d.cam_xpos[g.camera].copy();r=g.d.cam_xmat[g.camera].reshape(3,3)@g.glcv
    pose=frame["camera_pose"];xyz=np.array(pose["position_m"])
    R=np.array(pose.get("R_world_from_optical",pose.get("rotation_to_base_optical")))
    if max(abs(p-xyz))>1e-7 or np.max(abs(R-r))>1e-6:raise ValueError("same-exposure FK/camera readback mismatch")
    t=g.d.xpos[g.pr.body].copy();rt=g.d.xmat[g.pr.body].reshape(3,3).copy()
    raw=g.pr.sample(g.d)
    K=frame["camera_intrinsics"];k=[K[key] for key in ("fx","fy","cx","cy","width","height")]
    if not np.allclose(k,g.pr.k,atol=1e-4,rtol=0):raise ValueError("exposure intrinsics differ")
    verts=np.vstack((g.pr.box@g.d.geom_xmat[g.pr.geom].reshape(3,3).T+g.d.geom_xpos[g.pr.geom],g.pr.skin@rt.T+t))
    cam=(verts-p)@r
    if min(cam[:,2])<=K["near_m"] or max(cam[:,2])>=K["far_m"]:raise ValueError("near/far clipping")
    uv=cam[:,:2]/cam[:,2:]*k[:2]+k[2:4];poly=g.outline(uv.tolist());full=g.area(poly);inside=g.area(g.crop(poly,*k[4:]))
    c=(t-p)@r
    visible=np.load(verified(g.ROOT/"supervision",truth["visible_mask_path"],truth["visible_mask_sha256"]),allow_pickle=False).astype(bool)
    if visible.shape!=(k[5],k[4]):raise ValueError("wrong supervision dimensions")
    if frame["source_step"]!=truth["source_step"]:raise ValueError("truth source time not bound to exposure")
    bb=[np.min(uv[:,0]),np.min(uv[:,1]),np.max(uv[:,0]),np.max(uv[:,1])]
    o=dict(frame_id=frame["frame_id"],pose=frame["pose"],source_step=frame["source_step"],source_time_s=frame["source_time_s"],camera_world_m=p.tolist(),
       rotation_world_from_optical_cv=r.tolist(),target_world_xyz_m=t.tolist(),target_world_rotation=rt.tolist(),
       target_frame_unit_to_camera=((p-t)@rt/np.linalg.norm(p-t)).tolist(),target_optical_xyz_m=c.tolist(),target_center_uv_px=(c[:2]/c[2]*k[:2]+k[2:4]).tolist(),
       full_projection_polygon_px=poly,box_uvuv=bb,width_px=bb[2]-bb[0],height_px=bb[3]-bb[1],range_m=float(np.linalg.norm(c)),
       axial_m=float(c[2]),full_area_px2=full,in_frame_area_px2=inside,fov_ratio=inside/full,
       original_projector_fov_ratio=raw["fov_ratio"],visible_pixels=int(visible.sum()),intrinsics=K)
    assert abs(o["fov_ratio"]-raw["fov_ratio"])<1e-5
    return o,visible
def main():
    a=argparse.ArgumentParser();a.add_argument("formal_manifest");a.add_argument("truth_manifest");a.add_argument("prediction_seal")
    v=a.parse_args();raw=g.ROOT/ "raw/vision";ss=g.ROOT/"supervision"
    seal=json.loads(Path(v.prediction_seal).read_text());batchpath=Path(v.formal_manifest);batch=json.loads(batchpath.read_text());truth=json.loads(Path(v.truth_manifest).read_text())
    assert hashlib.sha256(batchpath.read_bytes()).hexdigest()==seal["inputs_sha256"]
    assert truth["run_id"]==batch["run_id"]==seal["source_group"] and batch["run_id"].startswith(g.ROOT.name)
    assert len(batch["frames"])==len(truth["frames"])==6
    lookup={x["frame_id"]:x for x in truth["frames"]}
    observations=[];visuals=[]
    for frame in batch["frames"]:
        o,visible=geometry(frame,lookup[frame["frame_id"]]);observations.append(o);visuals.append((frame,visible))
    groups=[[x for x in observations if x["pose"]==label] for label in ("A","B")]
    assert all(len(x)==3 for x in groups)
    pairs=[]
    for ga in groups[0]:
        for gb in groups[1]:
            # Angles between object-frame view directions account for any passive target motion.
            c=g.match(ga,gb); c["target_view_deg"]=g.ang(np.array(ga["target_frame_unit_to_camera"]),np.array(gb["target_frame_unit_to_camera"]))
            c["checks"]["target_view"]=c["target_view_deg"]<=1.;c["geometric_pass"]=all(c["checks"].values())
            pairs.append(dict(A_frame=ga["frame_id"],B_frame=gb["frame_id"],**c))
    g.dump(g.ROOT/"results/geometric_actual_exposures.json",observations)
    g.dump(g.ROOT/"results/geometric_actual_pairs.json",pairs)
    print(f'{sum(x["geometric_pass"] for x in pairs)} / {len(pairs)} actual matched geometry pairs')
    # The first exposure at each pose was selected by time only, before detector/GT comparison.
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from PIL import Image
    fig,axes=plt.subplots(2,2,figsize=(9,6))
    selected=[0,3]
    for idx,row in enumerate(selected):
        f,vis=visuals[row];o=observations[row];poly=np.array(o["full_projection_polygon_px"])
        rgb=np.asarray(Image.open(verified(raw,f["rgb_path"],f["rgb_sha256"])))
        dep=np.load(verified(raw,f["depth_path"],f["depth_sha256"]),allow_pickle=False)
        assert dep.shape==vis.shape
        for ax,img,title in zip(axes[idx],[rgb,dep],["wrist RGB / offline visible boundary","wrist depth (m)"]):
            ax.imshow(img,**({"cmap":"viridis","vmin":.05,"vmax":.7} if img.ndim==2 else {}));ax.plot(*np.vstack((poly,poly[:1])).T,color="#ffb000",lw=1)
            if vis.any() and img.ndim==3:ax.contour(vis.astype(float),levels=[.5],colors=["white"],linewidths=.8)
            ax.axhline(dep.shape[0]-.5,c="#8793a3",lw=1,ls="--");ax.set_xlim(0,dep.shape[1]);ax.set_ylim(max(dep.shape[0]+8,poly[:,1].max()+4),0)
            ax.set_title(f'{f["pose"]} / f{f["frame_id"]}  ·  {title}',fontsize=9);ax.set_xticks([]);ax.set_yticks([])
    fig.legend(handles=[Line2D([],[],color="#ffb000",label="full projected outline"),Line2D([],[],color="#7c8996",label="frame edge (dashed)",ls="--")],loc="lower center",ncol=2,frameon=False)
    fig.suptitle("Actual no-contact exposure and complete carton projection")
    fig.subplots_adjust(top=.89,bottom=.10,wspace=.06,hspace=.2)
    for ext,sub in [("png","thesis_png"),("pdf","thesis_pdf")]:fig.savefig(g.ROOT/"figures"/sub/("G02_actual_rgbd_projection."+ext),dpi=180,bbox_inches="tight")
    g.dump(g.ROOT/"figures/numerical_sources/G02_actual_rgbd_projection.json",dict(source_group=batch["run_id"],frames=[observations[i] for i in selected],formal_manifest_sha256=seal["inputs_sha256"]))
if __name__=="__main__":main()
