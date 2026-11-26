"""Planned unchanged six joint endpoints evaluated against the freshly settled carton state."""
import geometric_pair as g
import numpy as np
import json, hashlib
src=g.ROOT/"audit/init/independent_camera_settled/observed_start.json"
pair=g.ROOT/"plans/geometric_selected_pair.json"
j=json.loads(src.read_text()); y=json.loads(pair.read_text())
g.d.qpos[:]=j["qpos"];g.mj.mj_forward(g.m,g.d)
g.tar=g.d.xpos[g.pr.body].copy()
g.vertices=np.vstack((g.pr.box@g.d.geom_xmat[g.pr.geom].reshape(3,3).T+g.d.geom_xpos[g.pr.geom],g.pr.skin@g.d.xmat[g.pr.body].reshape(3,3).T+g.tar))
a,b=[g.physical(np.array(y[z]["q_rad"])) for z in ["A","B"]]
c=g.match(a,b)
o=dict(A=a,B=b,match=c,target_pos_m=g.tar.tolist(),settled_step=j["source_step"],settled_source_sha256=hashlib.sha256(src.read_bytes()).hexdigest(),frozen_pose_sha256=hashlib.sha256(pair.read_bytes()).hexdigest(),scope="planned frozen arm endpoints atop the independently settled target and actual finger configuration; zero new steps, not formal exposures")
g.dump(g.ROOT/"results/geometric_settled_readback.json",o)
print(a["fov_ratio"],b["fov_ratio"],c["range_delta_mm"],c["axial_delta_mm"],c["orientation_deg"],c["target_view_deg"],c["equivalent_linear_scale_ratio"],c["geometric_pass"],c["checks"])
