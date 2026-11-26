"""G01 pre-registered design views; G02 when and only when genuine exposures exist."""
import csv
import json
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d import Axes3D
from matplotlib.patches import Rectangle
ROOT=Path(__file__).resolve().parents[1]
def save(fig,name):
    fig.savefig(ROOT/"figures/thesis_png"/(name+".png"),dpi=200,bbox_inches="tight")
    fig.savefig(ROOT/"figures/thesis_pdf"/(name+".pdf"),bbox_inches="tight",metadata={"CreationDate":None})
    plt.close(fig)
def draw():
    src=ROOT/"plans/geometric_selected_pair.json"
    G=json.loads(src.read_text())
    t=np.array(json.loads((ROOT/"results/geometric_source_evidence.json").read_text())["nominal_carton_position_m"])*1000
    fig=plt.figure(figsize=(12,4.15));ax=fig.add_subplot(131,projection='3d'); axs=[fig.add_subplot(132),fig.add_subplot(133)]
    settled_path=ROOT/"results/geometric_settled_readback.json"
    settled=json.loads(settled_path.read_text())
    colors={"A":"#aa4824","B":"#14667a"};rows=[]
    ax.scatter(*t,s=45,c="#253749",marker="s",label="carton centre")
    for key,a in zip(["A","B"],axs):
        z=G[key];p=np.array(z["camera_world_m"])*1000;r=np.array(z["rotation_world_from_optical_cv"]);poly=np.array(z["full_projection_polygon_px"]);clr=colors[key]
        ax.scatter(*p,s=35,c=clr,label=key+" camera");ax.plot(*np.stack([p,t]).T,color=clr,linestyle="--",linewidth=.9)
        ray=p+r[:,2]*80
        ax.plot(*np.stack([p,ray]).T,color=clr,linewidth=2)
        for i,pt in enumerate(poly):
            rows.append(dict(pose=key,vertex=i,u_px=pt[0],v_px=pt[1],cam_x_m=p[0]/1000,cam_y_m=p[1]/1000,cam_z_m=p[2]/1000,target_x_m=t[0]/1000,target_y_m=t[1]/1000,target_z_m=t[2]/1000,fov_ratio=z["fov_ratio"],source="plans/geometric_selected_pair.json"))
        a.add_patch(Rectangle((-.5,-.5),653,489,facecolor="#eef2f5",edgecolor="#435667",lw=1))
        a.fill(*np.r_[poly,poly[:1]].T,color=clr,alpha=.65)
        after=settled[key];poly_after=np.array(after["full_projection_polygon_px"])
        a.plot(*np.vstack([poly_after,poly_after[:1]]).T,color="#20212b",ls="--",lw=1.35)
        for i,pt in enumerate(poly_after):
            target=1000*np.array(settled["target_pos_m"])
            rows.append(dict(pose=key,vertex=i,u_px=pt[0],v_px=pt[1],cam_x_m=p[0]/1000,cam_y_m=p[1]/1000,cam_z_m=p[2]/1000,target_x_m=target[0]/1000,target_y_m=target[1]/1000,target_z_m=target[2]/1000,fov_ratio=after["fov_ratio"],source="results/geometric_settled_readback.json"))
        a.axhline(488.5,ls="-",color="#4a5a61",lw=1)
        a.set(xlim=(155,320),ylim=(519,446),aspect="equal",xlabel="horizontal pixel",ylabel="vertical pixel",title=f'{key}   Nominal {z["fov_ratio"]:.1%} / settled {after["fov_ratio"]:.1%}')
        a.tick_params(labelsize=8)
    coords=np.vstack([t,np.array(G["A"]["camera_world_m"])*1000,np.array(G["B"]["camera_world_m"])*1000])
    center=coords.mean(0);half=np.max(np.ptp(coords,axis=0))*.65
    for f,c in zip([ax.set_xlim,ax.set_ylim,ax.set_zlim],center):f(c-half,c+half)
    ax.set(xlabel="world X (mm)",ylabel="world Y (mm)",zlabel="Z (mm)",title="Wrist poses and optical axes");ax.legend(loc="upper left",bbox_to_anchor=(.02,.93),fontsize=6.5,frameon=False);ax.view_init(24,-70)
    fig.suptitle("Frozen observation pair  |  effect of carton settling on the projection",size=15)
    fig.text(.5,.015,"Bottom-edge detail at the original sensor coordinates. Fill: nominal carton. Dashed outline: same wrist pose with settled carton. Simulation-derived geometry, zero trial exposures.",ha="center",fontsize=8)
    fig.subplots_adjust(left=.04,right=.98,bottom=.18,top=.82,wspace=.36);save(fig,"G01_design_poses_and_projection")
    with (ROOT/"figures/numerical_sources/G01_design_poses_and_projection.csv").open("w") as f:
        w=csv.DictWriter(f,list(rows[0]));w.writeheader();w.writerows(rows)
if __name__=="__main__":draw()
