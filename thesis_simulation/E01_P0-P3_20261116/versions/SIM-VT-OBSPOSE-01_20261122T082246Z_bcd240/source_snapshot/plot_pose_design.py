"""Build pose/projection panels directly from the new static FK records and bound."""
import argparse, hashlib, json, os
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

D=Path(__file__).resolve().parents[1]
def load(p):
    return json.loads(p.read_bytes())
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def plot(out):
    localfile=D/'results/geometric_local.json'
    boundfile=D/'results/proposal_A_bound.json'
    L=load(localfile); P=load(boundfile)
    variant=next(x for x in L['variants'] if x['mode']=='sensor_plane_y')
    A=L['A']; B=variant['B']; O=np.array(P['target_world_m'])*1000
    records=[A,B]
    name='F01_local_wrist_pose'
    asset=dict(title='Local wrist pose design, frozen near-contact framing',units={'xyz':'mm','projection':'pixels'},
            sources={str(p.relative_to(D)):digest(p) for p in [localfile,boundfile]},
            A=A,B=B,match=variant['match'],target_world_mm=O.tolist(),
            proof_upper=P['conservative_upper_with_roundoff'],scope='Actual static FK; B is a rejected geometry example, no formal RGB or inferred scores.')
    for s in ['figures/thesis_png','figures/thesis_pdf','figures/numerical_sources']:
        (out/s).mkdir(parents=True,exist_ok=True)
    (out/'figures/numerical_sources'/f'{name}.json').write_text(json.dumps(asset,indent=2,allow_nan=False)+'\n')
    fig=plt.figure(figsize=(11,5.3))
    left=fig.add_subplot(121,projection='3d'); right=fig.add_subplot(122)
    colors=['#156275','#AA4F1C']
    names=['A | severe crop','B* | unmatched example']
    camera=np.array([np.array(record['camera_world_m'])*1000 for record in records])
    cloud=np.array([O,*camera])
    left.scatter(*O,c='#333333',marker='D',s=38,label='Carton centre')
    for record,c,tag in zip(records,colors,names):
        p=np.array(record['camera_world_m'])*1000
        r=np.array(record['rotation_world_from_optical_cv'])
        left.plot(*np.array([p,O]).T,c=c,ls=':',lw=1.25)
        left.scatter(*p,c=c,marker='o',s=43,label=tag)
        left.quiver(*p,*(r[:,2]*26),color=c,arrow_length_ratio=.25)
        poly=np.array(record['full_projection_polygon_px']);poly=np.vstack([poly,poly[0]])
        right.plot(*poly.T,c=c,lw=2.,label=f"{tag} ({record['fov_ratio']:.1%})")
    ranges=np.ptp(cloud,axis=0)
    center=(cloud.min(axis=0)+cloud.max(axis=0))/2
    for j,op in enumerate([left.set_xlim,left.set_ylim,left.set_zlim]):
        radius=max(ranges)*.60; op(center[j]-radius,center[j]+radius)
    left.set_box_aspect((1,1,1));left.view_init(22,-55)
    left.set(title='Wrist optical centres and viewing axes',xlabel='World X (mm)',ylabel='World Y (mm)',zlabel='World Z (mm)')
    left.legend(fontsize=8,loc='upper left');left.tick_params(labelsize=8)
    right.add_patch(Rectangle((-.5,-.5),653,489,fill=True,facecolor='#f0f3f3',edgecolor='0.3',label='Recorded image limits',zorder=0))
    right.axhline(488.5,c='#555555',ls='--',lw=.9)
    right.set(xlim=(-15,665),ylim=(max(795,A['box_uvuv'][3]+15),-18),aspect='equal',xlabel='u (px)',ylabel='v (px)',title='Complete box and printed-face projection')
    right.legend(fontsize=8,loc='upper left')
    fig.suptitle('How much viewing geometry changes to recover the bottom edge',fontsize=14,fontweight='semibold')
    fig.text(.05,.070,f"B* retains camera attitude and axial depth. Range changes by {variant['match']['range_delta_mm']:.1f} mm; target-relative view changes by {variant['match']['target_view_deg']:.1f} degrees.",fontsize=9)
    fig.text(.05,.030,'Simulation-derived | controlled observation-pose comparison design | frozen YOLO | same carton instance | no-contact experiment design',fontsize=8,color='0.3')
    fig.subplots_adjust(left=.05,right=.97,bottom=.18,top=.84,wspace=.09)
    fig.savefig(out/'figures/thesis_png'/f'{name}.png',dpi=175)
    fig.savefig(out/'figures/thesis_pdf'/f'{name}.pdf',metadata={'CreationDate':None,'ModDate':None})
    plt.close(fig)
if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--out',type=Path,default=D)
    plot(parser.parse_args().out)
