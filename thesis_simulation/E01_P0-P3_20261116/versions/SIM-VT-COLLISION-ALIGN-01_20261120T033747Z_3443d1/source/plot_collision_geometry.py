"""Two deterministic diagnostic figures from exported wrist geometry (no MuJoCo/FCL calls)."""
import argparse
import csv
from datetime import datetime,timezone
import hashlib
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.collections import LineCollection
from mpl_toolkits.mplot3d.art3d import Line3DCollection

STAMP=datetime(2000,1,1,tzinfo=timezone.utc)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def in_version(path,root):
    try:return path.resolve().relative_to(root.resolve()).as_posix()
    except ValueError:return str(path.resolve())
def item(path,root):return dict(path=in_version(path,root),bytes=path.stat().st_size,sha256=sha(path))
def outline(ax,tris, color, alpha, width, dim=3):
    v=tris.reshape(-1,3,dim)
    edges=v[:,[0,1,2,0],:]
    klass=Line3DCollection if dim==3 else LineCollection
    a=klass(edges,colors=color,alpha=alpha,lw=width,rasterized=True)
    ax.add_collection(a)
def limits3d(ax,v):
    lo,hi=v.reshape((-1,3)).min(axis=0),v.reshape((-1,3)).max(axis=0)
    margin=.05*(hi-lo)
    ax.set(xlim=(lo[0]-margin[0],hi[0]+margin[0]),ylim=(lo[1]-margin[1],hi[1]+margin[1]),zlim=(lo[2]-margin[2],hi[2]+margin[2]))
    ax.set_box_aspect(hi-lo)
    ax.set(xlabel='Link6 x (mm)',ylabel='y (mm)',zlabel='z (mm)')
    ax.view_init(elev=19,azim=-137)

def main(a):
    z=np.load(a.arrays,allow_pickle=False)
    q=json.loads(a.receipt.read_bytes())
    expected=next(h['sha256'] for h in q['outputs'] if h['path']=='compiled_mesh_arrays.npz')
    if sha(a.arrays)!=expected:raise ValueError('PLOT_NUMERAL_SOURCE_SHA_MISMATCH')
    raw=z['raw_measured_triangles_link6']*1.e3;nom=z['raw_nominal_triangles_link6']*1.e3
    changed=z['raw_measured_face_changed'];dt=z['measured_vs_nominal_ordinal_vertex_delta_m']*1.e3
    coupled=z['compiled_mesh_vert_link6'][z['compiled_mesh_face']]*1.e3
    hull=z['hull_vert_link6'][z['hull_face_compact']]*1.e3
    data=[]
    for i in range(len(changed)):
        data.append((i,bool(changed[i]),*nom[i].mean(axis=0),*raw[i].mean(axis=0),float(dt[i].max())))
    figures=a.output/'figures'
    (figures/'numerical_sources').mkdir(parents=True,exist_ok=True)
    points=figures/'numerical_sources/STATE-ALIGN-01_camera_face_deltas.csv'
    with points.open('x',encoding='utf-8',newline='') as f:
        w=csv.writer(f);w.writerow(('ordinal_face','changed','nom_x_mm','nom_y_mm','nom_z_mm','meas_x_mm','meas_y_mm','meas_z_mm','max_ordinal_vertex_shift_mm'));w.writerows(data)
    plt.rcParams.update({'font.size':10,'axes.titlesize':11,'pdf.fonttype':42,'savefig.dpi':180,
                          'axes.spines.top':False,'axes.spines.right':False})
    cbare='#6a7981';cold='#c03b28';new='#11698a'
    fig=plt.figure(figsize=(11.1,5.1),constrained_layout=True)
    fig.suptitle('Measured camera mounting changes only the registered component')
    for col,tris,colr,name in ((1,nom,cold,'Nominal CAD'),(2,raw,new,'Measured-camera derivative')):
        ax=fig.add_subplot(1,2,col,projection='3d')
        outline(ax,tris[~changed],cbare,.18,.2);outline(ax,tris[changed],colr,.54,.32)
        limits3d(ax,np.stack((nom,raw)));ax.set_title(name+' • 3,804 changed faces highlighted')
        if col==1:ax.set_zlabel('')
    outputs1=save(fig,figures,'STATE-ALIGN-01_measured_camera_mesh_delta');plt.close(fig)
    fig,axes=plt.subplots(1,3,figsize=(12.5,4.5),constrained_layout=True)
    fig.suptitle('Compiled wrist face mesh versus native MuJoCo collision graph surface')
    choices=((0,2),(1,2),(0,1));names='xyz'
    for ax,(i,j) in zip(axes,choices):
        outline(ax,coupled[:,:,[i,j]],cbare,.22,.19,2)
        outline(ax,hull[:,:,[i,j]],new,.53,.43,2)
        vv=np.concatenate((coupled.reshape(-1,3),hull.reshape(-1,3)))[:,[i,j]]
        lo,hi=vv.min(axis=0),vv.max(axis=0);marg=.06*(hi-lo)
        ax.set(xlim=(lo[0]-marg[0],hi[0]+marg[0]),ylim=(lo[1]-marg[1],hi[1]+marg[1]),
               xlabel='Link6 '+names[i]+' (mm)',ylabel=names[j]+' (mm)')
        ax.set_aspect('equal');ax.grid(True,color='#e4e9ec',linewidth=.45);ax.set_axisbelow(True)
    from matplotlib.lines import Line2D
    fig.legend(handles=[Line2D([0],[0],color=cbare,label='Surface: 17,564 faces'),
                            Line2D([0],[0],color=new,label='Graph: 786 faces')],loc='lower center',fontsize=9,
                   frameon=False,bbox_to_anchor=(.5,-.045),ncol=2)
    outputs2=save(fig,figures,'STATE-ALIGN-01_compiled_surface_and_hull');plt.close(fig)
    gen=dict(item(Path(__file__),a.root),path='source/plot_collision_geometry.py')
    ref_inputs=[item(a.arrays,a.root),item(a.receipt,a.root)]
    info=[dict(id='STATE-ALIGN-01_measured_camera_mesh_delta',inputs=ref_inputs,outputs=[item(p,a.output) for p in outputs1],
               numerical_sources=[item(points,a.output)],generator=gen,scope='archived assets; no hardware remeasurement'),
          dict(id='STATE-ALIGN-01_compiled_surface_and_hull',inputs=ref_inputs,outputs=[item(p,a.output) for p in outputs2],
               numerical_sources=[item(a.arrays,a.root)],generator=gen,scope='actual compiled geometry; no FCL result')]
    p=a.output/'audit/compiled_mesh_figures.json';p.parent.mkdir(parents=True,exist_ok=True)
    with p.open('x',encoding='utf-8') as f:f.write(json.dumps(info,ensure_ascii=False,indent=2)+'\n')

def save(fig,root,stem):
    out=[]
    for ext in ('png','pdf'):
        folder=root/('thesis_'+ext);folder.mkdir(parents=True,exist_ok=True)
        p=folder/(stem+'.'+ext)
        metadata={'CreationDate':STAMP,'ModDate':STAMP} if ext=='pdf' else {'Software':'Matplotlib reproducible geometry audit'}
        with p.open('xb') as f:fig.savefig(f,format=ext,metadata=metadata,bbox_inches='tight',pad_inches=.16)
        out.append(p)
    return out
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('root','arrays','receipt','output'):p.add_argument('--'+key,type=Path,required=True)
    main(p.parse_args())
