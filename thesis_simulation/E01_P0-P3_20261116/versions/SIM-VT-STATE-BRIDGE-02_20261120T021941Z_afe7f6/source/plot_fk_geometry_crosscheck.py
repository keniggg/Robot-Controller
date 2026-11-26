"""Build the thesis figure from the sealed static FK CSV + wrist source audit."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def ref(p, root):
    try: path=str(p.relative_to(root))
    except ValueError: path=str(p)
    return dict(path=path,sha256=hashlib.sha256(p.read_bytes()).hexdigest(),bytes=p.stat().st_size)


def main(a):
    rr=list(csv.DictReader(a.csv.open(newline='',encoding='utf-8')))
    q=json.loads(a.json.read_bytes())
    if q['status']!='BLOCKED' or len(rr)!=10:
        raise ValueError('expected complete measured static comparison and explicit wrist gate')
    w=q['compiled_state_readback']['Grasp_base']
    if w['exact_same_mesh_source'] or len([x for x in rr if x['same_mesh_bytes']=='False'])!=1:
        raise ValueError('verify distinct wrist asset before visualization')
    fig,ax=plt.subplots(1,3,figsize=(12.5,4.4),gridspec_kw={'width_ratios':[1,1,1.25]})
    labels=[r['link'].replace('base_link','Base').replace('Grasp_base','Wrist') for r in rr]
    colors=['#4477aa' if r['same_mesh_bytes']=='True' else '#ca641b' for r in rr]
    for sub,key,title in zip(ax[:2],['link_origin_delta_um','link_rotation_delta_urad'],
                        ['Link origin difference (µm)','Link angle difference (µrad)']):
        sub.barh(labels,[float(r[key]) for r in rr],color=colors)
        sub.invert_yaxis()
        sub.set_xlabel(title)
        sub.grid(axis='x',alpha=.2)
        sub.set_axisbelow(True)
    lim=[v*1e3 for v in w['local_axis_minimum_differences_m']]
    v=w['max_same_record_local_vertex_displacement_m']*1e3
    labels=['x minimum shift','y minimum shift','z minimum shift','Max paired vertex shift']
    ax[2].barh(labels,[*lim,v],color='#ca641b')
    ax[2].invert_yaxis()
    ax[2].set_xlabel('Wrist mesh source difference (mm)')
    ax[2].grid(axis='x',alpha=.2)
    ax[2].set_axisbelow(True)
    ax[2].text(.01,.03,f"{w['triangles_with_changed_local_vertex_coordinates']:,} changed triangles",
               transform=ax[2].transAxes,va='bottom',fontsize=9,color='#65300c')
    fig.suptitle('Same archived joint state, different wrist collision geometry',fontsize=14,weight='bold')
    fig.text(.013,.028,'Source: SETTLE-03, step 128. Blue: identical STL source. Orange: different wrist source. No equivalence threshold or FCL result.',fontsize=9)
    fig.tight_layout(rect=[.008,.07,.992,.94],w_pad=1.15)
    outputs=[]
    stem='STATE-BRIDGE-02_frozen_fk_geometry'
    for ext in ('png','pdf'):
        p=a.output/f'figures/thesis_{ext}'/f'{stem}.{ext}'
        p.parent.mkdir(parents=True,exist_ok=True)
        meta={'Creator':'STATE-BRIDGE-02 offline plot'}
        if ext=='pdf':meta.update(CreationDate=None,ModDate=None)
        fig.savefig(p,dpi=180,metadata=meta)
        outputs.append(ref(p,a.output))
    plt.close(fig)
    r=dict(id=stem,title='Same archived measured joint positions, wrist collision geometry differs',
           source_group_id=q['source_run_id'],scope='actual zero-step MuJoCo / MoveIt FK plus source mesh audit',
           numerical_sources=[ref(a.csv,a.root),ref(a.json,a.root)],outputs=outputs,
           generator=ref(Path(__file__).resolve(),a.output),
           no_new_physics=True, fcl_result=False)
    r['generator']['path']='source/plot_fk_geometry_crosscheck.py'
    d=a.output/'audit'
    d.mkdir(exist_ok=True)
    (d/'fk_geometry_figure.json').write_text(json.dumps(r,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')


if __name__=='__main__':
    c=argparse.ArgumentParser(description=__doc__)
    for k in ('root','csv','json','output'):
        c.add_argument('--'+k,type=Path,required=True)
    main(c.parse_args())
