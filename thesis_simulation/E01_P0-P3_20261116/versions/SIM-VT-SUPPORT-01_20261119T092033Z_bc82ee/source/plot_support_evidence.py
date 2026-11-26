#!/usr/bin/env python3
"""Plot measured FCL positions and narrowly scoped plane-translation diagnostics."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle


def read(path):
    return json.loads(path.read_text())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--release',type=Path,required=True)
    cli.add_argument('--geometry',type=Path,required=True)
    cli.add_argument('--output',type=Path,required=True)
    args=cli.parse_args()
    release=args.release
    source=release/'plans/contact_detail_replay/contact_coordinates.json'
    replay=release/'plans/original_native_replay/exact_replay.json'
    sensitive=release/'plans/original_native_replay/plane_sensitivity.json'
    geometry=read(args.geometry)['independent_raw_stl_plane_geometry']
    state=read(source)['states'][0]
    locations=[list(map(float, c['position_in_planning_frame_m'])) for c in state['contacts']]
    calls=[dict(translation_z_m=0.,result=read(replay)['native_result'],diagnostic_only=False)]
    calls+=read(sensitive)['variants']
    calls=sorted(calls,key=lambda r:r['translation_z_m'])
    out=args.output
    with (out/'support_evidence_measurements.csv').open('x',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(['series','index','x_m','y_m','z_m','depth_m','support_translation_m','native_valid','diagnostic_only'])
        for i,(c,point) in enumerate(zip(state['contacts'],locations)):
            writer.writerow(['exact_FCL_contact',i,*point,float(c['depth_m']),0,'',False])
        for index,c in enumerate(calls):
            writer.writerow(['support_translation_query',index,'','','','',c['translation_z_m'],
                             c['result']['valid'],c['diagnostic_only']])
    fig,axes=plt.subplots(1,2,figsize=(9.4,3.9),layout='constrained')
    axes[0].scatter([1000*x[0] for x in locations],[1000*x[1] for x in locations],color='#b73241',zorder=3)
    mins,maxs=geometry['lowest_layer_xy_bounds_m']
    axes[0].add_patch(Rectangle((1000*mins[0],1000*mins[1]),1000*(maxs[0]-mins[0]),1000*(maxs[1]-mins[1]),
                               linestyle='--',edgecolor='.5',fill=False,label='Encoded lowest-layer extent'))
    axes[0].set(xlabel='Planning-frame x (mm)',ylabel='Planning-frame y (mm)',
                title='5 FCL records on the support plane',xlim=(-84,84),ylim=(-84,84),aspect='equal')
    axes[0].legend(loc='upper right',fontsize=7)
    for c in calls:
        axes[1].scatter(1e9*c['translation_z_m'],int(c['result']['valid']),
                        marker='o' if c['diagnostic_only'] else 's',zorder=3,
                        color='#286e91' if c['diagnostic_only'] else '#b73241')
    axes[1].axvline(1e9*geometry['lowest_signed_distance_m'],color='.5',linestyle='--',linewidth=1.25)
    axes[1].set(xlabel='Support translation relative to frozen z = 0 (nm)',title='Unchanged query and diagnostic shifts',
                yticks=[0,1],yticklabels=['Rejected','Valid'],ylim=(-.25,1.27),xlim=(-1.12,1.12))
    axes[1].legend(handles=[Line2D([],[],marker='s',linestyle='none',color='#b73241',label='Frozen scene'),
                           Line2D([],[],marker='o',linestyle='none',color='#286e91',label='Diagnostic only'),
                           Line2D([],[],linestyle='--',color='.5',label='Lowest encoded mesh height')],
                    loc='center right',fontsize=7)
    axes[1].grid(axis='y',alpha=.25)
    for ext in ('png','pdf'):
        fig.savefig(out/f'SIM-VT-SUPPORT-01_evidence.{ext}',dpi=200)
    plt.close(fig)
    def local_ref(path):
        return dict(path=str(path.relative_to(release)),sha256=digest(path))
    payload=dict(artifacts={p.name:digest(p) for p in out.iterdir() if p.is_file()},
        sources=[local_ref(p) for p in (source,replay,sensitive)],
        geometry_source=dict(path='results/support_geometry.json',sha256=digest(args.geometry)),
        script=dict(path='source/plot_support_evidence.py',sha256=digest(Path(__file__))),
        scope='source-bound stationary collision evidence; no permit and no MuJoCo integration')
    with (out/'figure_manifest.json').open('x') as stream:
        json.dump(payload,stream,indent=2)
        stream.write('\n')


if __name__=='__main__':
    main()
