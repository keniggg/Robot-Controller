"""Draw the worktop and pedestal from the bound plan and independent witness."""
import argparse
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon
import numpy as np


def ref(path):
    return dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    for name in ('release','witness','out'):
        cli.add_argument('--'+name, type=Path, required=True)
    a=cli.parse_args()
    scene=a.release/'configs/scene.json'
    source=json.loads(scene.read_text())
    objects={obj['id']:obj for obj in source['objects']}
    figure,axis=plt.subplots(figsize=(6.6,6.9),layout='constrained')
    for object_id,label,color in [('observed_support','Dedicated base pedestal','#777f9c'),
                                  ('carton_work_support','Independent carton worktop','#3d896a')]:
        box=objects[object_id]
        size=np.asarray(box['size'][:2])*1000
        origin=(np.asarray(box['transform']).reshape(4,4)[:2,3])*1000-size/2
        axis.add_patch(Rectangle(origin,*size,label=label,facecolor=color,edgecolor=color,alpha=.24,linewidth=2))
    obj=objects['diagnostic_target']; m=np.asarray(obj['transform']).reshape(4,4)
    x,y=np.asarray(obj['size'][:2])/2
    pts=np.array([[-x,-y],[x,-y],[x,y],[-x,y]])@m[:2,:2].T+m[:2,3]
    axis.add_patch(Polygon(pts*1000,label='Frozen carton footprint',facecolor='#e2a041',edgecolor='#754713',linewidth=1.5))
    axis.annotate('',xy=(4,-190),xytext=(4,-77.5),arrowprops=dict(arrowstyle='<->',color='.3'))
    axis.text(12,-133.75,'112.5 mm gap',va='center',ha='left',fontsize=9)
    axis.set(xlim=(-255,140),ylim=(-475,115),aspect='equal',
             xlabel='World x (mm)',ylabel='World y (mm)',title='FIXTURE-02 · New synthetic scene at z = 0')
    axis.legend(loc='upper left',fontsize=8)
    for ext in ('png','pdf'):
        figure.savefig(a.out/f'FIXTURE-02_scene.{ext}',dpi=200)
    plt.close(figure)
    record=dict(scene=ref(scene),support_contact=dict(path='results/worktop_contact_zero_step.json',
             sha256=ref(a.witness)['sha256']),
         raw_values=dict(worktop=objects['carton_work_support'],mount=objects['observed_support'],
                         carton_footprint_world_m=pts.tolist()),
         products={p.name:ref(p)['sha256'] for p in a.out.glob('FIXTURE-02_scene.*')},
         script=dict(path='source/plot_fixture_scene.py',sha256=ref(Path(__file__))['sha256']),
         scope='static XY geometry source; no dynamic trial or rendering')
    (a.out/'figure_manifest.json').write_text(json.dumps(record,indent=2)+'\n')


if __name__=='__main__':
    main()
