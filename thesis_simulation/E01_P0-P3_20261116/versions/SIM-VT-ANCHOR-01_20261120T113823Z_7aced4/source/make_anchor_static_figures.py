"""Draw only actual fixed archived contrasts and completed candidate previews."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path

os.environ.setdefault('MPLBACKEND','Agg')
from matplotlib import pyplot as plt
from PIL import Image


def read(path):
    return json.loads(path.read_bytes())


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as source:
        for block in iter(lambda:source.read(1024*1024),b''):
            h.update(block)
    return h.hexdigest()


def main(root):
    def ref(p):
        return dict(path=p.relative_to(root).as_posix(),sha256=sha(p))
    png=root/'figures/thesis_png'
    pdf=root/'figures/thesis_pdf'
    numbers=root/'figures/numerical_sources'
    for d in (png,pdf,numbers):
        d.mkdir(parents=True,exist_ok=True)
    records=[]
    def emit(fig,figure_id,title,columns,items,linked):
        outputs=[]
        fig.suptitle(title,fontweight='semibold')
        for folder,fmt in ((png,'png'),(pdf,'pdf')):
            p=folder/(figure_id+'.'+fmt)
            fig.savefig(p,dpi=230,bbox_inches='tight')
            outputs.append(ref(p))
        plt.close(fig)
        target=numbers/(figure_id+'.csv')
        with target.open('x',encoding='utf-8',newline='') as f:
            w=csv.DictWriter(f,fieldnames=columns)
            w.writeheader()
            w.writerows(items)
        records.append(dict(figure_id=figure_id,caption=title,outputs=outputs+[ref(target)],
                            source_records=linked,script=ref(Path(__file__).resolve())))
    contrast=root/'configs/p1_contrast_manifest.json'
    if contrast.is_file() and (root/'raw/p1/p1_result.json').is_file():
        cases=read(contrast)['comparisons']
        fig,axes=plt.subplots(1,len(cases),figsize=(15.5,3.2),layout='constrained')
        numeric=[];links=[]
        for i,(ax,e) in enumerate(zip(axes,cases)):
            path=root/e['assets']['rgb']['packaged_path']
            if sha(path)!=e['assets']['rgb']['sha256']:
                raise ValueError('P1 RGB no longer matches frozen original')
            outcome=root/'raw/p1'/(e['contrast_id']+'.json')
            result=read(outcome)
            with Image.open(path) as shot:
                ax.imshow(shot.convert('RGB'))
            detected=result['current_detector']['detector']
            t='Qualified, score {:.3f}'.format(detected['confidence']) if detected else 'No detection'
            name=e['contrast_id'].replace('pilot02_','PILOT-02 ').replace('_000000',' #0').replace('_000095',' #95')
            ax.set_title(name,fontsize=11,color='#153047',fontweight='semibold')
            ax.text(.5,-.055,t,ha='center',transform=ax.transAxes,fontsize=10)
            ax.text(.5,-.13,f"Source step {e['source_step']} • {e['sim_time_s']:.3f} s",
                    ha='center',transform=ax.transAxes,fontsize=8)
            ax.axis('off')
            keys=('contrast_id','kind','run_id','source_group_id','frame_id','source_step','sim_time_s')
            row={k:e[k] for k in keys}
            row.update(result=result['current_status'],confidence=detected['confidence'] if detected else None,
                       rgb_sha256=sha(path))
            numeric.append(row)
            links.append(dict(**row,raster=ref(path),inference=ref(outcome),configuration=ref(contrast)))
        emit(fig,'ANCHOR-01_fixed_detector_contrasts',
             'Frozen YOLO on five archived original wrist images · zero simulation steps',list(numeric[0]),numeric,links)

    for item in sorted((root/'results').glob('p2_summary.json')):
        rows=read(item)['candidates']
        available=[r for r in rows if r.get('preview_rgb')]
        if not available:
            continue
        fig,axes=plt.subplots(1,len(available),figsize=(4.8*len(available),3.8),squeeze=False,layout='constrained')
        numeric=[];links=[]
        for ax,row in zip(axes[0],available):
            r=row['preview_rgb']; p=root/r['path']
            if sha(p)!=r['sha256']:
                raise ValueError('P2 preview raster differs')
            with Image.open(p) as im:
                ax.imshow(im.convert('RGB'))
            ax.axis('off')
            ax.set_title(row['candidate_id'],fontweight='semibold')
            iou='unavailable' if row['mask_iou'] is None else f"{row['mask_iou']:.3f}"
            ax.text(.5,-.06,f"Frozen status {row['frozen_detection_status']}   |   IoU {iou}",
                    ha='center',transform=ax.transAxes,fontsize=9)
            data=dict(candidate_id=row['candidate_id'],run_id=row['preview_run_id'],
                source_group_id=row['historical_source_group_id'],frame_id=row['preview_frame_id'],
                source_step=row['preview_source_step'],sim_time_s=row['preview_sim_time_s'],
                detection_status=row['frozen_detection_status'],iou=row['mask_iou'],
                rgb_sha256=r['sha256'])
            numeric.append(data)
            links.append(dict(**data,raster=ref(p),qualification=row['qualification'],configuration=ref(item)))
        emit(fig,'ANCHOR-01_candidate_static_previews',
            'Current-scene static diagnostic previews · simulation-derived · zero integration',
             list(numeric[0]),numeric,links)
    with (root/'figure_manifest.json').open('x',encoding='utf-8') as f:
        json.dump(dict(plots=records,supervision_not_used_for_prediction=True),f,ensure_ascii=False,indent=2)
        f.write('\n')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    a=p.parse_args()
    main(a.root.resolve())
