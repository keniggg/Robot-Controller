"""Regenerate diagrams from 06K receipts. Writes plots into a user-selected output only."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Rectangle

ROOT=Path(__file__).resolve().parents[1]
def read(rel):return json.loads((ROOT/rel).read_text())
def rows(rel):
    with (ROOT/rel).open(encoding="utf-8-sig") as f:return list(csv.DictReader(f))
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main(out):
    cn=next((font.name for font in font_manager.fontManager.ttflist if font.name=='Noto Sans CJK SC'),None)
    if cn:plt.rcParams['font.sans-serif']=[cn,'DejaVu Sans']
    plt.rcParams.update({'font.size':10,'axes.spines.right':False,'axes.spines.top':False,'pdf.fonttype':42})
    # English labels are portable across Windows hosts with different font installations.
    sources=out/'numerical_sources';sources.mkdir(exist_ok=True,parents=True);index=[]
    colors=['#13665e','#407a97','#ac6f39','#778797']
    def save(fig,slug,data,files):
        for dest,ext in [('thesis_png','png'),('thesis_pdf','pdf')]:
            folder=out/dest;folder.mkdir(exist_ok=True,parents=True)
            path=folder/(slug+'.'+ext);fig.savefig(path,dpi=185,bbox_inches='tight')
        plt.close(fig)
        p=sources/(slug+'.json')
        p.write_text(json.dumps({'values':data,'inputs':{n:digest(ROOT/n) for n in files},
                        'plot_script_sha256':digest(Path(__file__))},indent=2)+'\n')
        index.append([slug,p.name,digest(p)])
    geo='geometry_136/receipt.json'
    obj=read(geo);keys=['must_check','archived_SRDF_disable_collisions','fixed_base_to_its_mount','stationary_environment_pair']
    vals=[obj['counts'][k] for k in keys]
    fig,ax=plt.subplots(figsize=(7.2,2.8),layout='constrained')
    labs=['FCL query required','SRDF exclusion','Fixed mount','Stationary environment']
    ax.barh(labs,vals,color=colors,height=.65);ax.invert_yaxis()
    for i,v in enumerate(vals):ax.text(v+1,i,str(v),va='center')
    ax.set(xlim=(0,max(vals)+9),xlabel='Unique unordered geometry pairs',title='17 collision geometries define 136 source pairs')
    save(fig,'01_geometry_pairs',dict(zip(keys,vals)),[geo,'geometry_136/pair_classification.csv'])
    leaf='strip5_branch_bound/leaf_registry.csv';leaves=rows(leaf);tree=read('strip5_branch_bound/receipt.json')
    fig,ax=plt.subplots(figsize=(6.5,3.5),layout='constrained')
    ds=sorted({int(v['depth']) for v in leaves});values=[sum(int(v['depth'])==d for v in leaves) for d in ds]
    ax.bar(ds,values,color=colors[0],width=.62)
    for d,v in zip(ds,values):ax.text(d,v+.2,str(v),ha='center')
    ax.set(xticks=ds,xlabel='Depth in archived partition',ylabel='Leaf count',title='Strip 5 partition rebuilt from 63 nodes')
    ax.text(.02,.95,'32 leaves cover the partition; new numerical bounds pending.',transform=ax.transAxes,va='top',fontsize=9)
    ax.set_ylim(0,max(values)*1.28)
    save(fig,'02_strip5_partition',{'depth':ds,'leaf_count':values,'coverage_fraction':tree['exact_volume_fraction'],'new_numerically_proved_leaves':tree['new_numerically_proved_leaves']},[leaf,'strip5_branch_bound/receipt.json'])
    pre='prefix_247/prefixes.csv';seq=rows(pre);ticks=[int(r['prefix']) for r in seq]
    fig,ax=plt.subplots(figsize=(7.2,3.0),layout='constrained')
    for field,color,label,style in [('subcases',colors[0],'In-flight cases','-'),('timings',colors[1],'Reference timings','--')]:
        ax.step(ticks,[int(r[field]) for r in seq],where='post',color=color,lw=2,ls=style,label=label)
        ax.scatter(ticks[-1],int(seq[-1][field]),color=color,s=23)
    ax.set(xlabel='Last scheduled prefix index',ylabel='Cases per prefix',ylim=(0,5.6),title='The last prefix has no following reference')
    ax.set_xticks([0,60,120,180,246]);ax.set_yticks([1,2,3,4]);ax.legend(loc='lower left',ncol=2,frameon=False)
    ax.text(0,4.9,'247 prefixes  /  493 reference timings  /  986 in-flight cases',fontsize=9)
    save(fig,'03_stop_case_enumeration',[{k:r[k] for k in ['prefix','timings','subcases']} for r in seq],[pre,'timing_493/timings.csv','inflight_986/inflight.csv'])
    adm='admission/qualification_matrix.csv';matrix=rows(adm);fig,ax=plt.subplots(figsize=(8,5.1),layout='constrained')
    legend={'PASS':'#246958','PARTIAL':'#ac6f39','BLOCKED':'#903f39'}
    for i,row in enumerate(matrix):
        ax.add_patch(Rectangle((0,i-.34),1,.66,color=legend[row['status']]))
        ax.text(.5,i,row['status'],va='center',ha='center',color='white',fontsize=8,weight='bold')
    ax.set_xlim(0,1.06);ax.set_ylim(len(matrix)-.4,-.7);ax.set_yticks(range(len(matrix)),[r['item'] for r in matrix]);ax.set_xticks([]);ax.tick_params(length=0)
    for spine in ax.spines.values():spine.set_visible(False)
    ax.set_title('First requalification review by evidence scope')
    save(fig,'04_gate_matrix',matrix,[adm])
    with (out/'figure_manifest.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['figure','numerical_source','sha256']);w.writerows(index)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',required=True,type=Path)
    main(p.parse_args().out)
