"""Rebuild research figures from archived numerical data, without simulation/model I/O."""
import argparse,csv,json,hashlib
from collections import Counter
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
def read(n):return json.loads((ROOT/n).read_bytes())
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main(out):
    for name in ('thesis_png','thesis_pdf','numerical_sources'):(out/name).mkdir(parents=True,exist_ok=True)
    manifest=[]
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'pdf.fonttype':42,'axes.spines.right':False,'axes.spines.top':False})
    def save(fig,slug,values,sources,scope):
        nums=out/'numerical_sources'/(slug+'.json')
        nums.write_text(json.dumps({'scope':scope,'values':values,'source_sha256':{n:digest(ROOT/n) for n in sources},
                         'plot_script_sha256':digest(Path(__file__))},indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
        row={'figure':slug,'numerical_sha256':digest(nums),'script_sha256':digest(Path(__file__)),'scope':scope}
        for ext in ('png','pdf'):
            dest=out/('thesis_'+ext)/(slug+'.'+ext)
            fig.savefig(dest,dpi=170,bbox_inches='tight')
            row[ext+'_sha256']=digest(dest)
        manifest.append(row);plt.close(fig)
    src='SOURCE_FREEZE_FINAL.json'
    rows=read(src)['rows']
    by={}
    for r in rows:by.setdefault(r['parent'],[]).append(r['parent_and_current_sha256'])
    short=lambda n:n.split('_')[0].replace('SIM-VT-ROBUST-','')
    lab=[short(n) for n in by]
    val=[len(by[n]) for n in by]
    distinct=[len(set(by[n])) for n in by]
    fig,ax=plt.subplots(figsize=(8.3,3.6),layout='constrained')
    x=list(range(len(by)))
    ax.bar([i-.19 for i in x],val,width=.36,color='#236b72',label='Source registrations')
    ax.bar([i+.19 for i in x],distinct,width=.36,color='#daa351',label='Distinct digests within source')
    ax.set(xticks=x,xticklabels=lab,ylabel='File count',title='Frozen inputs by source version')
    ax.tick_params(axis='x',labelrotation=25,labelsize=7);ax.legend(frameon=False);ax.grid(axis='y',alpha=.15)
    save(fig,'01_frozen_inputs',[{'parent':n,'rows':len(v),'distinct_within_parent':len(set(v))} for n,v in by.items()],[src],'static byte audit, per-parent distinct counts overlap')
    wi='counter_link/qualification_02/normal/wire.json';le='counter_link/qualification_02/normal/guest/events.jsonl'
    events=read(wi);ledger=[json.loads(s) for s in (ROOT/le).read_text().splitlines()]
    seq=sorted([{'side':'fixture process','event':v['event'],'ns':v['mono_ns']} for v in events]+
               [{'side':'supervisor journal','event':v['event'],'ns':v['time_ns']} for v in ledger],key=lambda r:r['ns'])
    for r in seq:r['ms']=(r['ns']-seq[0]['ns'])/1e6
    fig,ax=plt.subplots(figsize=(7.7,4.1),layout='constrained')
    yy=list(range(len(seq)))
    colors=['#246d6f' if r['side']=='fixture process' else '#b17428' for r in seq]
    ax.hlines(yy,0,[r['ms'] for r in seq],color=colors,lw=1.3)
    ax.scatter([r['ms'] for r in seq],yy,c=colors,s=29)
    ax.set_yticks(yy,[r['side']+'  ·  '+r['event'] for r in seq],fontsize=8);ax.invert_yaxis()
    ax.set(xlabel='Time since the first fixture message (monotonic ms)',title='One software-only reservation and return')
    ax.grid(axis='x',alpha=.18)
    save(fig,'02_fixture_timing',seq,[wi,le],'one native software substitute; journal timestamp does not measure fsync completion or real MuJoCo timing')
    cf='certificates/binding_contracts.json';by=Counter(r['classification'] for r in read(cf))
    groups=['REUSABLE','REBOUND_REQUIRED','RECOMPUTE_REQUIRED','INVALID_UNDER_NEW_IDENTITY']
    fig,ax=plt.subplots(figsize=(7.5,2.9),layout='constrained');labs=['Protocol reusable','Rebind to new identity','Recompute with new model','Old release invalid']
    ax.barh(labs,[by[k] for k in groups],color=['#246d6f','#497fa0','#a86d37','#8b4d59'],height=.66)
    ax.invert_yaxis()
    for i,k in enumerate(groups):ax.text(by[k]+.09,i,str(by[k]),va='center')
    ax.set_xlim(0,6);ax.set(xlabel='Certificates or protocols',title='Fourteen historical items under a new model identity')
    save(fig,'03_certificate_impact',dict(by),[cf],'requalification obligations, no new-model certificate granted')
    (out/'figure_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);main(p.parse_args().out)
