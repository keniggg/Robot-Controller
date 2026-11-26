"""Shared paper graphics and numerical provenance."""
from research_io import *
import os,sys
os.environ['MPLCONFIGDIR']=str(D/'audit/mpl_cache')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
F=D/'figures';N=F/'numerical_sources';COL={'A':'#166967','B':'#715296','C':'#b64f34'}
CAP='simulation-derived  |  offline robust path design  |  frozen A/B endpoints\njoint tracking error box  |  no physical execution'
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'axes.labelcolor':'#334455','axes.titlelocation':'left','pdf.fonttype':42,'savefig.dpi':170,'axes.grid':True,'grid.alpha':.18,'axes.axisbelow':True,'legend.frameon':False})
def ident(p):
    try:n=p.relative_to(D).as_posix()
    except ValueError:n=str(p)
    return dict(path=n,bytes=p.stat().st_size,sha256=sha(p))
def finish(f,key,title,header,data,src,tops=.84,bots=.22):
    f.suptitle(title,ha='left',x=.09,y=.965,fontsize=14,weight='semibold',color='#182e41')
    f.subplots_adjust(left=(.145 if key.startswith('F3_') else .09),right=.975,bottom=bots,top=tops,wspace=.33,hspace=.48)
    f.text(.09,.025,CAP,va='bottom',fontsize=7.1,color='#556877')
    num=N/(key+'.csv');table(num,header,data)
    out=[]
    for suffix in ('png','pdf'):
        p=F/('thesis_'+suffix)/(key+'.'+suffix);f.savefig(p,dpi=175,facecolor='white');out.append(ident(p))
    plt.close(f)
    script=Path(sys.argv[0]).resolve()
    write(N/(key+'_lineage.json'),dict(numerical=ident(num),script=ident(script),style=ident(Path(__file__).resolve()),sources=[ident(p) for p in src],outputs=out))
def station_rows(label):
    p=D/'continuous_certificates/station_fcl'/label/'stations_for_figure.csv'
    return rows(p),p
