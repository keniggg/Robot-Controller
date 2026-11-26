"""Build offline trace and geometry figures. Numerical CSVs contain the actual values used in each plot."""
import os,csv,json,math
from pathlib import Path
D=Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR',str(D/'audit/mpl_cache'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from parent_identity import h
F=D/'figures'
TEAL='#0c706c';BLUE='#285c92';ORANGE='#bf572a';GREY='#54636e';MAROON='#953758'
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'axes.spines.top':False,'axes.spines.right':False,'axes.titlelocation':'left','axes.grid':True,'grid.alpha':.17,'pdf.fonttype':42})
def table(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def save(fig,tag,title,subtitle,cols,rows,inputs,script=None):
    fig.suptitle(title,x=.085,ha='left',fontsize=15,weight='bold',y=.98)
    fig.text(.085,.905,subtitle,color=GREY,fontsize=8.8)
    fig.text(.085,.017,'SIM-VT-OBSPOSE-03-TRACK-DIAG-01   /   one archived development rollout   /   no new physical integration',fontsize=7.4,color=GREY)
    fig.subplots_adjust(left=.10,right=.965,top=.83,bottom=.15,wspace=.34,hspace=.49)
    num=F/'numerical_sources'/(tag+'.csv')
    with num.open('w',newline='',encoding='utf-8') as f:
        w=csv.writer(f);w.writerow(cols);w.writerows(rows)
    paths=[F/'thesis_png'/(tag+'.png'),F/'thesis_pdf'/(tag+'.pdf')]
    for p in paths:fig.savefig(p,dpi=165,facecolor='white')
    plt.close(fig)
    def info(p):return dict(path=os.path.relpath(p,D),sha256=h(p))
    rec=dict(figure=tag,title=title,script=info(Path(script or __file__)),numeric=info(num),sources=[info(p) for p in inputs],outputs=[info(p) for p in paths])
    (F/'numerical_sources'/(tag+'_lineage.json')).write_text(json.dumps(rec,indent=2)+'\n')
def plot_tracking():
    src=D/'tracking/joint_feedback.npz'
    with np.load(src) as z:
        e=z['error'][:,0:6];q=z['q_native'][:,0:6];ref=z['ctrl'][:,0:6];t=z['sim_time'];steps=z['source_step'];phase=z['phase']
    assert len(t)==22836 and len(set(steps))==len(t)
    idx=np.unique(np.r_[np.arange(0,len(t),12),[0,99,100,349,350,len(t)-1],np.argmax(abs(e),axis=0),np.argmin(e,axis=0),np.argmax(e,axis=0)]).astype(int)
    fig,ax=plt.subplots(3,2,figsize=(10,8.1),sharex=True)
    for j,a in enumerate(ax.flat):
        a.plot(t[idx],e[idx,j]*1000,color=TEAL,lw=1.6);a.scatter(t[-1],1000*e[-1,j],s=12,color=MAROON,zorder=4)
        a.axhline(0,c='0.5',lw=.7);a.set_title('Joint '+str(j+1));a.set_ylabel('error (mrad)')
        if j>=4:a.set_xlabel('simulation clock (s)')
    save(fig,'F1_joint_errors','Six-axis tracking error through the physical guard stop','Actual feedback replay   •   signed error = measured position − applied reference   •   distinct y scales per joint',
        ['source_step','clock_s','phase']+['J%d_error_rad'%j for j in range(1,7)],[[steps[i],t[i],phase[i],*e[i]] for i in idx],[src])
    fig,ax=plt.subplots(3,2,figsize=(10,8.1),sharex=True)
    for j,a in enumerate(ax.flat):
        a.plot(t[idx],np.rad2deg(ref[idx,j]),color=BLUE,lw=1.5,label='reference')
        a.plot(t[idx],np.rad2deg(q[idx,j]),color=ORANGE,lw=1.1,ls='--',label='feedback')
        a.set_title('Joint '+str(j+1));a.set_ylabel('angle (deg)')
        if j>=4:a.set_xlabel('simulation clock (s)')
        if not j:a.legend(fontsize=7)
    save(fig,'F2_feedback_reference','Planned joint positions and actual feedback','Actual feedback replay   •   same 2 ms control index and simulation clock   •   includes the initial read-only row',
        ['source_step','clock_s','phase']+['J%d_ref_rad'%j for j in range(1,7)]+['J%d_actual_rad'%j for j in range(1,7)],
        [[steps[i],t[i],phase[i],*ref[i],*q[i]] for i in idx],[src])
def force_figure():
    src=D/'tracking/model_force_balance.csv';rr=table(src);term=rr[-6:]
    names=['error_rad','error_from_gravity_rad','error_from_velocity_servo_rad','remaining_error_rad'];mat=np.array([[float(r[k])*1000 for k in names] for r in term])
    fig,ax=plt.subplots(figsize=(9.6,4.6))
    for j,(title,color) in enumerate([('observed error',GREY),('gravity term',BLUE),('velocity servo term',ORANGE),('remaining terms',TEAL)]):
        ax.bar(np.arange(6)+(j-1.5)*.17,mat[:,j],.16,label=title,color=color)
    ax.axhline(0,lw=.8,color='0.35');ax.set_xticks(np.arange(6),[f'J{i}' for i in range(1,7)]);ax.set_ylabel('position error equivalent (mrad)');ax.legend(ncol=2,fontsize=8)
    save(fig,'F7_servo_load','Gravity and velocity terms at the stop pose','Frozen position-servo equation   •   algebraic decomposition at measured states; no controller change',list(term[0]),[list(r.values()) for r in term],[src])
if __name__=='__main__':plot_tracking();force_figure()
