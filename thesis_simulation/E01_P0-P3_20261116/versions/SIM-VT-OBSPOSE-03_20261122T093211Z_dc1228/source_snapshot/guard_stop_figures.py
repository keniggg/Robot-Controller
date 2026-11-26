"""Five evidence plots for an aborted run. No imputation of unobserved camera outputs."""
import csv
import json
from pathlib import Path
from observation_figures import ROOT,OUT,DATA,ff,read,plt,np,COL
TR=ROOT/'raw/physics/formal_001/physics_trace.jsonl'
SET=ROOT/'raw/independent_settled/trajectory.jsonl'
COVER=ROOT/'plans/fcl_actual_references/reference_coverage.json'
PRE=ROOT/'raw/physics/preflight_02/preflight.json'
REC=ROOT/'raw/physics/formal_001/trial_receipt.json'
V=ROOT/'audit/formal_visual_counts.json'
BASE=ROOT/'results/physical_exposure_readback.json'
def main():
    run=read(BASE)
    assert run['formal_reason']=='PREGRASP_UNEXPECTED_PHYSICAL_CONTACT' and run['formal_exposures']==0
    manifest=read(OUT/'figure_manifest.json');manifest['guard_stop_diagnostics']=[]
    def save(fig,tag,title,cols,rows,inputs):
        p=DATA/(tag+'.csv')
        with p.open('w',encoding='utf-8',newline='') as f:
            wr=csv.writer(f);wr.writerow(cols);wr.writerows(rows)
        source=DATA/(tag+'_inputs.json')
        source.write_text(json.dumps(dict(inputs=[ff(i) for i in inputs],csv=ff(p),trial=ROOT.name,formal_exposures=0),indent=2)+'\n')
        fig.suptitle(title,fontsize=13,weight='bold',x=.1,ha='left')
        fig.text(.10,.015,'simulation-derived  •  online-in-loop MuJoCo  •  controlled operational observation comparison\nsame carton instance  •  frozen detector  •  intended no-contact experiment; stopped by physical contact guard',fontsize=7,color='#384956')
        fig.subplots_adjust(top=.82,bottom=.20,left=.12,right=.94,wspace=.40,hspace=.4)
        outputs=[OUT/'thesis_png'/(tag+'.png'),OUT/'thesis_pdf'/(tag+'.pdf')]
        for s in outputs:fig.savefig(s,dpi=170)
        plt.close(fig)
        manifest['guard_stop_diagnostics'].append(dict(id=tag,inputs=ff(source),numeric=ff(p),outputs=[ff(i) for i in outputs],script=ff(Path(__file__))))
    settle=[json.loads(s) for s in SET.read_text().splitlines() if s]
    xs=[r['step'] for r in settle];fig,ax=plt.subplots(1,2,figsize=(9,4.6))
    ax[0].plot(xs,[1000*r['target_pos_m'][2] for r in settle],color=COL['A']);ax[0].set(ylabel='carton center height (mm)',xlabel='settling step')
    ax[1].plot(xs,[1000*r['support_force_up_n'] for r in settle],color=COL['B']);ax[1].axhline(1000*settle[-1]['model_weight_n'],color='#37474f',ls=':',label='model weight');ax[1].legend();ax[1].set(ylabel='upward support (mN)',xlabel='settling step')
    for a in ax:a.axvspan(28,128,color='#71ae91',alpha=.18)
    save(fig,'D1_settling','Independent reset and the 101-state support window',['step','height_m','support_up_N','model_weight_N','active_support'],[(r['step'],r['target_pos_m'][2],r['support_force_up_n'],r['model_weight_n'],r['active_support']) for r in settle],[SET])
    r=read(COVER);fig,ax=plt.subplots(1,2,figsize=(8.7,4.3));summary=[]
    for a,title,col in zip(ax,['world','self'],COL.values()):
        v=[1000*r[title+'_min_m'],1000*r['continuous_'+title+'_lower_m']]
        a.bar(['sample minimum','continuous bound'],v,color=[col,'#82949e'])
        a.set_title(title+' collision clearance');a.set_ylabel('planned clearance (mm)');a.bar_label(a.containers[0],fmt='%.3f');a.margins(y=.18)
        summary.append([title,*v,r['rows']])
    save(fig,'D2_reference_clearance','FCL clearance along the admitted command reference',['pair_category','sampled_min_mm','continuous_lower_mm','reference_rows'],summary,[COVER])
    kept=[];tail=[]
    with TR.open() as f:
        for line in f:
            r=json.loads(line)
            if r['step']%50==0 or r['guard_failure']:kept.append(r)
            if r['step']>=run['formal_integrations']-25:tail.append(r)
    r=tail[-1];fig,ax=plt.subplots(1,2,figsize=(9,4.7))
    ts=[x['simulation_time_s'] for x in kept];ax[0].plot(ts,[1000*x['arm_tracking_error_rad'] for x in kept],color=COL['A']);ax[0].set(xlabel='simulation time (s)',ylabel='max |joint error| (mrad)')
    err=1000*(np.array(r['robot_qpos'][:6])-r['ctrl'][:6]);ax[1].bar(np.arange(1,7),err,color=COL['B']);ax[1].axhline(0,lw=.6,color='0.25');ax[1].set(xlabel='revolute joint at guard stop',ylabel='measured − command (mrad)')
    save(fig,'D3_feedback','Servo feedback against the checked reference',['source_step','time_s','phase','max_arm_error_rad']+[f'q{i}_rad' for i in range(1,7)]+[f'cmd{i}_rad' for i in range(1,7)],[[x['source_step'],x['simulation_time_s'],x['phase'],x['arm_tracking_error_rad'],*x['robot_qpos'][:6],*x['ctrl'][:6]] for x in kept],[TR,REC])
    fig,ax=plt.subplots(1,2,figsize=(9.1,4.7));records=[]
    for x in tail:
        c=[p for p in x['all_pairs'] if p['target_finger']]
        records.append([x['source_step'],x['simulation_time_s'],x['actual_robot_target_contact'],sum(p['normal_force_n'] for p in c),min((p['distance_m'] for p in c),default=None),x['support_force_up_n']])
    rel=np.arange(len(records))-len(records)+1
    ax[0].step(rel,[1000*z[3] for z in records],where='post',color=COL['B']);ax[0].scatter(0,records[-1][3]*1000,color=COL['B']);ax[0].set(xlabel='physics steps relative to stop',ylabel='finger–carton normal force (mN)')
    ax[1].plot(rel,[1000*z[-1] for z in records],color=COL['A']);ax[1].set(xlabel='physics steps relative to stop',ylabel='upward table support (mN)')
    save(fig,'D4_guard_contact','Last 50 ms before the physical collision guard stopped the worker',['source_step','time_s','robot_target_contact','finger_normal_N','contact_distance_m','table_support_up_N'],records,[TR,REC])
    fig,ax=plt.subplots(figsize=(9.4,3.7))
    expected=read(PRE)['planned_exposure_steps'];points=[(float(s)*.002+.256,t) for s,t in expected.items()]
    for i,pose in enumerate(['A','B'],1):
        x=[t for t,pa in points if pa==pose];ax.scatter(x,[i]*len(x),s=32,facecolors='white',edgecolors=COL[pose],label=pose+' scheduled')
    end=r['simulation_time_s'];ax.axvspan(.256,end,color='#cad8dc',alpha=.55);ax.axvline(end,ls='--',color='#8e3f49',label='physical stop');ax.set(xlabel='simulation clock (s)',yticks=[1,2],yticklabels=['A shutter','B shutter'],ylim=(.5,2.7),xlim=(0,74));ax.legend(ncol=3,fontsize=8,loc='upper left')
    save(fig,'D5_exposure_timeline','The run stopped before either exposure series',['event','simulation_time_s','pose','observed_or_scheduled'],[['first reference',run['first_sim_time_s'],'','observed'],['guard stop',end,'','observed']]+[['exposure',t,pa,'scheduled_only'] for t,pa in points],[PRE,BASE,REC,V])
    (OUT/'figure_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
if __name__=='__main__':main()
