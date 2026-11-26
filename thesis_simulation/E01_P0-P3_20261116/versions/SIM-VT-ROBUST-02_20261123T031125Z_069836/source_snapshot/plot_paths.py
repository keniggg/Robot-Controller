"""Figure 1, 2 and 5: direct original FCL, frozen joint paths and independent probe sets."""
from plot_io import *
def f1():
    p=R/'collision_analysis/path_grid2_SMALL_CORRECTION/nominal_each_2ms.npz'
    w=D/'collision_analysis/baseline_native_import_r2/replayed.json';rib=R/'collision_analysis/path_robust_SMALL_CORRECTION'
    with np.load(p) as z:i=np.flatnonzero(z['phase']=='move_B');t=z['elapsed_s'][i];d=z['distance_m'][i]
    fig,(ax,bx)=plt.subplots(1,2,figsize=(10.6,4.6),gridspec_kw={'width_ratios':[1.7,1]})
    data=[[j,k,x,'nominal',-1,v*1000] for j,x,l in zip(i,t,d) for k,v in [('Link8_carton',l[5]),('Link8_table',l[4])]]
    ax.plot(t,d[:,5]*1e3,color='#174d63',label='Nominal · carton')
    ax.plot(t,d[:,4]*1e3,color='#95a0a1',ls='--',label='Nominal · work table')
    inputs=[p,w]
    for k,label,cl in [('corners','64 corners','#ba5439'),('joint_box','16 interior centres','#81679a')]:
        f=rib/('probe_'+k+'.npz');inputs.append(f)
        with np.load(f) as z:ts=z['center_time_index'];dist=z['distance_m'][:,5];ids=z['delta_group']
        at=[a for a in np.unique(ts) if a in range(i[0],i[-1]+1)]
        vs=[]
        for a in at:
            ri=np.flatnonzero(ts==a);j=ri[dist[ri].argmin()];vs.append(1e3*dist[j]);data.append([a,'Link8_carton',a*.002,k,ids[j],vs[-1]])
        ax.plot(np.array(at)*.002,vs,'.-',color=cl,ms=3,lw=1.2,label=label+' · minimum')
    ax.axhline(0,color='#253749',lw=.8);ax.set(title='Original transition',xlabel='Original planned time (s)',ylabel='FCL signed readout (mm)');ax.legend(fontsize=7)
    marks=[v for v in read(w)['rows'] if v['role'] in ('first','deepest')]
    pos=np.arange(len(marks));bar=[1e3*float(v['native']['world']) for v in marks]
    bx.barh(pos,bar,color=['#ba5439' if v['kind']=='corners' else '#81679a' for v in marks]);bx.set_yticks(pos)
    bx.set_yticklabels([('Corner' if v['kind']=='corners' else 'Interior')+' '+str(v['error_index'])+'\n'+('First' if v['role']=='first' else 'Deepest') for v in marks],fontsize=8)
    bx.invert_yaxis();bx.set_xlim(min(bar)*1.22,.08);bx.set(title='Replayed overlap',xlabel='Link8–carton (mm)')
    for j,(v,y) in enumerate(zip(marks,bar)):
        bx.text(y-.02,j,'%.3f'%y,ha='right',va='center',size=8);data.append([v['index'],'Link8_carton',v['index']*.002,'replayed_'+v['kind'],v['error_index'],y])
    finish(fig,'F1_original_collision','Original A to B: static collisions under the frozen error box',['old_reference_row','pair','planned_s','probe','error_id','signed_distance_mm'],data,inputs)
def f2():
    s=D/'candidate_paths/legs.json';cs=read(s)['candidates']
    fig,(ax,bx)=plt.subplots(1,2,figsize=(10.6,4.6),gridspec_kw={'width_ratios':[1.25,1]})
    data=[]
    for n,c in cs.items():
        pts=np.array(c['waypoints_q8'])[:,:6];start=pts[0];rel=pts-start
        ax.plot(rel[:,3],rel[:,1],marker='o',lw=2.2,label=n+' · '+{'A':'joint detour','B':'observation waypoint','C':'time scaling'}[n],color=COL[n])
        u=np.linspace(0,1,161);h=u**3*(10+u*(-15+6*u));t=0
        for k,(a,b,T) in enumerate(zip(pts,pts[1:],c['durations_s'])):
            q=a+(b-a)*h[:,None];line=q-start
            axis=pts[-1]-start
            ortho=line-np.outer(line@axis/(axis@axis),axis);dev=np.linalg.norm(ortho,axis=1)
            bx.plot(t+u*T,dev,color=COL[n],lw=2);data.extend([[n,k,j,t+v*T,dis,*row] for j,(v,dis,row) in enumerate(zip(u,dev,q))]);t+=T
    ax.set(title='Projection of six-axis reference',xlabel='J4 displacement from A (rad)',ylabel='J2 displacement from A (rad)');ax.legend(fontsize=8)
    bx.set(title='Departure from the original joint line',xlabel='Time since leaving A (s)',ylabel='Orthogonal six-axis distance (rad)')
    finish(fig,'F2_joint_paths','Two spatial detours and a time-scaled reference',['method','leg','point','transfer_time_s','orthogonal_distance_rad']+['q%d_rad'%(i+1) for i in range(6)],data,[s])
def f5():
    legs=D/'candidate_paths/legs.json';cc=read(legs)['candidates'];fn=[legs];data=[]
    fig,axes=plt.subplots(1,3,figsize=(10.8,4.6),sharey=True)
    for n,ax in zip('ABC',axes):
        ds,p=station_rows(n);fn.append(p)
        for c,fmt,title in [('corners','.-','64 corners · min'),('known_interior','s--','Previous interior witness')]:
            rs=[r for r in ds if r['category']==c]
            def elapsed(r):
                k=int(r['segment']);T=cc[n]['durations_s'];return sum(T[:k])+T[k]*float(r['local_time_fraction'])
            xs=[elapsed(r) for r in rs];vs=[float(r['lowest_world_mm']) for r in rs]
            ax.plot(xs,vs,fmt,ms=3,color=COL[n] if c=='corners' else '#3d5264',label=title,lw=1.25)
            for r in rs:data.append([n,c,elapsed(r),r['direct_queries'],r['lowest_world_mm'],r['limiting_error_id'],r['direct_overlaps'],r['critical_pair']])
        ax.axhline(0,color='#111f29',lw=.7);ax.set(title='Method '+n,xlabel='Transition time (s)')
    axes[0].set_ylabel('Smallest world distance (mm)');fig.legend(*axes[0].get_legend_handles_labels(),ncol=2,loc='upper right',bbox_to_anchor=(.98,.90),fontsize=8)
    finish(fig,'F5_corner_interior','Direct probes along each transition: corners and the archived interior error',['method','error_set','transfer_time_s','n','minimum_world_mm','limiting_error_id','overlap_count','world_pair'],data,fn,tops=.76)
if __name__=='__main__':
    for s in sys.argv[1:] or ['1','2','5']:{'1':f1,'2':f2,'5':f5}[s]()
