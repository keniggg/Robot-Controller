"""Paper comparisons of state-dependent distance, optical geometry, and continuous path evidence."""
import sys
import numpy as np
from paper_figures import D,R,TO,LABELS,cols,red,blue,teal,grey,table,save,plt,jsonread
def fig2():
    src=D/'collision_analysis/endpoint_fd/six_axis_fd.csv'
    data=[r for r in table(src) if r['candidate']=='ORIGINAL_A' and float(r['h_rad'])==1e-5]
    assert len(data)==6
    fig,ax=plt.subplots(1,2,figsize=(10,5),sharex=True)
    order=np.argsort([-abs(float(r['Link8_table_mm_per_rad'])) for r in data])
    orderc=np.argsort([-abs(float(r['Link8_carton_mm_per_rad'])) for r in data])
    for a,orderx,col,field,title in zip(ax,[order,orderc],[teal,blue],['Link8_table_mm_per_rad','Link8_carton_mm_per_rad'],['Link8 to worktop','Link8 to carton']):
        vals=np.array([float(data[j][field]) for j in orderx]);a.barh(np.arange(6),vals,color=col,height=.55);a.set_yticks(np.arange(6),['J'+data[j]['joint'] for j in orderx]);a.set_ylim(5.5,-.5);a.axvline(0,color=grey,lw=.8)
        a.set(xlim=(-208,445),xlabel='local clearance derivative (mm/rad)',title=title)
    save(fig,'F2_axis_sensitivity','The ranking of joint sensitivity depends on the collision pair','Native FCL central differences at the nominal A, h = 0.00001 rad. Signed slopes describe local geometry.',list(data[0]),[list(r.values()) for r in data],[src])
def fig5():
    src=[R/k/'endpoint_summary.json' for k in TO]
    fig,(a,b)=plt.subplots(1,2,figsize=(11,5.5),gridspec_kw={'width_ratios':[1.4,1]})
    groups=['nominal','historical','single','corners'];colors=[grey,teal,blue,'#bd802e'];worldrows=[]
    for i,p in enumerate(src):
        r=jsonread(p);y=[]
        for j,(g,c) in enumerate(zip(groups,colors)):
            u=r['category'][g];v=u['minima']['world']['distance_m']*1000;y.append(v)
            a.plot(i+(j-1.5)*.11,v,'o',color=c,ms=6,label=['nominal','history','single axis','box vertices'][j] if i==0 else None)
            worldrows.append([TO[i],g,u['rows'],v,u['collision'],'',''])
        box=r['box']
        if box['positive_cover']:
            z=float(box['minimum_proven_world_lower_m'])*1000;b.plot(i,z,'s',color=teal,ms=8)
            worldrows.append([TO[i],'continuous_box','','','',box['status'],z])
            b.annotate(f'{z:.2f}',(i,z),xytext=(0,9),textcoords='offset points',ha='center',fontsize=8)
        else:
            b.scatter(i,0,marker='x',s=55,color=red);b.annotate('overlap',(i,0),xytext=(0,8),textcoords='offset points',ha='center',fontsize=7,color=red)
            worldrows.append([TO[i],'continuous_box','','','',box['status'],''])
    tick=['Original A','Strict','Small','Max.']
    for ax in (a,b):
        ax.set_xticks(np.arange(4),tick);ax.set_yscale('symlog',linthresh=3);ax.axhline(0,c=grey,lw=.75);ax.set_xlim(-.45,3.45)
    a.set(ylabel='minimum native world clearance (mm)',title='Finite perturbation sets');a.set_ylim(-5.2,180);a.legend(loc='upper left',fontsize=7,ncol=2)
    b.set(ylabel='proven world lower bound (mm)',title='Entire signed error box');b.set_ylim(-1,190)
    save(fig,'F5_endpoint_margins','Only full error-box coverage qualifies an endpoint','Finite minima and continuous certificates are separate quantities. Crosses mark an explicit in-box intersection, not a zero clearance estimate.',
         ['pose','group','query_rows','finite_min_world_mm','colliding_rows','box_status','continuous_world_lower_mm'],worldrows,src)
def fig6(chosen):
    fig,ax=plt.subplots(2,1,figsize=(11.3,7),sharex=False)
    fig.subplots_adjust(hspace=.57)
    src=[];rows=[]
    for a,label,title in zip(ax,['original_r2',chosen],['Archived VIA_PITCH reference','VIA_PITCH with revised A']):
        base=D/'collision_analysis'/('path_robust_'+label);grid=D/'collision_analysis'/('path_grid2_'+label)
        m=base/'coverage_map.npz';g=grid/'nominal_each_2ms.npz';e=base/'coverage_empirical.npz';box=base/'coverage_joint_box.npz';single=base/'coverage_single.npz'
        if label==chosen:
            e=D/'collision_analysis'/('path_substep_'+chosen)/'substep_complete_empirical.npz'
            assert e.is_file()
        src.extend([m,g,e,box,single])
        with np.load(m,allow_pickle=False) as u:t=u['nominal_time_s'];phase=u['phase']
        with np.load(g,allow_pickle=False) as u:nom=u['distance_m'][:,0]*1000
        curves=[nom]
        for fn in [e,single,box]:
            with np.load(fn,allow_pickle=False) as u:curves.append(u['lower_m'][:,0]*1000)
        idx=np.unique(np.r_[np.arange(0,len(t),24),len(t)-1,np.where(phase[1:]!=phase[:-1])[0]+1,[np.argmin(v) for v in curves]]).astype(int)
        for v,c,key,style in zip(curves,[grey,teal,blue,red],['nominal sample','full historical set (bound)','single-axis set (bound)','continuous box (bound)'],['-','-','--',':']):
            a.plot(t[idx],v[idx],ls=style,color=c,lw=1.25,label=key)
        summary=base/'summary.json'
        src.append(summary)
        witness=jsonread(summary)['results']['corners']['fcl_collision_witness']
        wi=int(witness['reference_index']);depth=1000*max(float(c[2]) for c in witness['contacts'])
        a.scatter(t[wi],-depth,s=32,marker='x',color='black',zorder=5,label='FCL box-corner collision')
        changes=np.flatnonzero(phase[1:]!=phase[:-1])+1
        for j in changes:a.axvline(t[j],lw=.6,color='#88939d',alpha=.6)
        a.axhline(0,c='black',lw=.8);a.set_yscale('symlog',linthresh=3)
        a.set_title(title+'  /  '+label);a.set_ylabel('world clearance (mm)')
        if label=='original_r2':a.legend(fontsize=7,loc='upper right',ncol=2)
        rows += [[label,int(j),float(t[j]),str(phase[j]),*[float(v[j]) for v in curves],(-depth if j==wi else '')] for j in np.unique(np.r_[idx,wi])]
    ax[-1].set_xlabel('planned elapsed time (s)');save(fig,'F6_path_bounds','Coverage of the whole trajectory under joint error','Each underlying curve covers every 2 ms reference and the intersample margin. A nonpositive bound alone does not establish collision.',
        ['path','reference_index','elapsed_s','phase','nominal_world_sample_mm','historical_set_clearance_lower_mm','single_axis_clearance_lower_mm','continuous_box_clearance_lower_mm','reported_corner_contact_signed_mm'],rows,src)
if __name__=='__main__':
    for name in sys.argv[1:]:
        if name.startswith('path='):fig6(name.split('=',1)[1])
        else:globals()[name]()
