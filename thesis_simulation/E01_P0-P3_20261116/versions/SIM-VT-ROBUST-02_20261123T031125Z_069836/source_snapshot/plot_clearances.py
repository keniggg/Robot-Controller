"""Figures 3, 4 and 6: continuous bounds, individual geometry pairs and coverage resolution."""
from plot_io import *
import gzip
FIELDS=['world','self','Link7_table','Link7_carton','Link8_table','Link8_carton']
G=D/'continuous_certificates'
def gzrows(p):
    with gzip.open(p,'rt') as f:return list(csv.DictReader(f))
def inverse(v):
    lo=0.;hi=1.
    if v in (0,1):return float(v)
    for i in range(48):
        mid=(lo+hi)/2
        if mid**3*(10+mid*(-15+6*mid))<v:lo=mid
        else:hi=mid
    return (lo+hi)/2
def blocks(method):
    cs=read(D/'candidate_paths/legs.json')['candidates'][method]
    c0=G/('continuous_'+method)/'signed_box';c1=G/('precision_'+method)/'signed_box'
    inp=[D/'candidate_paths/legs.json'];views=[]
    for path in [c0,c1]:
        p=path/'positive_leaves.csv.gz';inp+=[p,path/'result.json']
        raw=gzrows(p);rs=[(int(r['leg']),float(r['v_lo']),float(r['v_hi']),[1000*float(r['lower_'+n]) for n in FIELDS]) for r in raw]
        if path==c1 and not read(path/'result.json')['pass_positive']:
            p=D/'collision_analysis'/('precision_frontier_'+method+'.csv.gz');inp.append(p)
            for r in gzrows(p):
                rs.append((int(r['leg']),float(r['v_lo']),float(r['v_hi']),[1000*float(r['final_'+n+'_m']) for n in FIELDS]))
        views.append(rs)
    output=[]
    for k,T in enumerate(cs['durations_s']):
        vv=[[r for r in v if r[0]==k] for v in views]
        edges=sorted({x for v in vv for r in v for x in r[1:3]});idx={x:i for i,x in enumerate(edges)}
        finished=[]
        for rv in vv:
            bound=np.full((len(edges)-1,6),np.inf)
            for _,a,b,y in rv:
                sl=slice(idx[a],idx[b]);bound[sl]=np.minimum(bound[sl],y)
            assert np.all(np.isfinite(bound))
            finished.append(bound)
        combined=np.maximum(*finished);times=[sum(cs['durations_s'][:k])+T*inverse(v) for v in edges]
        for j,(a,b) in enumerate(zip(edges,edges[1:])):
            output.append([k,a,b,times[j],times[j+1],*combined[j]])
    return np.array(output),inp
def f3():
    fig,(ax,bx)=plt.subplots(1,2,figsize=(11,4.9),gridspec_kw={'width_ratios':[.85,1.45]})
    p=G/'common_tighter/isolated/strengthened_common.npz';inp=[p];data=[]
    with np.load(p) as c:
        titles=['source_hold','transition','move_via','move_A','hold_A','hold_B']
        y=[1000*c['world_self_and_pairs_m'][c['phase']==s,0].min() for s in titles]
        data.extend([['common',s,'parent_bound','','',v] for s,v in zip(titles,y)])
        ax.barh(np.arange(6),y,color=['#7a98a1']*3+['#217173','#217173','#217173'])
        ax.set_yticks(np.arange(6));ax.set_yticklabels(['Initial hold','State transition','To VIA','To A','Hold A','Hold B']);ax.invert_yaxis();ax.set_xlim(0,max(y)*1.17)
        for i,v in enumerate(y):ax.text(v+0.5,i,'%.2f'%v,va='center',fontsize=8)
    ax.set_title('Shared phases · strengthened bounds');ax.set_xlabel('World lower bound (mm)')
    for n in 'AB':
        rr,src=blocks(n);inp.extend(src);x=rr[:,3:5].reshape(-1);y=np.repeat(rr[:,5],2)
        bx.plot(x/x[-1]*100,y,label=n+' · certified',color=COL[n],lw=1.3)
        data.extend([[n,int(j[0]),'certified',j[3],j[4],j[5]] for j in rr])
    base=R/'collision_analysis/path_robust_SMALL_CORRECTION/coverage_joint_box.npz';inp+=[base]
    with np.load(base) as z:world=z['lower_m'][31681:36091,0]*1000
    tau=np.arange(len(world))/len(world);valid=np.where(world>0,world,np.nan);bx.plot(tau*100,valid,ls='--',color=COL['C'],label='C · certified segments',lw=1)
    data.extend([['C',0,'inherited_bound',i*.004,(i+1)*.004,v] for i,v in enumerate(world)])
    wit=G/'station_fcl/C_counterexamples.json';inp+=[wit]
    for j,r in enumerate(read(wit)['new_queries']):
        t=r['new_replacement_elapsed_s'];h=1000*r['actual_distance'][0]
        bx.scatter(t/17.64*100,h,marker='x',s=45,color=COL['C'],label=None if j else 'C · direct collision',zorder=4)
        data.append(['C',0,'direct_collision',t,t,h])
    bx.axhline(0,color='#21313c',lw=.8);bx.set(xlabel='Elapsed fraction of each A-to-B transition (%)',ylabel='World distance (mm)',title='Transfer · continuous signed-box certificate');fig.legend(*bx.get_legend_handles_labels(),loc='upper right',bbox_to_anchor=(.975,.897),ncol=4,fontsize=7)
    finish(fig,'F3_box_along_path','Continuous clearance across the complete route',['method_or_common','leg_or_phase','evidence','start_s','end_s','world_mm'],data,sorted(set(inp)),tops=.74)
def f4():
    f,ax=plt.subplots(2,3,figsize=(11.5,6.6),sharex='col',sharey='row')
    inp=[];data=[]
    formal=D/'collision_analysis/station_profile_final.csv';inp.append(formal)
    for i,n in enumerate('ABC'):
        rr=None
        if n in 'AB':rr,src=blocks(n);inp.extend(src)
        for j,(key,col,title) in enumerate([('Link8_carton','Link8_carton_min_mm','Link8 – carton'),('Link8_table','Link8_table_min_mm','Link8 – work table')]):
            a=ax[j,i];a.set_title('Method '+n+' · '+title,fontsize=9.5)
            if rr is not None:
                y=rr[:,5+FIELDS.index(key)];xx=rr[:,3:5].reshape(-1)
                a.plot(xx,np.repeat(y,2),color=COL[n],lw=1.4,label='Box lower bound');data.extend([[n,key,'continuous_lower',r[3],r[4],v] for r,v in zip(rr,y)])
            else:
                p=R/'collision_analysis/path_robust_SMALL_CORRECTION/coverage_joint_box.npz';inp.append(p)
                with np.load(p) as z:arr=z['lower_m'][31681:36091,FIELDS.index(key)]*1000
                x=np.arange(len(arr))*.004;a.plot(x,np.where(arr>0,arr,np.nan),color=COL[n],lw=1.2,label='Positive bound')
                data.extend([[n,key,'inherited',t,t,v] for t,v in zip(x,arr)])
            samples=[r for r in rows(formal) if r['method']==n and r['category']=='corners']
            tx=[float(s['final_replacement_s']) for s in samples];dy=[float(s[col]) for s in samples];a.plot(tx,dy,'.',color='#243b52',ms=3,label='64-corner minimum')
            data.extend([[n,key,'direct_corner_min',t,t,v] for t,v in zip(tx,dy)])
            a.axhline(0,color='#697982',lw=.7)
            if j==1:a.set_xlabel('Transition time (s)')
            if i==0:a.set_ylabel('Clearance (mm)')
            if j==0 and i==0:a.legend(fontsize=7)
    finish(f,'F4_critical_pairs','Pair-specific risk along fixed-endpoint transfers',['method','pair','evidence','start_s','end_s','clearance_mm'],data,sorted(set(inp)),tops=.86,bots=.16)
def f6():
    f,(ax,bx)=plt.subplots(1,2,figsize=(10.4,4.7));inp=[];data=[]
    for i,n in enumerate('AB'):
        pos=(G/('precision_'+n)/'signed_box/result.json')
        p0=G/('continuous_'+n)/'signed_box/result.json';pp=[p0]+([pos] if pos.is_file() else [])
        for j,p in enumerate(pp):
            r=read(p);inp.append(p);x=i+(.14 if j else -.14);v=r['certified_leaves'];un=r['unresolved_leaves']
            after=None
            if j:
                front=D/'collision_analysis'/('precision_frontier_'+n+'.json');inp.append(front);after=read(front);v+=un;un=0
            ax.bar(x,v,.25,color=COL[n],alpha=1 if j else .42)
            ax.text(x,v*1.1,'{:,.0f}'.format(v),ha='center',fontsize=8)
            d=after['lower_m'] if after else r['minimum_complete_by_field_m'];val=d[0]*1000 if d else None
            data.append([n,'precision' if j else 'initial',r['target_floor_m']*1000,v,un,val])
            if val is not None:bx.bar(x,val,.25,color=COL[n],alpha=1 if j else .42);bx.text(x,val-.17,'%.3f'%val,ha='center',va='top',color='white' if j else '#263541',fontsize=8)
    from matplotlib.patches import Patch
    for a in (ax,bx):a.set_xticks(range(2));a.set_xticklabels(['A · joint detour','B · observation waypoint']);a.set_xlim(-.52,1.52)
    ax.set(title='Subdivision effort',ylabel='Certified path × error leaves');ax.set_yscale('log');ax.set_ylim(1,max(r[3] for r in data)*2.3)
    ax.legend(handles=[Patch(color='#7b8794',alpha=.42,label='Initial cover'),Patch(color='#7b8794',label='Endpoint-limited refinement')],fontsize=7,loc='lower right')
    bx.set(title='Guaranteed world separation',ylabel='Transition lower bound (mm)');bx.set_ylim(0,4)
    st=D/'collision_analysis/station_profile_final.csv';inp.append(st);upp=min(float(r['lowest_world_mm']) for r in rows(st) if r['method']=='A' and r['category']=='corners' and r['segment']=='0' and float(r['leg_progress'])==0)
    bx.axhline(upp,ls='--',color='#a84934',lw=1);bx.text(.5,upp+.22,'Shared endpoint upper bound %.3f mm'%upp,ha='center',fontsize=8)
    target_counts=[read(D/'collision_analysis'/('precision_frontier_'+n+'.json')).get('cells_below_precision_target',0) for n in 'AB'];subtitle='; '.join('%s: %i open'%(x[0],x[4]) for x in data if x[1]=='precision')
    f.text(.09,.125,'Positive separation — '+subtitle+'.  Higher 3.246 mm goal: {:,} / {:,} leaves below target (A / B).'.format(*target_counts),fontsize=8,color='#3a4e5d')
    finish(f,'F6_cover_resolution','Continuous-box coverage and achievable resolution',['method','pass_stage','floor_mm','certified_leaves','unresolved_leaves','world_lower_mm'],data,inp,tops=.79,bots=.27)
if __name__=='__main__':
    for x in sys.argv[1:] or ['3','4','6']:{'3':f3,'4':f4,'6':f6}[x]()
