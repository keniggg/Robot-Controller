"""Build signed distance and shape diagrams exclusively from sealed numerical geometry."""
import csv
def outline(xy):
    points=sorted(set(tuple(p) for p in xy))
    def part(seq):
        result=[]
        for p in seq:
            while len(result)>=2:
                a,b=result[-2:]
                if (b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0])>0:break
                result.pop()
            result.append(p)
        return result[:-1]
    hull=part(points)+part(points[::-1])
    return np.asarray(hull+[hull[0]])

from thesis_figures import D,plt,np,save,TEAL,BLUE,ORANGE,MAROON,GREY
def curve():
    src=D/'collision_analysis/pair_distance_timeline.csv'
    native=D/'collision_analysis/reference_native_minima.csv'
    with src.open() as f:
        rr=[(int(r['step']),float(r['clock_s']),float(r['actual_pair_m'])*1000,float(r['reference_pair_m'])*1000) for r in csv.DictReader(f)]
    with native.open() as f:
        fcl=[(int(r['index']),float(r['min_world_m'])*1000,r['world_a'],r['world_b']) for r in csv.DictReader(f) if int(r['index'])<=rr[-1][0]]
    idx=np.unique(np.r_[np.arange(0,len(rr),16),np.arange(len(rr)-300,len(rr)),len(rr)-1])
    rows=[[k,t,actual,ref,fcl[k][1],fcl[k][2],fcl[k][3]] for k,t,actual,ref in (rr[i] for i in idx)]
    data=np.array([r[:5] for r in rows])
    fig,(a,b)=plt.subplots(1,2,figsize=(10,4.9))
    for ax,slim in ((a,data),(b,data[data[:,1]>41.3])):
        ax.plot(slim[:,1],slim[:,3],color=BLUE,label='Reference, same carton pose')
        ax.plot(slim[:,1],slim[:,2],color=ORANGE,label='Actual feedback')
        ax.axhline(0,color=GREY,lw=.7);ax.set_xlabel('simulation clock (s)');ax.set_ylabel('Link8–carton gap (mm)')
    a.legend(fontsize=8);b.scatter(data[-1,1],data[-1,2],color=MAROON,s=24,zorder=4);b.set_title('Last 4.6 s')
    save(fig,'F3_pair_distance','Link8 approached the carton faster than its reference','Actual feedback replay and reference FK   •   convex mesh-to-box distance at the same measured carton pose',
         ['formal_step','sim_s','actual_pair_mm','reference_pair_mm','native_FCL_world_min_mm','native_nearest_a','native_nearest_b'],rows,[src,native],__file__)
def shapes():
    src=D/'collision_analysis/terminal_geometry.npz';timeline=D/'collision_analysis/pair_distance_timeline.csv'
    with np.load(src) as z:dat={k:z[k].copy() for k in z}
    with timeline.open() as f:
        last=[r for r in csv.DictReader(f) if int(r['step'])>=22834]
    fig,axes=plt.subplots(1,3,figsize=(12.0,5.1),gridspec_kw={'width_ratios':[1.1,1.1,.73]})
    vals=[];center=1000*dat['stop_contact_world']
    for a,k,r in zip(axes[:2],('before','at_stop'),last):
        for part,color in [('carton',GREY),('reference',BLUE),('actual',ORANGE)]:
            p=1000*dat[k+'_'+part+'_vertices']-center
            xz=p[:,[0,2]];poly=outline(xz)
            a.plot(*poly.T,color=color,lw=1.4,label=part)
            for j,v in enumerate(poly):vals.append([k,part,j,*v,''])
        wi=dat[k+'_reference_witness']*1000-center
        a.plot(wi[:,0],wi[:,2],':',color=BLUE)
        for j,v in enumerate(wi):vals.append([k,'ref_witness',j,v[0],v[2],''])
        a.set(xlabel='world x offset (mm)',ylabel='world z offset (mm)');a.set_aspect('equal',adjustable='box');a.set_title(f"Step {r['step']}")
        if k=='at_stop':a.scatter(0,0,marker='x',lw=1.6,color=MAROON,zorder=4);vals.append([k,'contact',0,0.,0.,''])
    axes[0].legend(fontsize=7)
    gaps=[1e6*float(r['actual_pair_m']) for r in last];axes[2].bar(['previous','stop'],gaps,color=[TEAL,MAROON]);axes[2].axhline(0,color=GREY,lw=.7);axes[2].set_ylabel('signed 3D surface gap (µm)');axes[2].set_title('Micrometer scale')
    for r,g in zip(last,gaps):vals.append([r['step'],'3D surface gap','','','',g])
    save(fig,'F4_contact_geometry','Measured and planned Link8 at the last two physical steps','Projected x–z silhouettes relative to the contact point   •   right panel uses the three-dimensional signed distance',
         ['state','object','vertex','world_x_offset_mm','world_z_offset_mm','pair_gap_um'],vals,[src,timeline],__file__)
if __name__=='__main__':curve();shapes()
