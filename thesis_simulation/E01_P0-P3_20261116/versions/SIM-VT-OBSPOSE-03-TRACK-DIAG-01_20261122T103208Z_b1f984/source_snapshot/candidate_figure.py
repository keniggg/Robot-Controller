"""Plot continuous nominal bounds separately from concrete historical-vector mesh counterexamples."""
import json
from thesis_figures import D,save,table,plt,np,TEAL,BLUE,ORANGE,GREY,MAROON

def main():
    base=D/'candidate_trajectories'
    files=[base/'nominal/all_nominal.json',base/'envelope/yaw_refinement.json',base/'convex_all_route.json',base/'error_bounds.json']
    nominal,refined,routes,bounds=[json.loads(p.read_text()) for p in files]
    labels=['ORIG','SLOW','VIA_PITCH','VIA_YAW']
    yi=np.arange(4)
    data={r['candidate']:r for r in routes}
    lower=np.array([1000*(refined['nominal_global_world_lower'] if k=='VIA_YAW' else nominal[k]['world_lower']) for k in labels])
    witness=np.array([1000*data[k]['empirical_perturbed_min_m'] for k in labels])
    names=['empirical vectors','one joint at a time','joint box']
    cost=np.array([bounds[k]*1000 for k in ['empirical_max_displacement_m','single_axis_displacement_m','joint_box_displacement_m']])
    target=bounds['carton_displacement_bound_m']*1000
    comparison=base/'candidate_comparison.csv'
    files.append(comparison)
    by_id={row['candidate']:row for row in table(comparison)}
    keys=['empirical_lower_mm','individual_lower_mm','joint_box_lower_mm']
    worst=np.array([[float(by_id[k][key]) for key in keys] for k in labels])
    fingers=lower[0]-target-cost[0]-worst[0,0]
    assert np.allclose(worst,lower[:,None]-cost[None,:]-target-fingers,rtol=0,atol=1e-10)
    fig,(a,b,c)=plt.subplots(1,3,figsize=(13.2,5.4),gridspec_kw={'width_ratios':[.91,1.40,1.11]})
    bars=a.barh(yi,lower,color=TEAL,height=.55)
    a.set_xlim(0,3.35);a.bar_label(bars,fmt='%.3f',padding=3,fontsize=8);a.set_yticks(yi,['Original','1.35× time','Via pitch','Via yaw']);a.set_title('Nominal path');a.set_xlabel('world clearance lower bound (mm)')
    for j,col in enumerate([BLUE,GREY,ORANGE]):
        b.barh(yi+(j-1)*.22,worst[:,j],height=.2,color=col,label=names[j])
    b.set_xlim(-19,.5);b.set_title('With tracking uncertainty');b.set_xlabel('world clearance lower bound (mm)');b.legend(loc='lower center',fontsize=7,ncol=2,frameon=False)
    bars=c.barh(yi,witness,color=MAROON,height=.55);c.set_xlim(-6.8,.2);c.bar_label(bars,fmt='%.2f',padding=3,fontsize=8);c.set_title('Static collision witnesses');c.set_xlabel('Link8–carton signed gap (mm)')
    for ax in (a,b,c):
        ax.set_ylim(4.12,-.55);ax.axvline(0,color=GREY,lw=.7)
    for ax in (b,c):ax.set_yticks(yi,['']*4)
    rows=[[k,lower[i],target,fingers,*cost,*worst[i],witness[i],data[k]['empirical_probes'],data[k]['sampled_counterexamples']] for i,k in enumerate(labels)]
    save(fig,'F6_candidate_margins','Candidate margins on four paths to the same observation poses',
         'Simulation-free candidate analysis   •   negative lower bounds do not establish penetration; right panel shows actual static mesh overlap under sampled archived errors',
         ['route','nominal_world_continuous_lower_mm','target_drift_bound_mm','finger_baseline_bound_mm','empirical_displacement_mm','single_axis_displacement_mm','joint_box_displacement_mm','world_lower_empirical_mm','world_lower_single_mm','world_lower_box_mm','sampled_signed_pair_min_mm','error_probes','overlapping_probes'],rows,files,__file__)
if __name__=='__main__':main()
