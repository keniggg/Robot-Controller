"""Finite replacements and local derivatives in the frozen collision geometry."""
from thesis_figures import D,save,table,plt,np,TEAL,BLUE,ORANGE,GREY
def main():
    p=D/'sensitivity/final_joint_effects.csv';mixed=D/'sensitivity/final_mixed_states.csv';c=D/'sensitivity/joint_summary.json'
    rr=table(p);mm=table(mixed)
    figs,(a,b)=plt.subplots(1,2,figsize=(10,5))
    j=np.arange(1,7)
    size=[1000*float(r['delta_restore_m']) for r in rr]
    share=[-1000*float(r['marginal_shapley_ref_to_actual_m']) for r in rr]
    a.bar(j-.18,size,.36,color=TEAL,label='restore one joint')
    a.bar(j+.18,share,.36,color=BLUE,label='order-averaged clearance loss')
    a.set(xlabel='joint',ylabel='gap change (mm)',xticks=j);a.legend(fontsize=7)
    a.axhline(0,color=GREY,lw=.8)
    labels=['ref / ref','actual / ref','ref / actual','actual / actual'];values=[float(r['distance_m'])*1000 for r in mm]
    bars=b.bar(j[:4],values,color=[BLUE,ORANGE,BLUE,ORANGE]);b.axhline(0,color=GREY,lw=.8);b.set_ylabel('signed Link8–carton gap (mm)');b.set_xlabel('arm / fingers at same carton pose')
    b.set_xticks(j[:4],labels,rotation=15,ha='right');b.set_ylim(-.95,8.1)
    b.bar_label(bars,labels=['%.3f'%v if v>=0 else '%.4f'%v for v in values],fontsize=7,padding=3)
    rows=[['joint',r['joint'],v,z,float(r['derivative_m_per_rad']),''] for r,v,z in zip(rr,size,share)]
    rows.extend([['mixed',label,'','','',v] for label,v in zip(labels,values)])
    save(figs,'F5_joint_sensitivity','Joint error and terminal clearance','Counterfactual static geometry   •   same carton pose   •   order averaging covers all 64 measured/reference arm combinations',
         ['analysis','joint_or_case','leave_one_out_recovered_mm','order_averaged_loss_mm','local_derivative_m_per_rad','joint_state_signed_gap_mm'],rows,[p,mixed,c],__file__)
if __name__=='__main__':main()
