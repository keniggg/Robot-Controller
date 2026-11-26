"""Compose the byte-identical held stages and the only changed transfer; verify C2 and rate caps analytically."""
from design_core import *
def law(u):return u**3*(10+u*(-15+6*u))
def arrays(s):
    a=np.asarray(s['from_q']);b=np.asarray(s['to_q']);delta=b-a
    n=s['count'];T=n*.002;u=np.arange(n)/n
    return (a+law(u)[:,None]*delta,(30*u**2*(1-u)**2/T)[:,None]*delta,(60*u*(1-u)*(1-2*u)/T**2)[:,None]*delta,((60-360*u+360*u**2)/T**3)[:,None]*delta)
def main():
    old,phase,t,E,st,A,B=data();prop=read(D/'candidate_paths/spatial_legs.json')
    jerk=read(D/'configs/design_jerk.json')['max_common_reference_jerk_rad_s3'];limits=read(OLD/'plans/native_formal_reference.json')['limits']
    vc,ac=np.array(limits['arm_velocity_rad_s']),np.array(limits['arm_acceleration_rad_s2'])
    oldseg=read(BASE/'segments.json');lo=prop['original_move_B_start_index'];hi=prop['original_move_B_end_exclusive']
    native=read(D/'candidate_paths/native_waypoints/geometric_plan_readback.json')
    assert read(D/'candidate_paths/native_waypoints/isolation_result.json')['passed']
    result={};rate_csv=[];frame_csv=[]
    for k,c in prop['candidates'].items():
        seq=np.asarray(c['waypoints_q8']);start=lo;parts=[];segments=[];minT=[]
        native_rows=[r for r in native['results'] if r['role']==k]
        if k!='C':assert len(native_rows)==len(seq)-1
        for i,(a,b,priorN) in enumerate(zip(seq,seq[1:],c['duration_steps'])):
            td=(60*np.max(abs(b[:6]-a[:6]))/jerk)**(1/3);rp=(native_rows[i]['trajectory'][-1]['time_from_start_sec'] if k!='C' and native_rows[i]['solved'] else 0)
            n=max(priorN,int(np.ceil(max(td,rp)/.002-1e-10)))
            if k=='C':assert n==2*(hi-lo)
            seg=dict(phase='move_'+k+str(i),begin_index=start,count=n,T=n*.002,from_q=a[:6].tolist(),to_q=b[:6].tolist())
            arm=arrays(seg)[0];q8=np.column_stack([arm,np.tile(a[6:],(n,1))]);q8[0]=a
            parts.append(q8);segments.append(seg);minT.append(dict(leg=i,native_min_s=rp,jerk_requirement_s=td,initial_n=priorN,final_n=n))
            start+=n
        changed=np.vstack(parts);ref=np.vstack([old[:lo],changed,old[hi:]]);q=ref[:,:6];n=len(q)
        labels=np.concatenate((phase[:lo],*[np.repeat(x['phase'],x['count']) for x in segments],phase[hi:]))
        clock=np.arange(n)*.002;v=np.zeros_like(ref);acc=np.zeros_like(ref);j=np.zeros_like(ref)
        timeline=oldseg[:-1]+segments
        assert np.array_equal(ref[0],st['ctrl']) and np.all(ref[:,6:]==st['ctrl'][6:])
        assert ref[:lo].tobytes()==old[:lo].tobytes() and ref[start:].tobytes()==old[hi:].tobytes()
        assert np.array_equal(labels[:lo],phase[:lo]) and np.array_equal(labels[start:],phase[hi:]) and np.all(clock[:lo]==t[:lo])
        assert np.array_equal(ref[lo],np.r_[A,[-.025,.025]]) and np.array_equal(ref[start],np.r_[B,[-.025,.025]])
        assert all(np.all(ref[x['begin_index']]==np.r_[x['from_q'],[-.025,.025]]) and np.all(ref[x['begin_index']+x['count']]==np.r_[x['to_q'],[-.025,.025]]) for x in timeline)
        for seg in timeline:
            a=np.asarray(seg['from_q']);b=np.asarray(seg['to_q']);delta=b-a;T=seg['T'];left=seg['begin_index'];right=left+seg['count'];sl=slice(left,right)
            qc,dv,da,dj=arrays(seg)
            assert np.allclose(q[sl],qc,atol=3e-15,rtol=0)
            v[sl,:6]=dv;acc[sl,:6]=da;j[sl,:6]=dj
            vmax=1.875*abs(delta)/T;amax=(10/np.sqrt(3))*abs(delta)/T**2;jmax=60*abs(delta)/T**3
            assert np.all(vmax<=vc+1e-13) and np.all(amax<=ac+1e-13) and np.all(jmax<=jerk+1e-13)
            for axis in range(6):rate_csv.append(dict(candidate=k,phase=seg['phase'],joint=axis+1,dt_s=.002,begin_index=left,end_index_inclusive=right,T_s=T,vmax_rad_s=vmax[axis],native_v_limit_rad_s=vc[axis],amax_rad_s2=amax[axis],native_a_limit_rad_s2=ac[axis],jerkmax_rad_s3=jmax[axis],research_jerk_limit_rad_s3=jerk,minimum_q=min(a[axis],b[axis]),maximum_q=max(a[axis],b[axis])))
        tdir=D/'candidate_paths'/k;tdir.mkdir(exist_ok=False)
        path=tdir/'trajectory.npz'
        with path.open('xb') as f:np.savez_compressed(f,ref=ref,phase=labels,t_s=clock,v_ref=v,a_ref=acc,jerk_ref=j)
        hphase=np.flatnonzero(phase=='hold_B');assert len(hphase)==len(ref)-start==667
        rec=dict(c,leg_global_index=[dict(leg=i,begin_index=s['begin_index'],end_index_inclusive=s['begin_index']+s['count'],position_samples_including_shared_end=s['count']+1,endpoint_derivatives=dict(velocity=0,acceleration=0)) for i,s in enumerate(segments)],start_index=lo,end_index=start,trajectory_path=str(path.relative_to(D)),trajectory_sha256=sha(path),reference_npz_field='ref',whole_reference_rows=n,whole_reference_duration_s=float(clock[-1]),path_time_s=(start-lo)*.002,prefix_bytes_equal=True,prefix_rows=lo,prefix_phase_equal=True,suffix_bytes_equal=True,suffix_rows=len(old)-hi,suffix_phase='hold_B',durations_s=[s['T'] for s in segments],duration_steps=[s['count'] for s in segments],timing_bounds=minT,transfer_arc_length_rad=sum(np.linalg.norm(a[:6]-b[:6]) for a,b in zip(seq,seq[1:])),whole_arc_length_rad=float(np.linalg.norm(np.diff(q,axis=0),axis=1).sum()),new_leg_native_receipts=native_rows,all_platform_rate_checks_pass=True,jerk_right_hand_at_internal_knots=True)
        if k=='C':
            aligned=np.array_equal(changed[::2],old[lo:hi]); assert aligned
            rec.update(original_rows_every_second_output_exactly_equal=aligned,shared_geometric_witness_parent_row=33952,shared_geometric_witness_new_row=lo+2*(33952-lo))
        result[k]=rec
        for s in timeline:frame_csv.append(dict(candidate=k,segment=s['phase'],start=s['begin_index'],end_including_shared_knot=s['begin_index']+s['count'],n=s['count'],duration_s=s['T'],from_q=s['from_q'],to_q=s['to_q']))
    save(D/'candidate_paths/legs.json',dict(schema=1,candidates=result,old_reference=sha(BASE/'offline_reference.npz'),formula=prop['formula'],array_contract='ref[N,8], phase[N], t_s[N], v_ref/a_ref/jerk_ref[N,8]. Derivatives are analytic; jerk at knot is right-side. Shared endpoint belongs to the following labeled stage.'))
    csv_write(D/'results/design_analytic_limits.csv',rate_csv);csv_write(D/'results/design_segment_indices.csv',frame_csv)
    print([(k,v['whole_reference_rows'],v['durations_s']) for k,v in result.items()])
if __name__=='__main__':main()