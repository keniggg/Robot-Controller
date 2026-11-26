"""Refine historical point queries using the actual bound native planning geometry."""
from collections import defaultdict
import numpy as np
from historical_margin import *

def load_native(tag,kind):
    dest=P/tag
    receipt=read(dest/'isolation_result.json')
    inputs=P/('static_'+kind+'_inputs.npz')
    counts=read(dest/'counts.json')
    assert receipt['passed'] and not receipt['boundary_attempts'] and not receipt['source_changed']
    assert counts['original_source_sha256']==sha(inputs) and counts['physics_steps']==counts['motion_dispatches']==0
    a=np.load(dest/'actual_fcl.npz');inp=np.load(inputs)
    assert all(np.array_equal(a[k],inp[k]) for k in inp.files)
    assert a['bounds'].all() and len(a['q8'])==counts['raw_queries'] and np.array_equal(a['field_names'],FIELDS)
    return {k:a[k] for k in a.files},counts,receipt['wall_sec']
def pretty(x):return ' / '.join('%.4f'%v for v in x)
def signed_change(x):return float(np.max(np.abs(x)))
def main():
    full=read(P/'margin_sources.json'); rad=np.asarray(full['arm_lever_m']);reserve=full['reserve_m']
    rawpath=np.load(checked(T,'candidate_paths/B/trajectory.npz'));ref=rawpath['ref']
    nominal=np.load(P/'nominal_all_nodes.npz')['distance_m']
    nr,nc,nt=load_native('native_registered','registered')
    pr,pc,pt=load_native('native_primary_resume01','primary')
    mu,mc,mt=load_native('native_multisource','multisource')
    assert nc['contacts']==pc['contacts']==mc['contacts']==0
    batches=read(P/'tail_batch_plan.json')['batches'];part_data=[];part_counts=[];part_time=[];complete=[]
    all_tail=np.load(P/'static_tail_inputs.npz')['q8'];unique_ids=[]
    for b in batches:
        result,ct,sec=load_native(b['directory'],b['kind'])
        assert len(result['row'])==b['n'] and np.array_equal(result['q8'],all_tail[result['row']])
        part_data.append(result);part_counts.append(ct);part_time.append(sec);unique_ids.append(result['row'])
        complete.append(dict(directory=b['directory'],queries=ct['raw_queries'],wall_sec=sec))
    assert np.array_equal(np.sort(np.concatenate(unique_ids)),np.arange(len(all_tail)))
    ec={key:sum(c[key] for c in part_counts) for key in ('raw_queries','contacts','out_of_limits')};et=sum(part_time)
    complete=[dict(directory=name,queries=count['raw_queries'],wall_sec=sec) for name,count,sec in [('native_registered',nc,nt),('native_primary_resume01',pc,pt),('native_multisource',mc,mt)]]+complete
    all_native=[nr,pr,mu]+part_data
    lookup={}
    for native in all_native:
        for q,dist in zip(native['q8'],native['distances_m']):
            key=q.tobytes()
            if key in lookup:assert np.array_equal(lookup[key],dist)
            else:lookup[key]=dist
    invalid_anchor_transfer=[]; prior_direct_excess=[]; first_nonpositive=0; direct_count=0; evidence_shapes={}
    direct=[];p1=np.load(D/'raw_index/OBSPOSE03.npz');emp=p1['e8']
    for seg,(i,k) in SEG.items():
        m=min(len(emp),k-i);idx=np.arange(1,m+1); distances=[]; which=[]
        for variant in ('arm_only','arm_and_fingers'):
            cols=['row','old_formal_local_step','distances_m','q8','pairs']
            sample={}
            for col in cols:
                sample[col]=np.concatenate([a[col][(a['stage']==seg)&(a['variant']==variant)] for a in [nr,pr]])
            order=np.argsort(sample['old_formal_local_step'])
            assert np.array_equal(sample['old_formal_local_step'][order],idx)
            assert np.array_equal(sample['row'][order],i+idx)
            e=emp[idx-1].copy()
            if variant=='arm_only':e[:,6:]=0
            assert np.array_equal(sample['q8'][order],ref[i+idx]+e)
            distances.append(sample['distances_m'][order])
            which.append(sample['pairs'][order])
        am,both=distances;diff=both-am
        for c,field in enumerate(FIELDS):
            at=int(np.argmin(both[:,c]));who=which[1][at,min(c,1)] if c<2 else field
            direct.append(dict(segment=seg,field=field,steps=m,expected_segment_steps=k-i,first_path_row=i+1,last_path_row=i+m,
             arm_only_min_mm=float(am[:,c].min()*1000),with_fingers_min_mm=float(both[at,c]*1000),mm_at_same_nominal_row=float(nominal[i+idx[at],c]*1000),
             path_row_at_min=int(i+idx[at]),old_local_step_at_min=int(idx[at]),critical_pair=who,
             min_signed_finger_effect_um=float(np.min(diff[:,c])*1e6),max_signed_finger_effect_um=float(np.max(diff[:,c])*1e6),overlaps=int(np.sum(both[:,c]<=0))))
    table(P/'primary_paired_exact.csv',direct)
    ixmap=defaultdict(list)
    witness_records=rows(P/'multisource_witness_index.csv')
    for w in witness_records:
        key=tuple(w[k] for k in ['stream','segment','mapping','variant'])
        ixmap[key].append((int(w['path_row']),int(w['q_index'])))
    lower=np.asarray(full['signed_arm_box']['min']);upper=np.asarray(full['signed_arm_box']['max'])
    fixed=read(checked(A,'certificate_binding/coverage.json'))['fixed_finger_box_mm']
    fixed=.001*np.array([fixed[f] for f in FIELDS])
    fitted={};report=[];paired_finger_effects=[]
    read_threshold=read(P/'tail_protocol.json')['fixed_trigger_m']
    prerefine=np.load(P/'stepwise_transfer.npz')
    for p in sorted((D/'raw_index').glob('*.npz')):
        tag=p.stem;z=np.load(p);e=z['e8'];n=len(e)
        for seg,(i,k) in SEG.items():
            for mode in ('source_clock','restart','align_end'):
                idx,h=spans(n,i,k,mode)
                if not len(idx):continue
                name=tag+'_'+seg+'_'+mode
                d=e[h];arm_cost=np.abs(d[:,:6])@rad
                outside=np.abs(d[:,:6]-np.clip(d[:,:6],lower,upper))@rad
                aggregate=[]; paired_fields=[]
                for variant in ('arm_only','arm_and_fingers'):
                    fund=d.copy()
                    if variant=='arm_only':fund[:,6:]=0.
                    q8=ref[idx]+fund
                    prev=np.maximum(nominal[idx]-bounds(fund[:,6:],arm_cost),fixed-bounds(fund[:,6:],outside))-reserve
                    originals=prerefine[name][:,2+int(variant=='arm_and_fingers')]
                    assert np.max(abs(prev.min(axis=1)-originals))<3e-14
                    anchors=sorted(ixmap[tag,seg,mode,variant])
                    anchors_idx,ids=np.array(anchors,dtype=int).T
                    loc=np.searchsorted(idx,anchors_idx)
                    assert np.array_equal(q8[loc],mu['q8'][ids])
                    dd=mu['distances_m'][ids]
                    assert np.all(np.isfinite(dd))
                    # Direct point evaluations replace conservative gap estimates wherever queried.
                    # Do not extend distances from nearby registered witnesses across an interval.
                    known=np.fromiter((q.tobytes() in lookup for q in q8),dtype=bool,count=len(q8))
                    vals=np.array([lookup[q.tobytes()] for q in q8[known]])
                    which=np.flatnonzero(known)
                    native_fields=np.full((len(q8),len(FIELDS)),np.nan);native_fields[known]=vals;paired_fields.append(native_fields)
                    out=prev.copy();out[known]=vals-reserve
                    assert np.all(known[(np.min(prerefine[name][:,2:],axis=1)<=read_threshold)])
                    assert np.all(known[loc])
                    actual_max_excess=prev[known]-vals
                    if np.max(actual_max_excess)>1e-8:
                        kx,fx=np.unravel_index(np.argmax(actual_max_excess),actual_max_excess.shape)
                        prior_direct_excess.append(dict(stream=tag,phase=seg,mapping=mode,variant=variant,field=FIELDS[fx],
                            path_row=int(idx[which[kx]]),prior_lower_mm=float(prev[which[kx],fx]*1000),actual_mm=float(vals[kx,fx]*1000),
                            count=int(np.sum(actual_max_excess>1e-8)),max_excess_um=float(actual_max_excess[kx,fx]*1e6)))
                    upper_min=vals.min(axis=0);source='all mapped nodes directly queried' if known.all() else 'minimum over directly queried subset'
                    worst=out.min(axis=1);aggregate.append(worst)
                    first_nonpositive+=int(np.sum((prev[:,0]<=0)&(variant=='arm_and_fingers')))
                    direct_count+=int(known.sum())
                    assert np.max(out[loc]-dd)<1e-8 and np.all(out.min(axis=0)<=upper_min+1e-8)
                    if tag=='CONTACT_COOBS' and seg=='B_hold' and mode=='align_end' and variant=='arm_and_fingers':
                        near_test=prev[loc].copy()
                        for offset in range(-2,3):
                            near=np.clip(np.arange(len(loc))+offset,0,len(loc)-1)
                            diffq=np.abs(q8[loc]-q8[loc[near]])
                            estimate=dd[near]-bounds(diffq[:,6:],diffq[:,:6]@rad)-reserve
                            wrong=np.argwhere(estimate-dd>1e-8)
                            for ia,field in wrong:
                                invalid_anchor_transfer.append(dict(stream=tag,segment=seg,mapping=mode,variant=variant,
                                   target_path_row=int(anchors_idx[ia]),anchor_path_row=int(anchors_idx[near[ia]]),q8_target_id=int(ids[ia]),
                                   q8_anchor_id=int(ids[near[ia]]),field=FIELDS[field],estimated_lower_mm=float(estimate[ia,field]*1000),
                                   native_readback_mm=float(dd[ia,field]*1000),excess_um=float((estimate[ia,field]-dd[ia,field])*1e6)))
                    for col,field in enumerate(FIELDS):
                        at=int(np.argmin(out[:,col]))
                        report.append(dict(stream=tag,physical_group=str(z['source_group_id']),mapping=mode,segment=seg,variant=variant,field=field,points=len(h),
                          lower_over_grid_mm=float(np.min(out[:,col])*1000),upper_on_grid_minimum_mm=float(upper_min[col]*1000),upper_source=source,upper_path_row=int(idx[which[np.argmin(vals[:,col])]]),upper_old_local_step=int(h[which[np.argmin(vals[:,col])]]+1),lower_path_row=int(idx[at]),
                          lower_historical_local_step=int(h[at]+1),lower_historical_source_step=int(z['source_step'][h[at]]),
                          old_nonpositive_lower_rows=int(np.sum(prev[:,col]<=0)),unresolved_nonpositive_rows=int(np.sum(out[:,col]<=0)),unique_witnesses=len(np.unique(ids)),direct_points=int(known.sum()),indirect_points=int((~known).sum())))
                paired=paired_fields[1]-paired_fields[0]
                both_known=np.isfinite(paired[:,0])
                for col,field in enumerate(FIELDS):
                    delta=paired[:,col]
                    mi=int(np.nanargmin(delta));ma=int(np.nanargmax(delta))
                    paired_finger_effects.append(dict(stream=tag,physical_group=str(z['source_group_id']),mapping=mode,segment=seg,field=field,paired_mapped_rows=int(both_known.sum()),
                          delta_min_mm=float(delta[mi]*1000),delta_max_mm=float(delta[ma]*1000),min_path_row=int(idx[mi]),max_path_row=int(idx[ma]),
                          min_history_step=int(h[mi]+1),max_history_step=int(h[ma]+1),left_at_min_mm=float(d[mi,6]*1000),right_at_min_mm=float(d[mi,7]*1000),
                          left_at_max_mm=float(d[ma,6]*1000),right_at_max_mm=float(d[ma,7]*1000)))
                fitted[name]=np.column_stack((idx,h+1,*aggregate))
    table(P/'paired_multisource_finger_effects.csv',paired_finger_effects)
    assert invalid_anchor_transfer
    table(P/'discarded_witness_extrapolation.csv',invalid_anchor_transfer)
    save(P/'original_bound_vs_native_audit.json',{'positive_tolerance_m':1e-8,'violations':prior_direct_excess,'direct_mapped_variant_rows':direct_count})
    np.savez_compressed(P/'stepwise_refined.npz',**fitted)
    table(P/'refined_all_stream_bounds.csv',report)
    nom=rows(P/'nominal_segment_minima.csv'); rs=[]
    for seg in SEG:
        for col,f in enumerate(FIELDS):
            nom_r=next(r for r in nom if r['segment']==seg and r['field']==f)
            primary=next(r for r in direct if r['segment']==seg and r['field']==f)
            same=[r for r in report if r['field']==f and r['segment']==seg and r['variant']=='arm_and_fingers']
            w=min(same,key=lambda r:r['lower_over_grid_mm'])
            wu=min(same,key=lambda r:r['upper_on_grid_minimum_mm'])
            arm=[r for r in report if r['field']==f and r['segment']==seg and r['variant']=='arm_only']
            rs.append(dict(segment=seg,field=f,nominal_grid_min_mm=float(nom_r['minimum_nominal_grid_mm']),
              OBSPOSE03_exact_6axis_min_mm=primary['arm_only_min_mm'],OBSPOSE03_exact_8axis_min_mm=primary['with_fingers_min_mm'],
              all_mapped_6axis_grid_lower_mm=min(x['lower_over_grid_mm'] for x in arm),all_mapped_8axis_grid_lower_mm=w['lower_over_grid_mm'],
              all_mapped_8axis_grid_upper_mm=wu['upper_on_grid_minimum_mm'],source_of_lower=w['stream'],mapping_of_lower=w['mapping'],
              path_row_of_lower=w['lower_path_row'],source_of_upper=wu['stream'],mapping_of_upper=wu['mapping'],path_row_of_upper=wu['upper_path_row'],historical_step_of_upper=wu['upper_old_local_step'],
              mapped_rows=sum(r['points'] for r in same),unresolved_rows=sum(r['unresolved_nonpositive_rows'] for r in same),
              mapped_8axis_rows_directly_queried=sum(r['direct_points'] for r in same),native_overlap_rows_in_batches=sum(c['contacts'] for c in [pc,nc,mc,ec]),actual_dynamic_clearance_m=None))
    table(P/'four_segments_summary.csv',rs)
    save(P/'static_results.json',{'dataset':'fixed Method B plus transplanted archived synchronous errors; pointwise offline with a static target',
      'nominal_rows':len(nominal),'primary_exact_pairs':sum(r['steps'] for r in direct if r['field']=='world'),
      'primary_new_queries':pc['raw_queries'],'registered_queries':nc['raw_queries'],'multisource_unique_queries':mc['raw_queries'],
      'additional_low_bound_static_queries':ec['raw_queries'],'total_native_queries':sum(x['raw_queries'] for x in (pc,nc,mc,ec)),'actual_query_wall_sec':[nt,pt,mt,et],
      'mapped_stream_segment_clock_cases':len(fitted),'mapped_rows':sum(len(a) for a in fitted.values()),'registered_input_streams':len({x['stream'] for x in report}),
      'observed_overlap_rows':sum(x['contacts'] for x in [pc,nc,mc,ec]),'detected_prior_bound_inconsistency_groups':len(prior_direct_excess),'first_nonpositive_grid_rows':first_nonpositive,'checked_variant_mapped_rows':direct_count,'nonpositive_bounds_after_refinement':sum(r['unresolved_rows'] for r in rs if r['field']=='world'),
      'all_fields_minimum_brackets_mm':{seg:[min(r['all_mapped_8axis_grid_lower_mm'] for r in rs if r['segment']==seg),min(r['all_mapped_8axis_grid_upper_mm'] for r in rs if r['segment']==seg)] for seg in SEG},
      'completed_batch_dirs':complete,'incomplete_batch_dirs_excluded':[{'directory':'native_primary','reason':'prior pause then host reboot; no complete receipt'},{'directory':'native_weak_tail','reason':'original monolithic process exit 143 without complete receipt; all its frozen inputs recovered by indexed batches'}],'integrations':0,'command_writes':0,'B_dynamic_feedback_rows':0,'dynamic_admission':'BLOCKED'})
    print(read(P/'static_results.json'))
if __name__=='__main__':main()
