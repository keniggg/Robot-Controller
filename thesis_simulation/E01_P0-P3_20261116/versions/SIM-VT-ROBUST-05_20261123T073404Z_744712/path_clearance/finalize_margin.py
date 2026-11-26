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
    fitted={};report=[];finger10=0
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
                aggregate=[]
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
                    assert np.max(prev[loc]-dd)<1e-9
                    out=prev.copy()
                    # Every candidate is a valid distance-minus-rigid-motion bound. The
                    # search only affects tightness; taking their maximum stays conservative.
                    for l in range(-2,3):
                        nearest=np.clip(np.searchsorted(anchors_idx,idx)+l,0,len(ids)-1)
                        off=np.abs(q8-mu['q8'][ids[nearest]])
                        out=np.maximum(out,dd[nearest]-bounds(off[:,6:],off[:,:6]@rad)-reserve)
                    # Query results from the selected primary stress stream are available
                    # at every mapped local index; other schedules retain their bracketing.
                    if tag=='OBSPOSE03' and (mode=='restart' or (mode=='source_clock' and i==0)):
                        complete=[]
                        for data in [nr,pr]:
                            m=(data['stage']==seg)&(data['variant']==variant)
                            complete.append(np.column_stack((data['row'][m],data['distances_m'][m])))
                        complete=np.vstack(complete);complete=complete[np.argsort(complete[:,0])]
                        assert np.array_equal(complete[:,0],idx)
                        vals=complete[:,1:]
                        assert np.max(out-vals)<1e-8
                        out=np.maximum(out,vals-reserve);upper_min=vals.min(axis=0)
                        source='all mapped nodes exact'
                    else:
                        upper_min=dd.min(axis=0);source='selected native witnesses'
                    worst=out.min(axis=1);aggregate.append(worst)
                    assert np.max(out[loc]-dd)<1e-8 and np.all(out.min(axis=0)<=upper_min+1e-8), (tag,seg,mode,variant,np.max(out[loc]-dd,axis=0),(out.min(axis=0)-upper_min),np.unravel_index(np.argmax(out[loc]-dd),dd.shape))
                    for col,field in enumerate(FIELDS):
                        at=int(np.argmin(out[:,col]))
                        report.append(dict(stream=tag,physical_group=str(z['source_group_id']),mapping=mode,segment=seg,variant=variant,field=field,points=len(h),
                          lower_over_grid_mm=float(np.min(out[:,col])*1000),upper_on_grid_minimum_mm=float(upper_min[col]*1000),upper_source=source,lower_path_row=int(idx[at]),
                          lower_historical_local_step=int(h[at]+1),lower_historical_source_step=int(z['source_step'][h[at]]),
                          old_nonpositive_lower_rows=int(np.sum(prev[:,col]<=0)),unresolved_nonpositive_rows=int(np.sum(out[:,col]<=0)),unique_witnesses=len(np.unique(ids))))
                fitted[name]=np.column_stack((idx,h+1,*aggregate))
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
              path_row_of_lower=w['lower_path_row'],source_of_upper=wu['stream'],mapping_of_upper=wu['mapping'],
              mapped_rows=sum(r['points'] for r in same),unresolved_rows=sum(r['unresolved_nonpositive_rows'] for r in same),
              native_overlap_rows_in_batches=0,actual_dynamic_clearance_m=None))
    table(P/'four_segments_summary.csv',rs)
    save(P/'static_results.json',{'dataset':'fixed Method B plus transplanted archived synchronous errors; pointwise offline with a static target',
      'nominal_rows':len(nominal),'primary_exact_pairs':sum(r['steps'] for r in direct if r['field']=='world'),
      'primary_new_queries':pc['raw_queries'],'registered_queries':nc['raw_queries'],'multisource_unique_queries':mc['raw_queries'],
      'total_native_queries':sum(x['raw_queries'] for x in (pc,nc,mc)),'actual_query_wall_sec':[nt,pt,mt],
      'mapped_stream_segment_clock_cases':len(fitted),'mapped_rows':sum(len(a) for a in fitted.values()),'registered_input_streams':len({x['stream'] for x in report}),
      'observed_overlap_rows':sum(x['contacts'] for x in [pc,nc,mc]),'nonpositive_bounds_after_refinement':sum(r['unresolved_rows'] for r in rs if r['field']=='world'),
      'all_fields_minimum_brackets_mm':{seg:[min(r['all_mapped_8axis_grid_lower_mm'] for r in rs if r['segment']==seg),min(r['all_mapped_8axis_grid_upper_mm'] for r in rs if r['segment']==seg)] for seg in SEG},
      'integrations':0,'command_writes':0,'B_dynamic_feedback_rows':0,'dynamic_admission':'BLOCKED'})
    print(read(P/'static_results.json'))
if __name__=='__main__':main()
