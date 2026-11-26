"""Standard-library independent readback of online and offline qualification tables."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
from pathlib import Path
from statistics import median


SCORE='results/coobs/'
METHODS=('V1','V2')
ARMS=('M0','M3')


def read(root,rel):
    return json.loads((root/rel).read_bytes())


def rows(root,rel):
    with (root/rel).open(encoding='utf-8-sig',newline='') as f:
        return list(csv.DictReader(f))


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''):
            h.update(b)
    return h.hexdigest()


def boolean(value):
    assert value in ('True','False'), value
    return value=='True'


def iq(x,prefix):
    val=x[prefix+'_iou']
    if not val:
        return None
    a,b,c=tuple(int(x[f'{prefix}_{k}_px']) for k in ('tp','fp','fn'))
    assert min(a,b,c)>=0 and a+b+c>0
    f=a/(a+b+c)
    assert abs(f-float(val))<1e-12
    return f


def verify_clocks(root,record):
    timing=rows(root,SCORE+'online_latency_by_exposure.csv')
    assert len(timing)==record['exposure_count']
    assert len({x['frame_uid'] for x in timing})==len(timing)
    bins=defaultdict(lambda:defaultdict(list))
    for r in timing:
        assert float(r['source_time_s'])<=float(r['delivery_time_s']) and int(r['source_step'])<=int(r['delivery_step'])
        if not boolean(r['postgate_clock_verified']):
            continue
        stamps={k:int(r[k]) for k in (
            'capture_start_ns','capture_end_ns','detector_start_ns','detector_end_ns',
            'tracker_start_ns','tracker_end_ns','M3_start_ns','M3_end_ns',
            'Q1_start_ns','Q1_end_ns','Q2_start_ns','Q2_end_ns',
            'publish_ns','receive_ns','consume_ns','consume_end_ns') if r[k]}
        stages={
            'capture_ms':('capture_start_ns','capture_end_ns'),
            'detector_ms':('detector_start_ns','detector_end_ns'),
            'tracker_ms':('tracker_start_ns','tracker_end_ns'),
            'm3_ms':('M3_start_ns','M3_end_ns'),
            'q1_ms':('Q1_start_ns','Q1_end_ns'),
            'q2_ms':('Q2_start_ns','Q2_end_ns'),
            'capture_to_publish_ms':('capture_start_ns','publish_ns'),
            'publish_to_receive_ms':('publish_ns','receive_ns'),
            'receive_to_consume_ms':('receive_ns','consume_ns'),
            'publish_to_consume_ms':('publish_ns','consume_ns'),
            'capture_to_consume_ms':('capture_start_ns','consume_ns'),
            'capture_to_consume_end_ms':('capture_start_ns','consume_end_ns'),
            'consume_wall_ms':('consume_ns','consume_end_ns'),
        }
        assert stamps['publish_ns'] <= stamps['receive_ns'] <= stamps['consume_ns'] <= stamps['consume_end_ns']
        for key,(start,end) in stages.items():
            if start not in stamps:
                assert end not in stamps and not r[key], key
                continue
            val=(stamps[end]-stamps[start])/1e6
            assert val>=0 and abs(val-float(r[key]))<=1e-10, key
            bins[r['group']][key].append(val)
            bins['all'][key].append(val)
        if r['next_integration_start_ns']:
            value=(int(r['next_integration_start_ns'])-stamps['consume_end_ns'])/1e6
            assert int(r['next_integration_step'])==int(r['source_step'])+1 and value>=0
            assert abs(value-float(r['consumer_to_integration_ms']))<1e-10
            bins[r['group']]['consumer_to_integration_ms'].append(value)
            bins['all']['consumer_to_integration_ms'].append(value)
        else:
            assert not r['next_integration_step'] and not r['consumer_to_integration_ms']
    assert sum(bool(r['next_integration_start_ns']) for r in timing)==record['verified_actual_next_integrations']
    for group, metrics in bins.items():
        for key,data in metrics.items():
            r=record['groups'][group][key]
            ordered=sorted(data)
            assert r['count']==len(data) and abs(r['p50']-median(data))<1e-10 and abs(r['max']-ordered[-1])<1e-10
            for quantile,key in ((.95,'p95'),(.99,'p99')):
                rank=quantile*(len(ordered)-1)
                left=int(rank)
                value=ordered[left]+(ordered[min(left+1,len(ordered)-1)]-ordered[left])*(rank-left)
                assert abs(r[key]-value)<1e-10
    return timing


def verify_science(root):
    summary=read(root,SCORE+'coobservation_summary.json')
    clock=read(root,SCORE+'online_latency_summary.json')
    for name,h in summary['files'].items():
        assert sha(root/SCORE/name)==h,name
    timeline=verify_clocks(root,clock)
    contact_rows=rows(root,SCORE+'contact_exposure_evaluation.csv')
    exposures=rows(root,SCORE+'exposure_evaluation.csv')
    assert len(exposures)==len(timeline)*2 and len(exposures)==len({(x['method'],x['frame_uid']) for x in exposures})
    assert len({x['frame_uid'] for x in contact_rows})==summary['contact_sampled_exposures']
    index={(r['method'],r['frame_uid']):r for r in exposures}
    assert len({x['frame_uid'] for x in exposures if boolean(x['accepted_detector_anchor'])})==summary['legal_anchor_count']
    for r in exposures:
        for arm in ARMS:
            iq(r,arm.lower())
        # Rejection/UNKNOWN is consumed as unavailable metadata, never a usable mask.
        if r['m3_q1_state']!='VALID' or r['m3_q2_state']!='VALID':
            assert r['m3_available_mask_sha256']==''
        if boolean(r['m3_update']):
            assert r['evidence_kind']=='tracker' and boolean(r['actual_tracker_current']) and not boolean(r['accepted_detector_anchor'])
    for method in METHODS:
        x=[r for r in exposures if r['method']==method]
        m=summary['per_method_visual'][method]
        assert len(x)==summary['formal_exposures']
        assert sum(boolean(r['m3_update']) for r in x)==m['m3_updates']
        assert sum(boolean(r['detector_missed_with_positive_added_m3']) for r in x)==m['positive_updates_on_scheduled_detector_miss']
        for arm in ARMS:
            for gate in ('q1','q2'):
                k=f'{arm.lower()}_{gate}_state'
                assert Counter(r[k] or 'MISSING' for r in x)==m['quality_status_counts'][arm][gate.upper()]
    grouped=defaultdict(list)
    for row in rows(root,SCORE+'decision_coobservation.csv'):
        method,arm,uid=row['method'],row['arm'],row['frame_uid']
        x=index[method,uid]
        stage=int(row['step'])
        t=float(row['decision_sim_time_s'])
        received=float(row['tactile_delivery_time_s'])
        sampled=float(row['tactile_source_time_s'])
        assert int(row['frame_step'])<=int(row['frame_delivery_step'])<=stage
        assert int(row['tactile_source_step'])<=int(row['tactile_delivery_step'])<=stage
        assert sampled<=received<=t and 0<=round(t-sampled,12)<=.040
        assert 0<=round(t-float(row['sample_sim_time_s']),12)<=.200
        assert boolean(row['candidate_coobs']) and row['tactile_id'] and (float(row['tactile_left'])>0 or float(row['tactile_right'])>0)
        if arm=='M3':
            assert x['m3_q1_state']==x['m3_q2_state']=='VALID' and x['m3_available_mask_sha256']
            assert int(x['consume_ns'])<=int(row['decision_monotonic_ns'])
        p=iq(x,arm.lower())
        qualified=bool(row['contact_mode_at_decision'] and row['contact_mode_at_exposure'] and p is not None and p>=.50)
        assert boolean(row['qualified_coobs'])==qualified
        grouped[method,arm].append(row)
    for method in METHODS:
        for arm in ARMS:
            for kind in ('candidate_coobs','qualified_coobs'):
                data=[r for r in grouped[method,arm] if boolean(r[kind])]
                d=summary['per_method'][method][arm][kind]
                exposure_ids={r['frame_uid'] for r in data}
                tactile_ids={r['tactile_id'] for r in data}
                assert len(exposure_ids)==d['unique_exposures'] and set(d['exposure_uids'])==exposure_ids
                assert len(tactile_ids)==d['unique_tactile_samples']
                assert abs(sum(float(r['left_hold_s']) for r in data)-d['total_duration_s'])<1e-8
                if data:
                    times=[float(r['sample_sim_time_s']) for r in data]
                    assert abs(max(times)-min(times)-d['first_last_exposure_span_s'])<1e-8
                else:
                    assert d['first_last_exposure_span_s'] is None and d['longest_continuous_s']==0
                bands=[]
                for row in data:
                    t=float(row['decision_sim_time_s'])
                    end=t+float(row['left_hold_s'])
                    idx=int(row['step'])
                    if bands and abs(bands[-1][1]-t)<1e-8 and idx==bands[-1][2]+1:
                        bands[-1][1:]=[end,idx]
                    else:
                        bands.append([t,end,idx])
                longest=max((b-a for a,b,_ in bands),default=0.)
                assert abs(longest-d['longest_continuous_s'])<1e-8
    return dict(summary_status=summary['status'],formal_exposures=len(timeline),method_rows=len(exposures),
                contact_method_rows=len(contact_rows),candidate_pair_rows=sum(map(len,grouped.values())),
                timestamp_recount='integer monotonic intervals and aggregated medians',
                qualification_recount='online decisions, QoS predicates, held intervals, mask counts and causal tactile samples')


def verify_reappearance(root):
    summary=read(root,'results/reappearance/summary.json')
    d='results/reappearance/'
    for name,expected in summary['files'].items():
        assert sha(root/d/name)==expected, name
    exposures=rows(root,d+'stages_by_exposure.csv')
    ids={int(r['frame_id']):r for r in exposures}
    assert len(ids)==len(exposures)==summary['formal_exposures']
    assert sorted(ids)==list(range(len(ids)))
    assert Counter(r['geometry_state'] for r in exposures)==summary['geometry_counts']
    outside=[r for r in exposures if r['geometry_state']=='FULLY_OUT_OF_FRAME']
    assert len(outside)==summary['full_out_exposures']
    assert all(float(r['envelope_in_frame_px2'])==float(r['projected_in_frame_px'])==float(r['visible_gt_px'])==0.
               for r in outside)
    wrong=[int(r['frame_id']) for r in outside if any(r[m+'_available']=='True' for m in ('v1','v2'))]
    assert wrong==summary['wrong_available_frame_ids'] and len(wrong)==summary['full_out_wrong_available_exposures']
    anchor=summary['guard_accepted_anchor'] or summary['first_new_anchor_after_reentry']
    if anchor:
        row=ids[anchor['frame_id']]
        assert row['accepted_detector_anchor']=='True' and row['detector_scheduled']=='True'
        assert row['anchor_passthrough_both']==str(summary['old_anchor_superseded_and_passthrough'])
    captured=summary['first_reentry']
    if captured:
        r=ids[captured['frame_id']]
        assert float(r['projected_in_frame_px'])>0 and int(r['frame_id'])>summary['last_outside']['frame_id']
    updates=rows(root,d+'current_m3_after_new_anchor.csv')
    assert len(updates)==summary['usable_current_post_anchor_updates']
    assert sum(all(float(r[m+'_m3_iou'] or 0)>=.5 for m in ('v1','v2')) for r in updates)==summary['qualified_current_post_anchor_updates']
    trace=summary.get('trace_2ms')
    if trace and (root/trace['path']).is_file():
        assert sha(root/trace['path'])==trace['sha256']
    return dict(formal_exposures=len(ids),proof_out=len(outside),wrong_available=len(wrong),new_anchor=anchor['frame_id'] if anchor else None)

def verify(root,mode):
    result=read(root,'results/acceptance.json')
    assert result['formal_M0_M6']=='HOLD' and result['physical_trials'] in (0,1)
    assert result['new_independent_initializations'] in (0,1) and not result['hardware_connected']
    assert result['new_object_instances']==0
    if result['physical_trials']:
        assert result['new_independent_initializations']==1
    if result['new_independent_initializations']:
        init=read(root,'results/init/independent_initialization.json')
        start=read(root,'evidence/observed_start.json')
        assert start['is_independent_source_group'] and len(start['state'])==146
        assert init['parent_snapshot_id']==sha(root/'evidence/observed_start.json')
        for key in ('parent_snapshot_id','initialization_group_id','physical_source_group_id',
                    'object_instance_id','rollout_id','camera_condition_id'):
            assert result[key]==init[key] and result[key], key
        assert init['physical_source_group_id']==start['source_group_id']
        if (root/'plans/approach/native_admission.json').is_file():
            native=read(root,'plans/approach/native_admission.json')
            assert native['source_sha256']==init['parent_snapshot_id'] and native['source_step']==start['source_step']
            assert native['exact_reference_grid_s']==.002
    assert read(root,'audit/stop_decision.json')['status']=='STOPPED_NO_AUTOMATIC_REPEAT'
    frozen=read(root,'configs/m3_online_dependencies.json')
    dependencies = [(record.get('path', 'source_snapshot/external_readonly/render_scene_b.py'), record['sha256'])
                    for record in frozen['dependencies'].values()]
    dependencies.append(('source_snapshot/external_readonly/carton_yolo_best.pt', frozen['weights']['sha256']))
    for name, expected in dependencies:
        path = root / name
        if path.is_file():
            assert sha(path) == expected, name
        elif mode == 'full':
            raise FileNotFoundError(name)
    if (root/SCORE/'coobservation_summary.json').is_file():
        analysis=verify_science(root)
        if (root/'results/reappearance/summary.json').is_file():
            analysis['reappearance']=verify_reappearance(root)
    else:
        analysis={'summary_status':'NO_SCIENCE_TABLES','formal_exposures':0}
    if mode=='full':
        evidence=read(root,'experiment_manifest.json')
        for r in evidence['artifacts']:
            assert sha(root/r['path'])==r['sha256'],r['path']
        if result['physical_trials']:
            raw_path=root/evidence['current_raw_attempt']
            readback=read(root,'results/physical_tactile_readback.json')
            assert readback['actual_control_writes']==result['ctrl_writes']==result['mj_steps']
            assert readback['actual_mj_steps']==readback['actual_control_writes']
            term=read(raw_path,'observation_result.json')
            assert term['actual_physical_trials']==1 and term['real_mj_step_calls']==result['mj_steps']
            assert term['complete_visual_capture_calls']==analysis['formal_exposures']
        if (root/'figures/figure_manifest.json').is_file():
            assert read(root,'figures/figure_manifest.json')['figure_count']==result['online_figure_count']
    else:
        for r in rows(root,'来源对应表.csv'):
            assert sha(root/r['local_path'])==r['full_content_sha256'],r['local_path']
    return dict(status='READBACK_PASS',mode=mode,trial_count=result['physical_trials'],science=analysis,
                no_real_hardware=True,external_parent_data_required_to_execute_the_simulation_again=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--mode',choices=('full','chat'),required=True)
    a=p.parse_args()
    print(json.dumps(verify(a.root.resolve(strict=True),a.mode),ensure_ascii=False,indent=2))
