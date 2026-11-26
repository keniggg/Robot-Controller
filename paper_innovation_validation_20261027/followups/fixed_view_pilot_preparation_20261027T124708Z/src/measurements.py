"""Describe finite recorded intervals and discontinuities; no quality scoring."""
import math
def statistics(values):
    values=sorted(values)
    if not values:return dict(count=0,min=None,median=None,p95=None,max=None)
    return dict(count=len(values),min=values[0],median=values[(len(values)-1)//2],p95=values[max(0,math.ceil(.95*len(values))-1)],max=values[-1],quantile='nearest rank; median lower rank for even counts')
def summarize(events,layered_result,source_kind):
    starts={};ends={};stages={};duration=[];phase_duration={};unknown=[];sdk={};gaps=[]
    for e in events:
        event=e.get('event');rid=e.get('read_id');t=e.get('monotonic_sec')
        if event=='source_begin':starts[rid]=t
        elif event=='source_end':ends[rid]=t
        elif event=='source_stage':
            key=(rid,e.get('name'));action=e.get('action')
            if action=='enter':stages[key]=t
            elif action in ('complete','error'):
                first=stages.pop(key,None)
                if type(first) in (float,int) and type(t) in (float,int) and t>=first:phase_duration.setdefault(e['name'],[]).append(t-first)
                else:unknown.append(dict(read_id=rid,reason='unpaired_stage_timing'))
        if event=='source_native_input':
            for stream,row in (e.get('device_frames') or {}).items():
                n=row.get('frame_number');domain=row.get('timestamp_domain');previous=sdk.get(stream)
                if type(n)!=int:unknown.append(dict(read_id=rid,reason='sdk_frame_number_unknown'));continue
                if previous and (domain!=previous[1] or n!=previous[0]+1):gaps.append(dict(stream=stream,previous=previous[0],current=n,domain_changed=domain!=previous[1],interpretation='observed delivered SDK number discontinuity; not a sensor-internal total or proven transport loss'))
                sdk[stream]=(n,domain)
    for rid,start in starts.items():
        end=ends.get(rid)
        if type(start) in (int,float) and type(end) in (int,float) and end>=start:duration.append(end-start)
        else:unknown.append(dict(read_id=rid,reason='source_read_duration_unknown'))
    for key in stages:unknown.append(dict(read_id=key[0],reason='stage_enter_without_terminal',stage=key[1]))
    counts={k:layered_result.get(k) for k in ('source','publication','observer','writer','phase_event_transport','context')}
    return dict(source_kind=source_kind,read_wall_sec=statistics(duration),phase_wall_sec={k:statistics(v) for k,v in phase_duration.items()},sdk_number_discontinuities=gaps,layered_counts=counts,unknown=unknown,sensor_internal_acquisition_count=None,publisher_total_from_observer_count=None,transport_loss_without_source_sequence=None,scope='wall intervals include wait and scheduling; no compute-only claim; no performance thresholds applied; synthetic timing is not real device latency',geometry_or_innovation_verified=False)
