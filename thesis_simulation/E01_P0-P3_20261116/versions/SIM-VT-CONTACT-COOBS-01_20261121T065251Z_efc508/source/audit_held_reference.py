"""Read back the sole run's real control/slide feedback through first pad contact and HOLD."""
import argparse
import json
import pathlib
import struct


def read(path):
    return json.loads(path.read_bytes())


def rows(path):
    with path.open('rb') as stream:
        for line in stream:
            if line.strip():
                yield json.loads(line)


def exact(a):
    return struct.pack('<'+'d'*len(a),*a)


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def gap(q):
    return q[-1]-q[-2]


def audit(raw):
    status=read(raw/'observation_result.json')
    r={'status':'NO_ACTUAL_TAKEOVER',
       'start_source_step':status['source_step'],'physical_integration_steps':status['real_mj_step_calls'],
       'controller_write_calls':status['ctrl_write_calls']}
    file=raw/'decisions/stop_summary.json'
    if not file.is_file():
        return r
    stop=read(file)
    request=stop['request_source_step']
    takeover=stop['takeover_source_step']
    confirmed=stop['confirmed_stop_source_step']
    if takeover is None:
        return r
    stream=raw/'decisions/stop_receipts.jsonl'
    overview=read(raw/'first_active_pad_contact.json') if (raw/'first_active_pad_contact.json').is_file() else None
    rt={x['event']:x for x in rows(stream)}
    first=overview['source_step'] if overview else request
    bounds=[x for x in rows(raw/'trajectory.jsonl') if x['source_step']>=first]
    indices={x['source_step']:x for x in bounds}
    held=stop['exact_grip_stop_readback']['frozen_reference']
    require(rt['hold_reference_written']['source_step']==takeover==request and
            rt['hold_feedback_confirmed']['source_step']==takeover+1,
            'HOLD acknowledgement and first feedback source do not match')
    require(rt['hold_reference_written']['reference']==held and exact(indices[takeover]['ctrl'])==exact(held),
            'HOLD did not retain exact control at takeover')
    held_rows=[n for n in bounds if n['source_step']>=takeover+1]
    require(all(exact(x['ctrl'])==exact(held) and x['phase']=='post_stop_observe' for x in held_rows),
            'Actual controller continued old curve after live takeover')
    require(all(x['runtime_guard_status']=='PASS' and x['active_support']
                and not x['forbidden_non_support_pairs'] for x in held_rows),
            'Runtime HOLD contains a guard/support discontinuity')
    req_measured=gap(indices[request]['robot_qpos'])
    down=req_measured-min(gap(x['robot_qpos']) for x in held_rows+[indices[request]])
    require(abs(down-stop['maximum_post_request_measured_closing_m'])<=1e-12,
            'Actual joint-coordinate additional closing and online stop calculation differ')
    expected=rt.get('physical_stop_confirmed')
    for_feedback=held_rows[-1]['source_step'] if held_rows else None
    if confirmed is not None:
        require(expected['source_step']==confirmed and confirmed<=for_feedback, 'Stop feedback absent')
        start=expected['qualifying_start_source_step']
        window=[indices[k] for k in range(start,confirmed+1)]
        speeds=[(x['robot_qvel'][-2],x['robot_qvel'][-1]) for x in window]
        max_speed=max(max(abs(a),abs(b),abs(b-a)) for a,b in speeds)
        dt=window[-1]['simulation_time_s']-window[0]['simulation_time_s']
        require(dt>=.050-1e-10 and max_speed<=.0001,
                'Actual slide feedback did not stay under 0.1 mm/s for 50 ms')
    else:
        dt=max_speed=None
    starting_ctrl=gap(indices[first]['ctrl'])
    pause=rt.get('unilateral_closure_paused')
    pause_gap=gap(indices[pause['source_step']]['ctrl']) if pause else None
    since_contact=starting_ctrl-gap(held)
    active_side=[c for x in bounds for c in x['strict_pad_contacts'] if
                 c.get('active_force_contact') and c.get('pad_region_qualified')]
    source_times={x['source_step']:x['simulation_time_s'] for x in bounds}
    return {**r,'status':'ACTUAL_HOLD_REFERENCE_AND_STOP_FEEDBACK_PASS' if confirmed is not None else 'ACTUAL_HOLD_REFERENCE_ONLY',
      'first_guarded_physical_contact_source_step':first if overview else None,
      'request_step':request,'takeover_step':takeover,'stop_confirm_step':confirmed,
      'verified_holding_boundaries':len(held_rows),'last_hold_feedback_step':for_feedback,
      'hold_dwell_s':dt,'maximum_dwell_slide_or_coordinate_speed_m_s':max_speed,
      'closing_coordinate_after_contact_before_takeover_m':since_contact if overview else None,
      'commanded_opening_decrease_after_first_unilateral_pause_m':pause_gap-gap(held) if pause_gap is not None else None,
      'commanded_opening_decrease_after_takeover_m':0.0,
      'maximum_measured_coordinate_closing_after_request_m':down,
      'maximum_admitted_normal_force_n':max((c['normal_force_n'] for c in active_side),default=None),
      'contact_sides':sorted({c['finger_side'] for c in active_side}),
      'actual_simulation_times_s':{str(k):source_times[k] for k in (first,request,takeover,confirmed,for_feedback) if k is not None},
      'contact_scope':'simulation-derived; joint-coordinate difference, not calibrated physical finger pad spacing'}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',required=True,type=pathlib.Path)
    print(json.dumps(audit(p.parse_args().run),ensure_ascii=False,indent=2))
