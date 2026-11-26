"""Condense actual visual and contact event evidence into the preregistered S0–S7 stages."""
from collections import Counter
import csv
import json
from pathlib import Path
from statistics import median

from score_reappearance import num
from score_contact_coobs import read,table

ROOT=Path(__file__).resolve().parents[1]

def main(root):
    folder=root/'results/reappearance'
    with (folder/'stages_by_exposure.csv').open(encoding='utf-8-sig',newline='') as csv_file:
        data=list(csv.DictReader(csv_file))
    outcome=read(folder/'summary.json')
    marker=read(root/'plans/approach/reappearance_gate.json')
    events=read(root/'results/coobs/events_timeline.json')
    end=int(marker['continue_approach_step'])
    stop=(events.get('stop_request_origin') or {}).get('simulation_time_s')
    entry=(outcome.get('first_reentry') or {}).get('frame_id')
    initial_anchor=(outcome.get('first_new_anchor_after_reentry') or {}).get('frame_id')
    guarded_anchor=(outcome.get('guard_accepted_anchor') or {}).get('frame_id')

    def select(code,r):
        fid=int(r['frame_id'])
        local=int(r['local_step'])
        now=float(r['time_s'])
        if code=='S0': return r['planned_section']=='initial_observe'
        if code=='S1': return r['planned_section']=='exit_fov' and r['geometry_state']=='PARTIALLY_OUT_OF_FRAME'
        if code=='S2': return local<end and r['geometry_state']=='FULLY_OUT_OF_FRAME'
        if code=='S3': return entry is not None and fid>=entry and (initial_anchor is None or fid<initial_anchor) and local<end
        if code=='S4': return fid in {initial_anchor,guarded_anchor}
        if code=='S5':
            return initial_anchor is not None and fid>initial_anchor and local<end and any(r[m+'_current_update']=='True' for m in ('v1','v2'))
        if code=='S6': return local>=end and (stop is None or now<stop)
        return stop is not None and now>=stop

    result=[]
    labels=('初始观察','逐渐部分出画','完全出画','重新入画至新锚点','新合法锚点','新锚点后 Tracker 与 M3','接近及接触','停闭及停止后观察')
    for n,label in enumerate(labels):
        code=f'S{n}'
        group=[row for row in data if select(code,row)]
        for method in ('v1','v2'):
            seen=[num(r[method+'_m3_iou']) for r in group if r[method+'_m3_iou']]
            gates={g:dict(Counter(r[method+'_'+g] or 'MISSING' for r in group)) for g in ('q1','q2')}
            result.append(dict(stage=code,stage_description=label,method=method.upper(),
                unique_exposures=len(group),first_time_s=group[0]['time_s'] if group else None,
                last_time_s=group[-1]['time_s'] if group else None,
                detector_scheduled=sum(r['detector_scheduled']=='True' for r in group),
                actual_anchor=sum(r['accepted_detector_anchor']=='True' for r in group),
                m3_current=sum(r[method+'_current_update']=='True' for r in group),
                actual_usable=sum(r[method+'_available']=='True' for r in group),
                known_mask_iou=len(seen),median_m3_iou=median(seen) if seen else None,
                summed_fp_px=int(sum(num(r[method+'_fp_px']) or 0 for r in group)),
                summed_fn_px=int(sum(num(r[method+'_fn_px']) or 0 for r in group)),
                added_tp_px=int(sum(num(r[method+'_added_correct_px']) or 0 for r in group)),
                added_fp_px=int(sum(num(r[method+'_added_error_px']) or 0 for r in group)),
                q1_gate_counts=json.dumps(gates['q1'],sort_keys=True),q2_gate_counts=json.dumps(gates['q2'],sort_keys=True)))
    table(root/'results/s0_s7_stage_matrix.csv',result)

if __name__=='__main__':
    main(ROOT)
