"""Select seven predeclared fixed-board stations using sealed joint feedback only."""
import argparse
import json
import re
from pathlib import Path

import numpy as np
from fixed_board_corridor_drift import M, digest, load

def select(through=None):
    witness=M/'gen36_coordinate_chain_audit_20261121_a01/current_witnesses.json'
    assert digest(witness)=='e6aadd95f79d802526f0bc22e524e6084d7eb4ac022e318691d1583ce300d140'
    target=np.array(load(witness)['actual_stationary']['accepted_positions_rad'])[1:3]
    records={};ignored=[]
    for p in sorted(M.glob('gen36_board_a03_s*')):
        m=re.fullmatch(r'gen36_board_a03_s(\d+)_.*',p.name)
        if not m or int(m.group(1))<27 or not (p/'terminal.json').exists():
            continue
        n=int(m.group(1))
        if through is not None and n>through:continue
        assert n not in records
        t=load(p/'terminal.json')
        if t['status']!='completed' or t.get('commands_published')!=1 or not t.get('archive_writer',{}).get('archive_complete'):
            ignored.append(dict(n=n,name=p.name,status=t['status'],commands=t.get('commands_published')))
            continue
        gpath=next(p.glob('*_post_hold_geometry.json'));g=load(gpath)
        assert load(p/'archive_writer_summary.json')['archive_complete']
        records[n]=dict(n=n,name=p.name,q_deg=np.rad2deg(g['accepted_positions_rad'][:6]).tolist(),
                    post_stamp_ns=g['source_stamp_ns'],geometry_sha256=digest(gpath),
                    terminal_sha256=digest(p/'terminal.json'))
    r=records[27];origin=np.radians(r['q_deg'][1:3]);direction=target-origin
    for entry in records.values():
        d=np.radians(entry['q_deg'][1:3])-origin
        entry['fraction']=float(d@direction/(direction@direction))
    selected=[dict(role='reference',n=27,status='selected')]
    six_complete=all(n in records for n in range(28,34))
    selected.append(dict(role='first_six',n=33 if six_complete else None,status='selected' if six_complete else 'missing'))
    used={r['n'] for r in selected}
    for f in [.1,.2,.3,.45,.6]:
        first=next((n for n in sorted(records) if records[n]['fraction']>=f),None)
        # A skipped/duplicate threshold is explicit. No subsequent station is substituted.
        status='missing' if first is None else ('duplicate' if first in used else 'selected')
        if first is not None:used.add(first)
        selected.append(dict(role='first_%d_percent'%round(100*f),n=first,status=status))
    return dict(roles=selected,last_closed=max(records),closed=[records[n] for n in sorted(records)],excluded=ignored,
        failed_goal_q23_deg=np.degrees(target).tolist(),witness=str(witness),witness_sha256=digest(witness),
        selection='Fixed reference S27 post. Require six first completed steps ending in S33. Select first occurrence by projected real J2/J3 progress, preserving jumps and duplicate roles; unobserved roles are missing. End station is supplemental and never fills missing roles.')
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('out',type=Path);args=parser.parse_args()
    v=select()
    with args.out.open('x') as h:json.dump(v,h,indent=2,allow_nan=False)
    print(v['roles'],v['last_closed'])
