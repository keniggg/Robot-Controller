"""Measure the two physical round trips. Input only closed motion records."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def load(path):
    return json.loads(path.read_bytes())


def endpoints(path):
    before = load(path / 'baseline_geometry.json')
    after = load(next(path.glob('*_post_hold_geometry.json')))
    return before, after


def motion(snapshot1, snapshot2):
    q1, q2 = (np.rad2deg(s['accepted_positions_rad'][:6]) for s in (snapshot1, snapshot2))
    observed = [np.linalg.inv(s['T_camera_board']) for s in (snapshot1, snapshot2)]
    predicted = [np.array(s['T_base_tool']) @ s['T_tool_camera'] for s in (snapshot1, snapshot2)]
    result = {'source_stamps_ns':[s['source_stamp_ns'] for s in (snapshot1,snapshot2)],
              'q_deg':[q1.tolist(),q2.tolist()], 'encoder_delta_deg':(q2-q1).tolist()}
    vectors = {}
    for name,(a,b) in [('vision', observed),('model', predicted)]:
        from_matrix = Rotation.from_matrix if hasattr(Rotation, 'from_matrix') else Rotation.from_dcm
        vector = from_matrix(b[:3,:3] @ a[:3,:3].T).as_rotvec()
        theta = np.linalg.norm(vector)
        vectors[name] = vector
        result[name] = {'angle_deg':float(np.degrees(theta)),
                        'camera_center_displacement_mm':float(1000*np.linalg.norm(b[:3,3]-a[:3,3]))}
    return result, vectors


def summarize(root):
    scans = []
    for i in range(1,15):
        candidates=list(root.parent.glob('gen36_board_a03_s%02d_*'%i))
        if not candidates or not (candidates[0]/'terminal.json').is_file():break
        assert len(candidates)==1
        p=candidates[0]
        terminal=load(p/'terminal.json')
        if terminal['status']!='completed': break
        assert terminal['commands_published']==1 and terminal['archive_writer']['archive_complete']
        events=[json.loads(s) for s in (p/'events.jsonl').read_text().splitlines()]
        assert sum(e['event']=='settled' for e in events)==1
        scans.append((p,*endpoints(p)))
    labels=[('J2_out',1,4),('J2_back',5,8),('J2_closure',1,8),
            ('J4_out',9,11),('J4_back',12,14),('J4_closure',9,14)]
    stats={};vectors={}
    for label,i,j in labels:
        if len(scans)>=j:
            stats[label],vectors[label]=motion(scans[i-1][1],scans[j-1][2])
    cross={}
    if 'J4_out' in vectors:
        for a in ('J2_out','J2_back'):
            for b in ('J4_out','J4_back'):
                if b not in vectors:continue
                row={}
                for space in ('vision','model'):
                    # Signs correspond to increasing encoder angle for each axis.
                    va=vectors[a][space]*np.sign(stats[a]['encoder_delta_deg'][1])
                    vb=vectors[b][space]*np.sign(stats[b]['encoder_delta_deg'][3])
                    row[space]=float(np.degrees(np.arccos(np.clip(va@vb/np.linalg.norm(va)/np.linalg.norm(vb),-1,1))))
                cross[a+'_'+b]=row
    return {'source':'Per-station live original RGB board pose at single selected exposure; FK on fresh accepted q. Board fixed within this session. Both rotation-axis directions expressed in a common fixed frame within each modality. Roll/pitch/yaw were not subtracted.',
            'limitations':'Endpoint samples only. A short arc increases axis-direction uncertainty. No independent external measurement. Return to initial wire reference can leave encoder tracking offset.',
            'stations_completed':len(scans),'segments':stats,'axis_angles_deg':cross,
            'terminal_sha256':{str(p):hashlib.sha256((p/'terminal.json').read_bytes()).hexdigest() for p,_,_ in scans}}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session',type=Path)
    parser.add_argument('--save',action='store_true')
    args=parser.parse_args()
    data=summarize(args.session)
    print(json.dumps(data,indent=2))
    if args.save:
        with (args.session/'axis_roundtrip_geometry.json').open('x') as f:json.dump(data,f,indent=2)
