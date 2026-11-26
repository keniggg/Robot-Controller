"""Pure local replay of the FK endpoint proposal search on the recorded request 21."""
from pathlib import Path
import argparse
import hashlib
import json
import os
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
W = HERE.parents[2] / '.worktrees/protocol-v3-upgrade'
MODULES = [W/'src/alicia_grasp_modes/src', W/'src/alicia_flexible_grasp_supervisor/src']
sys.path[:0] = list(map(str, MODULES))
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk

def plain(x):
    if isinstance(x, dict): return {k:plain(v) for k,v in x.items()}
    if isinstance(x, (tuple,list)): return [plain(v) for v in x]
    if isinstance(x,np.ndarray): return x.tolist()
    if isinstance(x,np.generic): return x.item()
    return x

def load_kwargs():
    meta=json.loads((HERE/'inputs.json').read_text())
    with np.load(HERE/'inputs.npz',allow_pickle=False) as data:
        arrays={k:data[k] for k in data}
    for key, value in arrays.items():
        assert hashlib.sha256(np.ascontiguousarray(value).tobytes()).hexdigest()==meta['arrays_sha256'][key]
    source=meta['source']
    source.update({k:arrays[k] for k in ['points_base','corners_base','base_from_tool','tool_from_camera','center_base']})
    source['arrival_projection'].update({k:arrays[k] for k in ['prism_base','rgb_valid','invalid_integral']})
    fk=SerialUrdfFk(Path(meta['model_path']).read_text(),['Joint%d'%i for i in range(1,7)])
    assert fk.model_sha256==meta['model_sha256']
    g=meta['gripper']
    gripper=GripperGeometry(g['max_inner_gap_m'],g['width_safety_margin_per_side_m'],
                            np.array(g['finger_box_xyz_m']),np.array(g['palm_box_xyz_m']),g.get('support_clearance_m',0.003))
    return dict(source=source, fk=fk, gripper=gripper, **meta['solver_args'])

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',required=True)
    args=parser.parse_args()
    from alicia_grasp_modes.reachable_observation_views import generate_reachable_observation_views
    rows,audit=generate_reachable_observation_views(**load_kwargs())
    with open(args.output,'x') as f:
        json.dump(plain(dict(candidates=rows,audit=audit)),f,allow_nan=False)
    print(json.dumps(dict(candidate_count=len(rows),status=audit['status'],elapsed_sec=audit['elapsed_sec'])))
