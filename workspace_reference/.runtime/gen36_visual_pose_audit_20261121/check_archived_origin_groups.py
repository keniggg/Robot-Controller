"""Evaluate four pre-existing URDF origin changes individually/groups on frozen six cases."""
import hashlib
import json
import sys
import tarfile
from pathlib import Path

import numpy as np

BASE = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
PRIOR = BASE/'gen36_handeye_refit_crosscheck_20261121_a01'
N = BASE/'gen36_board_resume_real_a03/rotation_model'
sys.path.insert(0,str(PRIOR/'inputs'))
from compare_frozen_pairs import MODELS, EVID, metric, sha, scale_plane

def run():
    # Fixed alternatives are ABI-identical old origin components. No parameter fitting.
    subsets = dict(current=[],old_J2_only=[2],old_J3_only=[3],old_J2_and_J3=[2,3],
                   old_J4_and_J5=[4,5],old_all_four=[2,3,4,5])
    urdf,uh,eye,eh=MODELS['deployed']
    assert sha(urdf)==uh and sha(eye)==eh
    fk=metric.MetricFk(urdf.read_text());X0=metric.handeye(eye)[0]
    sources={}
    def read(path):
        sources[str(path)]=sha(path)
        return json.loads(path.read_text())
    input_path = BASE/'gen36_offline_resume_20261121_a02/refit_canonical_board.py'
    original=input_path.read_text()
    assert sha(input_path)=='207d665f641af73dd4844552ffae1fb9fbc0e74613ec9d83a0d7a4bccd75b8b3'
    # Reuse the exact frozen raw plane/footprint extraction and score function.
    part=original[original.index('audit=BASE/'):original.index('\nresults={}')]
    env=dict(globals(), **locals())
    exec(compile(part,str(input_path),'exec'),env)
    measured=read(N/'result.json')
    delta=np.array([x['equivalent_zero_shift_deg'] for x in measured['models']])
    out={}
    for name, subset in subsets.items():
        z=np.zeros(10)
        for joint in subset:
            z[6+joint-2]=-delta[joint-1]
        out[name]=env['score'](z)
    base=read(BASE/'gen36_offline_resume_20261121_a02/canonical_refit_results.json')['results']['unchanged']['regression']
    assert all(abs(base[k]['max_mm']-out['current'][k]['max_mm'])<1e-9 for k in base)
    assert len(base)==6
    result=dict(choices=subsets,observed_urdf_zero_shifts_deg=delta.tolist(),fixed_camera=eh,fixed_urdf=uh,
                sources=sources,scorer_sha256=sha(input_path),scores=out,
                meaning='Static counterfactual on the exact six frozen observations using current handeye and actual measured q. Each selected origin takes its archived value. No deployment or fit. Selection based on known source changes; cases already inspected.')
    with (N/'six_case_origin_groups.json').open('x') as f:json.dump(result,f,indent=2, allow_nan=False)
    with (N/Path(__file__).name).open('xb') as f:f.write(Path(__file__).read_bytes())
    for name,scores in out.items():
        print(name,' '.join(f'{r["max_mm"]:.3f}' for r in scores.values()))
if __name__=='__main__':
    run()
