"""Bound research inputs for static energy and terminal-set checks."""
import csv
import hashlib
import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
VERS = ROOT.parent
B = VERS / 'SIM-VT-ROBUST-06B_20261124T045009Z_1f3921'
A = VERS / 'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20'
PREP = VERS / 'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'


def read(p):
    return json.loads(Path(p).read_bytes())


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def save(p, data):
    with (ROOT / p).open('x', encoding='utf-8') as stream:
        json.dump(data, stream, indent=2, ensure_ascii=False, allow_nan=False)
        stream.write('\n')


def rows(p, records):
    with (ROOT / p).open('x', newline='', encoding='utf-8-sig') as stream:
        w = csv.DictWriter(stream, fieldnames=list(records[0]))
        w.writeheader()
        w.writerows(records)


def sealed(directory, name):
    p = directory / name
    assert sha(p)+'  '+name in (directory/'SHA256SUMS').read_text().splitlines(),p
    return p


def energy_functions():
    # The verified predecessor provides interval FK and COM/inertia energy on all 8 axes.
    sealed(B,'discrete_energy_defect/prove_first_energy.py')
    sealed(B,'soft_constraint_energy/whole_domain_storage.json')
    sealed(A,'audit/frozen_parent/models/stop_bench/model.xml')
    sys.path.insert(0,str(B/'discrete_energy_defect'))
    os.environ['MUJOCO_GL'] = 'disable'
    import prove_first_energy as e
    return e


def design():
    eq = read(ROOT/'equilibrium/bound_candidate.json')
    trajectory = ROOT/'equilibrium_search/bench_path.npz'
    assert eq['path_sha256'] == sha(trajectory)
    return eq, trajectory


def ids(eq):
    return {k:eq[k] for k in ('model_sha256','scene_sha256','path_sha256','state_vector_sha256')}
