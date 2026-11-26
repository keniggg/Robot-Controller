"""Exact predecessor and original writer identities, loaded without starting ROS/servers."""
import hashlib
import json
import sys
from pathlib import Path
HERE=Path(__file__).resolve().parents[1]
PREP=HERE.parent/'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
REUSE=HERE.parent/'SIM-REUSE-01_20261119T012026Z_3b8ebc'
def digest(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''):h.update(b)
    return h.hexdigest()
def verify_prep(*names):
    table={s.split('  ',1)[1]:s.split('  ',1)[0] for s in (PREP/'SHA256SUMS').read_text().splitlines()}
    for name in names:
        if table[name]!=digest(PREP/name):raise ValueError('predecessor source mismatch '+name)
verify_prep('source/stop_owner.py','source/stop_owner_adapter.py','source/measurement.py','source/measurement_geometry.py','source/measurement_clearance.py','source/bench_clearance.py','owner_audit/interfaces.csv','geometry/pair_roster.csv','models/stop_bench/scene_contract.json','models/stop_bench/model.xml')
sys.path.insert(0,str(PREP/'source'))
def native_writer():
    # Import the original unbound method without constructing the server or a backend worker.
    tools=REUSE/'source_snapshot/.worktrees/protocol-v3-upgrade/tools'
    file=tools/'mujoco_digital_twin_server.py'
    import csv
    with (PREP/'owner_audit/interfaces.csv').open(encoding='utf-8-sig') as f:
        audited=next(row for row in csv.reader(f) if len(row)>3 and row[3]=='_command_arm_joint_positions')
    if str(file)!=audited[0] or digest(file)!=audited[1]:raise ValueError('original writer identity mismatch')
    sys.path.insert(0,str(tools))
    from mujoco_digital_twin_server import MujocoDigitalTwinBackend
    import inspect
    method=MujocoDigitalTwinBackend._command_arm_joint_positions
    if Path(inspect.getfile(method)).resolve()!=file.resolve():raise ValueError('foreign writer module')
    return method
