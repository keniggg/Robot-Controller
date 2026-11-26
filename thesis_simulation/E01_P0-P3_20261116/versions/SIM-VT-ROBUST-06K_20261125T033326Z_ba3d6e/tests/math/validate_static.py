"""Portable replay plus controlled failure tests; works on an extracted full package."""
import csv
import hashlib
import importlib.util
import json
import math
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
spec=importlib.util.spec_from_file_location('static_certificates', HERE/'static_certificates.py')
mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
snap=HERE/'input_snapshot'
out={}
with tempfile.TemporaryDirectory() as t:
    tmp=Path(t)
    cmd=[sys.executable,'-B',str(HERE/'static_certificates.py'),'--source',str(snap),'--out',str(tmp/'replay')]
    subprocess.run(cmd,check=True,capture_output=True)
    paths=[p.relative_to(tmp/'replay') for p in (tmp/'replay').rglob('*') if p.is_file()]
    if any((ROOT/path).read_bytes()!=(tmp/'replay'/path).read_bytes() for path in paths):
        raise ValueError('portable output parity')
    out['portable_bitwise_outputs']=len(paths)
    # Tamper only with a private copy. Original assets and output package are read-only.
    bad=tmp/'bad';shutil.copytree(snap,bad)
    f=bad/'model_sources/reference/alicia_original.srdf'
    with f.open('ab') as s:s.write(b' ')
    try:mod.geometry(mod.Audit(bad,tmp/'unused'))
    except ValueError as e:
        if str(e)!='model_sources/reference/alicia_original.srdf':raise
        out['tampered_srdf']='REJECTED'
    else:raise ValueError('tampered SRDF accepted')
    try:mod.exact_spd([[1.,2.],[2.,1.]])
    except ValueError as e:
        if str(e)!='metric pivot':raise
        out['indefinite_metric']='REJECTED'
    else:raise ValueError('indefinite matrix accepted')
    try:mod.exact_spd([[1.,2.],[0.,1.]])
    except ValueError as e:
        if str(e)!='metric symmetry':raise
        out['asymmetric_metric']='REJECTED'
    else:raise ValueError('asymmetric matrix accepted')
    for f,fields in [('fcl_85/pair_results.csv',['distance_m','collision']),
                     ('state_108/slot_layout.csv',['new_value','new_value_hex']),
                     ('inflight_986/inflight.csv',['new_entry_s','new_drift_by_axis','new_geometry_lower_m'])]:
        rs=list(csv.DictReader((ROOT/f).open()))
        if any(r[k] for r in rs for k in fields):raise ValueError('missing-data policy '+f)
        out['blank_fields_checked_'+f.split('/')[0]]=len(rs)*len(fields)
out['new_model_calls']=0
print(json.dumps(out,indent=2))
