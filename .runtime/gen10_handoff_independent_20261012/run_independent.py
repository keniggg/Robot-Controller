"""Offline test runner; reads no bags and calls no ROS transport."""
import argparse
import hashlib
import inspect
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import pytest

p=argparse.ArgumentParser()
p.add_argument('--output',required=True)
p.add_argument('--mode',choices=('candidate','baseline'),required=True)
p.add_argument('--source-sha',required=True)
p.add_argument('--base-sha')
p.add_argument('--test',required=True)
a=p.parse_args()
out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
import test_task_modes as fixture
from alicia_grasp_modes import station_compute_wait_task as wait
rows={}
for label,module in (('fixture',fixture),('task_script',fixture.module),('station_mixin',wait),('original_task',fixture.base)):
    path=Path(module.__file__).resolve()
    rows[label]={'path':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
assert rows['station_mixin']['sha256']==a.source_sha, rows['station_mixin']
if a.base_sha:
    assert rows['original_task']['sha256']==a.base_sha, rows['original_task']
rows['test']={'path':str(Path(a.test).resolve()),'sha256':hashlib.sha256(Path(a.test).read_bytes()).hexdigest()}
args=['-q','-p','no:cacheprovider','--junitxml='+str(out/'pytest.xml'),a.test]
if a.mode=='baseline':args += ['-k','bound_old_pending_callbacks']
(out/'imports.json').write_text(json.dumps({'mode':a.mode,'files':rows,'pytest_args':args},indent=2)+'\n')
code=pytest.main(args)
root=ET.parse(out/'pytest.xml').getroot()
suites=list(root) if root.tag=='testsuites' else [root]
counts={k:sum(int(s.attrib.get(k,0)) for s in suites) for k in ('tests','failures','errors','skipped')}
(out/'result.json').write_text(json.dumps({'mode':a.mode,'exit_code':int(code),'passed':code==0,'counts':counts,'files':rows,'pytest_args':args},indent=2)+'\n')
sys.exit(code)
