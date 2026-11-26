"""Route one original test-helper script load to a complete frozen candidate.

Run only via a new kernel-isolated source manifest. The four production test
files and all their helpers stay at their original paths and original bytes.
"""
import argparse
import hashlib
import importlib
import importlib.util
import json
import os
from pathlib import Path
import sys

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
ROOT=Path(__file__).resolve().parent
TESTS=W/'src/alicia_grasp_modes/tests'
ORIGINAL=W/'src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py'
CANDIDATE=ROOT/'scripts/unknown_tabletop_perception.py'
ORIGINAL_SHA='6f31da113c2c3920ff2955f80e4373d3e906b33aacbf6c008f9e961cdc7d4c1a'
CANDIDATE_SHA='e24ce1cf27fbcdfeda17131f7ec804007368c91321e67d7be4b08cb089a5c858'
ORIGINAL_FILES=('test_measured_face_source_binding.py',
    'test_measured_face_freeze_lock_independent.py',
    'test_measurement_live_binding_independent.py','test_unknown_rgb_validity.py')
NEW_FILE='test_rgb_valid_caller_boundary.py'
HELPER_FILES=('test_unknown_stream.py','test_locked_rgb_hold.py',
    'test_rgb_handoff_stream.py','test_observation_measurement_unknown.py',
    'test_measured_face_source_binding.py')
sha=lambda path:hashlib.sha256(path.read_bytes()).hexdigest()

assert os.environ.get('INTEGRATED_SANDBOX')=='1'
assert os.readlink('/proc/self/ns/net')!=os.environ['INTEGRATED_HOST_NET_NS']
out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
assert sha(ORIGINAL)==ORIGINAL_SHA and sha(CANDIDATE)==CANDIDATE_SHA
manifest=json.loads(Path(os.environ['INTEGRATED_SOURCE_MANIFEST']).read_bytes())
canonical=manifest['canonical_source_sha256']
assert canonical[str(ORIGINAL)]==ORIGINAL_SHA and canonical[str(CANDIDATE)]==CANDIDATE_SHA
for path in [Path(__file__).resolve(),ROOT/'tests'/NEW_FILE,
             *[TESTS/name for name in set(ORIGINAL_FILES+HELPER_FILES)]]:
    assert canonical[str(path)]==sha(path),str(path)

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--test-file',required=True,choices=(*ORIGINAL_FILES,NEW_FILE))
parser.add_argument('--collect-only',action='store_true')
options=parser.parse_args()
selected=ROOT/'tests'/NEW_FILE if options.test_file==NEW_FILE else TESTS/options.test_file
assert 'test_unknown_stream' not in sys.modules,'cached helper cannot select the candidate'
sys.path.insert(0,str(TESTS))
original_spec=importlib.util.spec_from_file_location
routes=[]
def routed_spec(name,location,*args,**kwargs):
    try:path=Path(location).resolve() if location is not None else None
    except (TypeError,OSError):path=None
    if name=='unknown_stream_test' or path==ORIGINAL:
        assert name=='unknown_stream_test' and path==ORIGINAL and not routes,(
            'only one exact original helper (name,path) route is allowed',name,str(path))
        routes.append(dict(name=name,requested_path=str(ORIGINAL),requested_sha256=ORIGINAL_SHA,
            actual_candidate_path=str(CANDIDATE),actual_candidate_sha256=CANDIDATE_SHA))
        return original_spec(name,CANDIDATE,*args,**kwargs)
    return original_spec(name,location,*args,**kwargs)
importlib.util.spec_from_file_location=routed_spec
try:
    helper=importlib.import_module('test_unknown_stream')
finally:
    importlib.util.spec_from_file_location=original_spec
assert len(routes)==1 and Path(helper.__file__).resolve()==TESTS/'test_unknown_stream.py'
subject=helper.module
assert Path(subject.__file__).resolve()==CANDIDATE
assert Path(subject.UnknownTabletopPerception._observation_measurement_request_cb.__code__.co_filename).resolve()==CANDIDATE
assert importlib.util.spec_from_file_location is original_spec

def helper_bindings():
    paths={str(TESTS/name) for name in HELPER_FILES+ORIGINAL_FILES}
    actual=[]
    for name,module in list(sys.modules.items()):
        filename=getattr(module,'__file__',None)
        if filename is None or str(Path(filename).resolve()) not in paths:continue
        if not hasattr(module,'module'):continue
        assert module.module is subject,('helper bound a different production script',name)
        actual.append(dict(module=name,path=str(Path(filename).resolve()),same_candidate_object=True))
    return sorted(actual,key=lambda item:(item['path'],item['module']))

import pytest
from _pytest.junitxml import mangle_test_address
class Inventory:
    def pytest_collection_finish(self,session):
        assert session.items,'finite file must collect actual test cases'
        assert all(Path(str(item.path if hasattr(item,'path') else item.fspath)).resolve()==selected for item in session.items)
        helper_bindings()
    def pytest_sessionfinish(self,session,exitstatus):
        ids=[item.nodeid for item in session.items]
        inventory=dict(schema=1,collected_case_ids=ids,
            expected_junit_ids=['.'.join(mangle_test_address(item)[:-1])+'::'+mangle_test_address(item)[-1] for item in ids],
            exitstatus=int(exitstatus),source_manifest=os.environ['INTEGRATED_SOURCE_MANIFEST'],
            selected_original_or_added_test_file=str(selected),original_script=dict(path=str(ORIGINAL),sha256=sha(ORIGINAL)),
            candidate_script=dict(path=str(CANDIDATE),sha256=sha(CANDIDATE)),
            candidate_callback_code_filename=subject.UnknownTabletopPerception._observation_measurement_request_cb.__code__.co_filename,
            route_count=len(routes),routes=routes,spec_factory_restored=importlib.util.spec_from_file_location is original_spec,
            actual_helper_bindings=helper_bindings(),test_scope='complete real caller with constructed transport/source contracts; no physical or grasp acceptance',
            original_tests_edited=False,production_edited=False,physics_steps=0,hardware_connected=False)
        with (out/'test_inventory.json').open('x') as stream:json.dump(inventory,stream,sort_keys=True,indent=2)

args=['-q','-p','no:cacheprovider','--disable-warnings','--rootdir',str(W),
      '--basetemp',str(out/'pytest_tmp'),'--junitxml',str(out/'junit.xml')]
if options.collect_only:args.append('--collect-only')
raise SystemExit(pytest.main(args+[str(selected)],plugins=[Inventory()]))
