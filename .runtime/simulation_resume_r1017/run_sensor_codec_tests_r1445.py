"""One fixed storage/packet compatibility test file under kernel isolation."""
import argparse,json,os,sys
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
NAMES=('test_sensor_stream_codec_policy.py','test_sensor_stream_storage_policy.py','test_sensor_stream.py','test_live_telemetry.py',
       'test_unknown_packet.py','test_depth_record.py','test_sensor_fault.py','test_sensor_process.py')
p=argparse.ArgumentParser();p.add_argument('--test-file',choices=NAMES,required=True)
p.add_argument('--collect-only',action='store_true');a=p.parse_args()
assert os.environ.get('INTEGRATED_SANDBOX')=='1'
out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']);sys.path.insert(0,str(W))
class Inventory:
    def pytest_sessionfinish(self,session,exitstatus):
        with (out/'test_inventory.json').open('x') as f:
            json.dump(dict(collected_case_ids=[x.nodeid for x in session.items],exitstatus=int(exitstatus),
                source_manifest=os.environ['INTEGRATED_SOURCE_MANIFEST']),f,sort_keys=True,indent=2)
import pytest
raise SystemExit(pytest.main(['-q','-p','no:cacheprovider','--disable-warnings',
    '--rootdir',str(W),'--basetemp',str(out/'pytest_tmp'),'--junitxml',str(out/'junit.xml'),
    *(['--collect-only'] if a.collect_only else []),str(W/'simulation_validation'/a.test_file)],plugins=[Inventory()]))
