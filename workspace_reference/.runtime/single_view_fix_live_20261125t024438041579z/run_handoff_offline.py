import json,os,platform,sys
from pathlib import Path
platform.uname()
root=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');stage=Path(__file__).resolve().parent
for p in [root/'src/alicia_grasp_modes/src',root/'src/alicia_flexible_grasp_supervisor/src',root/'src/alicia_grasp_modes/tests',root/'src/alicia_flexible_grasp_supervisor/tests']:sys.path.insert(0,str(p))
blocked=[]
def guard(event,args):
 deny=event in ('socket.connect','socket.bind','subprocess.Popen','os.system')
 if event=='open' and isinstance(args[0],(str,bytes)):deny|=os.fsdecode(args[0]).startswith(('/dev/tty','/dev/serial','/dev/bus/usb','/dev/video'))
 if deny:blocked.append(event);raise RuntimeError('OFFLINE_ONLY: '+event)
sys.addaudithook(guard)
import alicia_grasp_modes
if os.environ.get('HANDOFF_CANDIDATE')=='1':alicia_grasp_modes.__path__.insert(0,str(stage/'handoff_candidate'))
import pytest
code=pytest.main(sys.argv[1:]);module=sys.modules.get('alicia_grasp_modes.station_compute_wait_producer');print('OFFLINE_EVIDENCE',json.dumps(dict(blocked_attempts=blocked,source_path=getattr(module,'__file__',None),pytest_exitcode=code)));sys.exit(code if not blocked else 99)
