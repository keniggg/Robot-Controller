from pathlib import Path
import json,time
class PauseRequested(RuntimeError):pass
def check(root):
 root=Path(root);p=json.loads((root/'deadline_policy.json').read_text())
 if (root/'pause_latch.json').exists() or (root/'logs/USER_PAUSE_REQUESTED.json').exists() or (p.get('active') and time.time()>=p['deadline_epoch']):raise PauseRequested('user50minute_deadline_pause')
