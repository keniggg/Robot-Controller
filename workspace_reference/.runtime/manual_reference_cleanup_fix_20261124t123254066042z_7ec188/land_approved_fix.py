import hashlib
import json
import os
from pathlib import Path
import stat
import subprocess
import sys

stage = Path(__file__).resolve().parent
plan = json.loads((stage / 'plan.json').read_bytes())
work = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
source, candidate = Path(plan['source']), Path(plan['candidate'])
digest = lambda data: hashlib.sha256(data).hexdigest()
assert not source.is_symlink() and source.is_file()
old, new = source.read_bytes(), candidate.read_bytes()
assert digest(old) == plan['expected_source_sha256']
assert digest(new) == plan['expected_candidate_sha256']
compile(new, str(source), 'exec')
sys.path.insert(0, str(work / 'tools'))
from experiment_storage import select
store = select('ssd', config_path=work / '.runtime/experiment_storage.json')
out = store.maintenance_root / plan['run_id']
identity = store.validate(out)
assert identity['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
out.mkdir(exist_ok=False)
plan['out'] = str(out)
(stage / 'plan.json').write_text(json.dumps(plan, ensure_ascii=False, indent=2) + '\n')

def git(*args):
    return subprocess.check_output(['git', '-C', str(work), *args])

branch, head = git('branch', '--show-current').decode().strip(), git('rev-parse', 'HEAD').decode().strip()
existing_diff, index_diff = git('diff', '--binary'), git('diff', '--cached', '--binary')
changed = git('diff', '--name-only', '-z').decode().split('\0')
preserved = {name: digest((work / name).read_bytes()) for name in changed if name and work / name != source}
mode = stat.S_IMODE(source.stat().st_mode)
backup = out / 'motion_gateway_node.before.py'
with backup.open('xb') as stream:
    stream.write(old)
os.chmod(backup, mode)
assert digest(backup.read_bytes()) == digest(old)
for name, data in [('existing_unstaged.patch', existing_diff), ('existing_index.patch', index_diff)]:
    with (out / name).open('xb') as stream:
        stream.write(data)
authorization = dict(user_instruction=plan['user_instruction'], approved_attempts=1,
                     branch=branch, head=head, source=str(source), source_before_sha256=digest(old),
                     candidate=str(candidate), approved_sha256=digest(new),
                     backup=str(backup), original_mode=oct(mode), storage=identity,
                     preexisting_changed_files=preserved, index_diff_sha256=digest(index_diff),
                     scope='Approved same-word manual cleanup fix; no gate or motion parameter changes')
with (out / 'authorization_and_backup.json').open('x') as stream:
    json.dump(authorization, stream, ensure_ascii=False, indent=2)

assert source.read_bytes() == old
temporary = source.with_name(source.name + '.approved-cleanup.pending')
with temporary.open('xb') as stream:
    stream.write(new)
os.chmod(temporary, mode)
assert source.read_bytes() == old
os.replace(temporary, source)
assert digest(source.read_bytes()) == plan['expected_candidate_sha256']
assert git('diff', '--cached', '--binary') == index_diff
assert git('branch', '--show-current').decode().strip() == branch
assert git('rev-parse', 'HEAD').decode().strip() == head
assert all(digest((work / name).read_bytes()) == sha for name, sha in preserved.items())
patch = subprocess.run(['diff', '-u', str(backup), str(source)], capture_output=True, check=False)
assert patch.returncode == 1
with (out / 'actual_gateway_change.patch').open('xb') as stream:
    stream.write(patch.stdout)
receipt = dict(status='source_written_not_runtime_loaded', source=str(source),
               before_sha256=digest(old), after_sha256=digest(source.read_bytes()),
               backup=str(backup), mode_preserved=stat.S_IMODE(source.stat().st_mode) == mode,
               existing_changes_preserved=True, index_unchanged=True,
               driver_restarted=False, new_grasp_started=False)
with (out / 'SOURCE_LANDED.json').open('x') as stream:
    json.dump(receipt, stream, ensure_ascii=False, indent=2)
print(json.dumps(dict(out=str(out), **receipt), ensure_ascii=False))
