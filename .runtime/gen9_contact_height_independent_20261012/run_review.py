from pathlib import Path
import contextlib
import hashlib
import json
import sys
import pytest

output = Path(sys.argv[1])
assert Path('/media/zhuyupei/SanStand').is_mount()
assert str(output).startswith('/media/zhuyupei/SanStand/')
output.mkdir(exist_ok=False)
test = Path(__file__).with_name('test_gen9_height_three_build_independent.py')
with (output/'pytest.log').open('x') as log, contextlib.redirect_stdout(log), contextlib.redirect_stderr(log):
    code = pytest.main(['-q', '-p', 'no:cacheprovider', '--junitxml='+str(output/'pytest.xml'), str(test)] + sys.argv[2:])
module = sys.modules['test_remote_modes'].module
sources = [Path(module.original.__file__), Path(module.__file__),
           Path(sys.modules['alicia_grasp_modes.observe_return_remote'].__file__), test]
report = dict(returncode=code, files={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},
              test_scope=['src/alicia_flexible_grasp_supervisor/tests/'+test.name],
              no_live_ros_or_http=True)
(output/'imports.json').write_text(json.dumps(report, indent=2)+'\n')
print('\n'.join((output/'pytest.log').read_text().splitlines()[-40:]))
print(json.dumps(report, indent=2))
raise SystemExit(code)
