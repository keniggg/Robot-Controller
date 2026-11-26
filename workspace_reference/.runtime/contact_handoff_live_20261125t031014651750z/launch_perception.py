import json, os, sys
from pathlib import Path
spec = json.loads(Path(sys.argv[1]).read_text())
os.chdir(spec["cwd"])
os.execve(spec["exe"], [spec["exe"]] + spec["argv"], spec["env"])
