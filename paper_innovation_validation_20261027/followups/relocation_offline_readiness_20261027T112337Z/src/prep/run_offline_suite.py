"""Post-relocation research suite entry, independent of cwd."""
import runpy
import sys
from pathlib import Path
sys.excepthook=sys.__excepthook__
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from research_paths import layout
code,followup,run,cfg=layout()
sys.argv=[str(followup/'tools/run_regression.py'),'--variant',cfg['version']]+sys.argv[1:]
sys.path.insert(0,str(followup/'tools'))
runpy.run_path(str(followup/'tools/run_regression.py'),run_name='__main__')
