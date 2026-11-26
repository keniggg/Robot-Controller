"""One targeted test file, independent cwd/temp/cache/log; no old suite entry."""
import sys
sys.excepthook=sys.__excepthook__;sys.dont_write_bytecode=True
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'tools'),str(ROOT/'src'),str(ROOT/'tests')]
import offline_guard
import argparse
p=argparse.ArgumentParser();p.add_argument('--test',required=True);p.add_argument('--output',required=True);args=p.parse_args()
out=Path(args.output).absolute()
if ROOT/'runs' not in out.parents or any(q.is_symlink() for q in (out,)+tuple(out.parents)):
    print('invalid worker output',file=sys.stderr);sys.exit(78)
offline_guard.install(out,allowed_child_scripts=[ROOT/'src/writer_process.py'])
import os,json,time,unittest,importlib,hashlib,tempfile,resource
out.mkdir(parents=True,exist_ok=True)
for n in ('tmp','cache'):(out/n).mkdir(exist_ok=True)
os.environ.update(TEST_OUTPUT=str(out),TMPDIR=str(out/'tmp'),TEMP=str(out/'tmp'),TMP=str(out/'tmp'),XDG_CACHE_HOME=str(out/'cache'),MPLCONFIGDIR=str(out/'cache'),NUMBA_CACHE_DIR=str(out/'cache'),OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1')
tempfile.tempdir=str(out/'tmp')
class Results(unittest.TextTestResult):
    def startTest(self,test):super().startTest(test);self.ids.append(test.id())
def main():
    before=time.monotonic();module=importlib.import_module(args.test);suite=unittest.defaultTestLoader.loadTestsFromModule(module)
    Results.ids=[]
    runner=unittest.TextTestRunner(verbosity=2,resultclass=Results);r=runner.run(suite)
    loaded={k:str(Path(v.__file__).resolve()) for k,v in sys.modules.items() if getattr(v,'__file__',None) and str(ROOT) in str(v.__file__)}
    result=dict(source_kind='synthetic_fixture',scope='new targeted tests only',test_file=args.test,ids=r.ids,tests=r.testsRun,success=r.wasSuccessful(),failures=[(str(t),x) for t,x in r.failures],errors=[(str(t),x) for t,x in r.errors],skipped=r.skipped,elapsed_sec=time.monotonic()-before,cwd=os.getcwd(),module_origins=loaded,environment={k:os.environ.get(k) for k in ('TMPDIR','TEST_OUTPUT','XDG_CACHE_HOME','OPENBLAS_NUM_THREADS')},max_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,source_sha256={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for d in ('src','tests') for p in (ROOT/d).rglob('*.py')})
    (out/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    (out/'python_io.json').write_text(json.dumps(offline_guard.audit_state(),indent=2)+'\n')
    return 0 if r.wasSuccessful() else 1
if __name__=='__main__':
    try:sys.exit(main())
    except Exception as exc:print(type(exc).__name__+': '+str(exc),file=sys.stderr);sys.exit(78)
