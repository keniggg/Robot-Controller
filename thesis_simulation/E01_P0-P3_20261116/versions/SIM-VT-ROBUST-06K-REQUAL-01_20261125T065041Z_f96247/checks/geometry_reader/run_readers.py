"""Recheck affected frozen readers only. Model observation, source inputs and pin do not change."""
import argparse,hashlib,json,os,subprocess,sys
from pathlib import Path
here=Path(__file__).resolve().parent
sys.path.insert(1,str(here.parent/'base'))
if __name__=='__main__':
    if len(sys.argv)>1 and sys.argv[1] in ('model_structure','geometry_136','fcl_85'):
        from evidence import main
        raise SystemExit(main(sys.argv.pop(1)))
    p=argparse.ArgumentParser();p.add_argument('manifest',type=Path);p.add_argument('out',type=Path);a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    sha=hashlib.sha256(a.manifest.read_bytes()).hexdigest()
    results={}
    for stage in ('model_structure','geometry_136','fcl_85'):
        command=[sys.executable,'-B',__file__,stage,'--manifest',str(a.manifest.resolve()),'--manifest-sha256',sha,'--ledger',str(a.out/'ledger')]
        r=subprocess.run(command,capture_output=True,text=True)
        (a.out/(stage+'.log')).write_text(r.stdout+r.stderr)
        rr=json.loads((a.out/'ledger'/stage/sha/'result.json').read_bytes())
        results[stage]=dict(status=rr['status'],values=rr.get('values'),reason=rr.get('reason'),returncode=r.returncode)
    (a.out/'results.json').write_text(json.dumps(results,indent=2)+'\n')
    print({s:v['reason'] or v['status'] for s,v in results.items()})
    sys.exit(any(r['returncode'] for r in results.values()))
