"""Exercise observed native counter failures through the actual parent and persistent ledger."""
import json,uuid,sys
from pathlib import Path
from parent_cases import ROOT,base_environment,issue,FixtureParent,write_new
def main():
    folder=Path(sys.argv[1]).resolve();folder.mkdir(parents=True)
    summary=[]
    for mode in ('crash','second','unknown'):
        directory=folder/mode;directory.mkdir()
        trial=str(uuid.uuid4());nonce=uuid.uuid4().hex
        ticket,key=issue(base_environment(),trial,nonce)
        parent=FixtureParent(directory,ticket,key,trial,nonce,json.loads((ROOT/'counter_integration/profile.json').read_bytes()))
        r=parent.run(mode)
        events=parent.tx.events if parent.tx else []
        n=sum(e['kind']=='STEP_ENTRY' for e in events); returns=sum(e['kind']=='STEP_RETURN' for e in events)
        expected={'crash':(1,0,'OUTCOME_UNKNOWN'),'second':(1,1,'PERMANENTLY_CLOSED'),'unknown':(0,0,'PERMANENTLY_CLOSED')}[mode]
        good=(n,returns,r['status'])==expected
        summary.append({'native_fixture':mode,'signed_entries':n,'signed_returns':returns,'observed':r['status'],
                        'reason':r['reason'],'expected':expected,'pass':good,'raw':str((directory/'parent_result.json').relative_to(ROOT))})
    write_new(folder/'results.json',{'cases':summary,'real_steps':0})
    print(json.dumps(summary));return int(not all(c['pass'] for c in summary))
if __name__=='__main__':raise SystemExit(main())
