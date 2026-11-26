"""Use the same parent/transaction and native GDB counter as the integrated positive fixture."""
import argparse,csv,json,sys,uuid
from pathlib import Path
D=Path(__file__).resolve().parent;ROOT=D.parent
sys.path.insert(0,str(ROOT/'tests'))
from parent_cases import issue,base_environment,FixtureParent
def main():
 parser=argparse.ArgumentParser();parser.add_argument('--out',type=Path,required=True);op=parser.parse_args().out.resolve()
 op.mkdir(exist_ok=False); profile=json.loads((D/'profile.json').read_bytes());cases=[]
 tests=[
  (11,'counter_not_registered','noreg','COUNTER_NOT_REGISTERED',0,0),
  (12,'missing_trycompile_stop','missing_site','STOP_TABLE_INCOMPLETE',0,0),
  (13,'unknown_data','unknown','UNKNOWN_OR_MAIN_DATA',0,0),
  (14,'main_misclassified','main','FORBIDDEN_MAIN_DATA',0,0),
  (15,'duplicate_allocation','reallocate','ALLOC_OVERLAP',0,0),
  (16,'second_body','second','SECOND_OR_UNBUDGETED_STEP',1,1),
  (17,'return_lost','lost_return','MISSING_RETURN_RECORD',1,0),
  (18,'crash_after_entry','crash','CHILD_EXIT_79',1,0)]
 for id,name,inject,reason,entries,returns in tests:
    directory=op/name;directory.mkdir()
    trial=str(uuid.uuid4());nonce=uuid.uuid4().hex
    receipt,key=issue(base_environment(),trial,nonce)
    parent=FixtureParent(directory,receipt,key,trial,nonce,profile)
    outcome=parent.run(inject);result=outcome['counter_result'] or {}
    status='OUTCOME_UNKNOWN' if id in (17,18) else 'BLOCKED'
    checks=(result.get('status')==status and result.get('admitted_entries')==entries and
            result.get('normal_returns')==returns and result.get('reason')==reason and
            outcome.get('status') not in ('COMPLETED_SOFTWARE_FIXTURE',None))
    if id in (17,18):checks=checks and outcome['status']=='OUTCOME_UNKNOWN'
    cases.append(dict(id=id,name=name,expected=dict(counter=status,reason=reason,entries=entries,returns=returns),
     observed=dict(parent_outcome=outcome['status'],counter=result.get('status'),reason=result.get('reason'),
      entries=result.get('admitted_entries'),returns=result.get('normal_returns'),source='live SDK-free child, independent GDB and parent transaction'),
     raw=str((directory/'parent_result.json').relative_to(ROOT)),**{'pass':checks}))
 cases+=json.loads((ROOT/'positive_build_link/fixture/cases.json').read_text())
 obj={'cases':cases,'actual_mj_step':0}
 (op/'tests.json').write_text(json.dumps(obj,indent=2)+'\n')
 print([(c['id'],c['pass'],c['observed'].get('reason')) for c in cases])
 assert all(c['pass'] for c in cases)
if __name__=='__main__':main()
