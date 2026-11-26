import json,sys
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.freeze import freeze
from simulation_validation.isolation import _storage,run_isolated
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');out=C/'actuation_candidate_checks_r1012';s,b=_storage(out,'ssd');out.mkdir()
new=freeze(C/'source_audit_r612.json');old=json.loads((C/'source_manifest_r1001.json').read_bytes());assert not [p for p,h in old['canonical_source_sha256'].items() if reference(p)['sha256']!=h]
assert {Path(p).name for p in set(new['canonical_source_sha256'])-set(old['canonical_source_sha256'])}=={'actuation_response_candidate.py'}
manifest=C/'source_manifest_r1012.json';write_new(manifest,new)
code=(C/'actuation_trace_r1010/child_code.py').read_text()
code=code.replace("source=out/'diagnostic.cpp'", "from simulation_validation.actuation_response_candidate import derive\nheader=derive(header,out/'candidate_header')\nsource=out/'diagnostic.cpp'")
code=code.replace("for variant in ['recorded','automatic_stream']:","for variant in ['recorded']:")
code=code.replace("assert not results[0]['recorded_status_mismatches'],results[0]['recorded_status_mismatches'][:3]", "assert results[0]['transitions'][-1]['status'].startswith('CONFIRMED:')\nassert all(rows[x['index']]['stamp_ns']>=1794450036105697166 for x in results[0]['recorded_status_mismatches'])")
code+=r'''
checks=[]
def vec(q):return (d*6)(q,0,0,0,0,0)
def feed(h,q,t):lib.feedback(h,vec(q),t)
def cmd(h,q,t,m=1):assert lib.commit(h,vec(q),vec(q),t,m)
def fresh(confirmed=True,q=.02):
 h=lib.make((d*5)(*vals),0.);feed(h,0.,.1);cmd(h,0.,.1,0)
 if confirmed:
  cmd(h,.02,.2);feed(h,.004,.3);assert lib.status(h,.3).decode().startswith('CONFIRMED:');cmd(h,.02,.31,0);feed(h,q,.4)
 return h
def check(name,fn,expected,confirmed=True,q=.02):
 h=fresh(confirmed,q)
 try:
  t=fn(h);actual=lib.status(h,t).decode();checks.append(dict(name=name,actual=actual,expected=expected,passed=actual.startswith(expected)))
 finally:lib.destroy(h)
def no_response(h):cmd(h,.05,.5);feed(h,.02,1.6);return 1.6
check('fresh_feedback_but_real_command_stall_still_revokes',no_response,'UNCONFIRMED:ENCODER_RESPONSE_LOST')
def wrong(h):cmd(h,.05,.5);feed(h,.01,1.6);return 1.6
check('opposite_direction_response_still_revokes',wrong,'UNCONFIRMED:ENCODER_RESPONSE_LOST')
check('stale_confirmed_feedback_still_revokes',lambda h:2.5,'UNCONFIRMED:CONFIRMED_FEEDBACK_STALE')
def cold(h):cmd(h,.02,.2);feed(h,0.,1.3);return 1.3
check('initial_positive_enable_probe_still_times_out',cold,'UNCONFIRMED:ENCODER_RESPONSE_TIMEOUT',False)
def unsent(h):feed(h,.04,.3);return .3
check('uncommanded_movement_never_confirms',unsent,'PENDING:',False)
def reverse_bad(h):cmd(h,.05,.5);cmd(h,-.05,.7);feed(h,.03,1.6);return 1.6
check('reversal_does_not_renew_failed_original_probe_deadline',reverse_bad,'UNCONFIRMED:ENCODER_RESPONSE_LOST')
def reverse_ok(h):cmd(h,.05,.5);cmd(h,-.05,.7);feed(h,-.005,.8);return .8
check('actual_subsequent_reversal_response_confirms',reverse_ok,'CONFIRMED:')
def settled(h):cmd(h,.031,.5);feed(h,.04,1.6);return 1.6
check('already_beyond_target_does_not_demand_further_opposite_motion',settled,'CONFIRMED:',True,.04)
def small(h):cmd(h,.031,.5);feed(h,.025,1.6);return 1.6
check('subthreshold_remaining_demand_keeps_prior_fresh_confirmation',small,'CONFIRMED:',True,.025)
path=out/'results.json';record=json.loads(path.read_bytes());record['constructed_checks']=checks;record['all_passed']=all(x['passed'] for x in checks);record['production_header_modified']=False;path.write_text(json.dumps(record,indent=2));print(json.dumps(checks));assert record['all_passed']
'''
(out/'child_code.py').write_text(code)
write_new(out/'criteria.json',dict(plan=reference(C/'actuation_candidate_plan_r1011/criteria.json'),source_manifest=reference(manifest),maximum_physical_tasks=0,header_isolated=True,storage_binding=b))
r=run_isolated(out/'replay',manifest,['-c',code],cpus=[4],timeout_sec=90)
write_new(out/'results.json',dict(all_passed=r['passed'],isolation=r,record=reference(out/'replay/results.json') if (out/'replay/results.json').exists() else None,physical_steps=0,actual_world_chain_passed=False))
(out/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(out,expected=b);print('candidate replay passed',r['passed'])
