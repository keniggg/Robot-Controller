"""Create one current, bounded grant per named offline test; production identifiers absent."""
from common import *
import uuid
from identity import derive
def main():
    identity=derive();store(N/'identity_receipt.json',identity);grants={}
    for case in ['normal','stale_feedback','timeout','parent_disconnect','log_failure','wrong_trial','missing_fcl','kill_monitor','old_queue','duplicate_stop','concurrent_probe',
                 'wrong_model','missing_identity','wrong_path','wrong_terminal','wrong_controller','wrong_abi','integration_request','dispatch_request','resume_request']:
        t=uuid.uuid4().hex;g=dict(trial=t,case=case,scope='06F_zero_step_software_test',intent='ZERO_MOTION_PREFLIGHT',
            project=ROOT.name,identities=identity['identities'].copy(),ABI_sha256=identity['ABI_sha256'],native_library=identity['native_library'])
        if case=='missing_identity':del g['identities']['scene_hash']
        if case=='wrong_abi':g['ABI_sha256']='0'*64
        for name,k in [('wrong_model','model_hash'),('wrong_path','bench_path_hash'),('wrong_terminal','terminal_set_hash'),('wrong_controller','controller_hash')]:
            if name==case:g['identities'][k]='0'*64
        if case in ('integration_request','dispatch_request','resume_request'):g['intent']={'integration_request':'INTEGRATE','dispatch_request':'ACTUATOR_DISPATCH','resume_request':'RESUME'}[case]
        grants[t]=g
    store(N/'grants.json',grants)
    with (N/'pins.py').open('x') as f:f.write('ROOT_RECEIPT_SHA='+repr(sha(N/'identity_receipt.json'))+'\nTEST_GRANTS_SHA='+repr(sha(N/'grants.json'))+'\n')
    (W/'sessions').mkdir(exist_ok=True);print('Current identity and 20 single-use zero-step test grants',sha(N/'identity_receipt.json'))
if __name__=='__main__':main()
