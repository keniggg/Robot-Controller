"""Copy only the parent bytes actually consumed by this supervisor."""
import hashlib,json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
V=ROOT.parent
N={'02':'SIM-VT-ROBUST-06K-PREBUILD-02_20261125T045822Z_a27c29','A':'SIM-VT-ROBUST-06K-APPROVAL_20261125T043209Z_e720da','K':'SIM-VT-ROBUST-06K_20261125T033326Z_ba3d6e','J':'SIM-VT-ROBUST-06J_20261125T030413Z_2aa19c'}
def sha(b):return hashlib.sha256(b).hexdigest()
def write(n,data):
    p=ROOT/n;p.parent.mkdir(exist_ok=True,parents=True);p.open('xb').write(data)
def out(n,x):write(n,(json.dumps(x,ensure_ascii=False,indent=2)+'\n').encode())
if __name__=='__main__':
    p=V/N['02']; ledger=(p/'SHA256SUMS').read_bytes()
    assert sha(ledger)=='f1f7824c52ec8d536f46a90a96e86e21118f23242b429870f1b4b1f2f4de9b11'
    pins={x[66:]:x[:64] for x in ledger.decode().splitlines()}
    rows=[]
    def item(code,n,copy=None,expect=None):
        f=V/N[code]/n;b=f.read_bytes();h=sha(b)
        if expect and expect!=h:raise ValueError(n)
        if copy:write(copy,b)
        rows.append({'source':str(f),'sha256':h,'size':len(b),'package_member':copy,'parent':N[code]})
        return b
    item('02','SHA256SUMS','source/previous_SHA256SUMS',sha(ledger))
    for n in ['SOURCE_FREEZE_FINAL.json','BUILD_TOOLCHAIN_IDENTITY.json','ISOLATION_FINAL_CHECK.json','APPROVAL_RECEIPT_STATUS.json','audit/precheck_host.json','tests/regression_summary.json','freeze_env/inputs/model.xml','counter_link/static_audit.json','approval/integration.py','audit/portable_verify.py','audit/seal.py']:
        where={'audit/portable_verify.py':'audit/portable_verify.py','audit/seal.py':'audit/seal.py','approval/integration.py':'source/approval/integration.py'}.get(n,'source/previous/'+n)
        item('02',n,where,pins[n])
    for n in ['review/receipt_review.py','review/execution_lock.py','APPROVAL_RECEIPT_SCHEMA.json','APPROVAL_STATUS.json','BUILD_STEP_BUDGET_REQUEST.md','tests/lock_tests.json','EXECUTION_LOCK_STATUS.json']:
        item('A',n,'source/approval/'+n,pins['approval/'+n])
    item('A','SHA256SUMS','source/approval/parent_SHA256SUMS',pins['approval/parent_SHA256SUMS'])
    item('K','admission/BUILD_STEP_BUDGET_REQUEST.md',None,pins['approval/BUILD_STEP_BUDGET_REQUEST.md'])
    item('J','certificate_rebinding_matrix.csv',None,pins['certificates/parent/certificate_rebinding_matrix.csv'])
    src=json.loads((ROOT/'source/previous/SOURCE_FREEZE_FINAL.json').read_bytes())
    recipe=json.dumps(src['canonical_source_recipe'],sort_keys=True,separators=(',',':')).encode()
    assert sha(recipe)==src['source_recipe_sha256'];write('source/recipe.canonical',recipe)
    out('source/consumed_inputs.json',rows)
    out('PARENT_VERSION_BINDING.json',{'versions':N,'previous_version_inventory_sha256':sha(ledger),'inherits':{'source_registrations':54,'stl':10,'toolchain_records':31,'approval_faults':28,'prebuild02_required_faults':20},'rescans':0,'prior_suite_rerun':False,'source_mismatches':[]})
    out('INTEGRATION_SCOPE.json',{'request_id':'06K-ba3d6e-build-01','production_budget':0,'trust_status':'NOT_FOUND','allowed':['unloaded ET_REL inspection','no-model fixture','debugger observations','zero-step interface','file hash checking'],'real_xml_loads':0,'real_xml_compiles':0,'real_trycompile_calls':0,'real_mj_step_calls':0,'new_mjb':0,'main_steps':0,'formal_trials':0,'motion':0,'dispatch':0,'hardware':0,'rgbd':0,'yolo':0,'formal_grants':0,'M0_M6':'HOLD'})
