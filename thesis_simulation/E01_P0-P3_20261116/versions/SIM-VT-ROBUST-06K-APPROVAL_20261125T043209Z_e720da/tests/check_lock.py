"""Only review data and call the waiting-package denial CLI. No signing functions or model APIs."""
import hashlib
import json
import subprocess
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'review'))
import receipt_review as rr

def run():
    rows=[]
    def check(name, ok):
        rows.append({"case":name,"pass":bool(ok)})
        if not ok:
            raise AssertionError(name)
    def rejected(name, func):
        try:
            func()
        except ValueError:
            check(name, True)
        else:
            check(name, False)
    def cli(name, script, args, rc, expected):
        proc=subprocess.run([sys.executable,'-B',str(ROOT/'review'/script),*args],capture_output=True,text=True)
        data=json.loads(proc.stdout)
        check(name,proc.returncode==rc and all(data.get(k)==v for k,v in expected.items()))
    cli('无回执', 'receipt_review.py',[],3,{'review_status':'NOT_FOUND','execution_enabled':False})
    cli('指定文件缺失', 'receipt_review.py',['--receipt',str(ROOT/'tests/absent_receipt.json')],3,{'review_status':'NOT_FOUND','execution_enabled':False})
    for name,file in [('申请书','BUILD_STEP_BUDGET_REQUEST.md'),('状态文件','APPROVAL_STATUS.json'),
                     ('技术回执','evidence/parent_isolation_status.json'),('历史签名','tests/historical_release_signature.json')]:
        cli(name+'不授予预算','receipt_review.py',['--receipt',str(ROOT/file)],3,
            {'review_status':'REJECTED','execution_enabled':False,'effective_build_budget':0})
    rejected('重复字段',lambda:rr.strict_json(b'{"a":0,"a":1}'))
    claim_rule=rr.SCHEMA['properties']['claim']
    required=set(claim_rule['required'])
    check('所有独立审批字段必需', {'request_id','approver_id','approved_at','time_basis','budget','source_reference','public_key_sha256'}<=required)
    r=claim_rule['properties']['budget']; req=json.loads((ROOT/'APPROVAL_STATUS.json').read_text())['requested_budget']
    rr.validate(req,r)
    check('申请上限字段通过单独的结构验证',True)
    for k,limit in req.items():
        rejected('预算越界_'+k,lambda k=k,limit=limit:rr.validate(dict(req,**{k:limit+1}),r))
    rejected('布尔型预算',lambda:rr.validate(dict(req,trycompile_temporary_mj_step=True),r))
    rejected('负预算',lambda:rr.validate(dict(req,trycompile_temporary_mj_step=-1),r))
    sig=json.loads((ROOT/'tests/historical_release_signature.json').read_text())
    key=(ROOT/'tests/historical_release.pub').read_bytes()
    check('历史发布公钥独立识别',hashlib.sha256(key).hexdigest() in rr.EXCLUDED_KEYS)
    rr.verify_signature(key,rr.canonical(sig['claim']),bytes.fromhex(sig['signature_hex']))
    check('历史发布签名原字节可验证',True)
    rejected('同一历史签名遇消息改动',lambda:rr.verify_signature(key,rr.canonical(sig['claim'])+b' ',bytes.fromhex(sig['signature_hex'])))
    rejected('历史签名域不适用',lambda:rr.validate(sig['claim']['domain'],claim_rule['properties']['domain']))
    for label,args in [('默认',[]),('申请正预算',['--budget','1']),('冒用已批准参数',['--approved','--execute']),
                       ('伴随原申请书',['--receipt',str(ROOT/'BUILD_STEP_BUDGET_REQUEST.md')])]:
        cli('等待入口_'+label,'execution_lock.py',args,77,{'decision':'DENY','effective_build_budget':0,'dispatch':False})
    return {'scope':'offline software checks, no new approval/signature or model execution',
            'cases':rows,'total':len(rows),'passed':sum(r['pass'] for r in rows),
            'real_independent_approval_positive_case':'UNAVAILABLE_NO_RECEIPT','real_model_calls':0}
if __name__=='__main__':
    print(json.dumps(run(),ensure_ascii=False,indent=2))
