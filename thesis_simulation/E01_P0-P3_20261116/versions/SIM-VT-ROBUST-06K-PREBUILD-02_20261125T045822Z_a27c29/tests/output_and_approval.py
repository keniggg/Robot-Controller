"""New #13, #14, #20 software fixtures. Never construct, sign or load a MuJoCo model."""
import hashlib,json,os,sys,tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'quarantine'),str(ROOT/'approval')]
import verify_output as output
import integration as approval
def test():
    cases=[]
    def note(i,title,expected,actual):
        row={'id':i,'case':title,'expected':expected,'observed':actual,'pass':actual==expected}
        cases.append(row)
        if not row['pass']:raise AssertionError(row)
    with tempfile.TemporaryDirectory() as td:
        top=Path(td)
        for tag in ('baseline','hash','replace','reused'):
            unit=top/tag;unit.mkdir();q=unit/'closed';q.mkdir();p=q/'fixture.payload'
            data=b'06K opaque software sample; no model bytes';p.write_bytes(data);st=q.stat()
            binding={'schema':'06K/closed-output/v1','build_id':'TEST_BYTES_ONLY','request_id':output.REQUEST,'source_recipe_sha256':output.RECIPE,
                'name':p.name,'scope':output.SYNTHETIC,'sha256':hashlib.sha256(data).hexdigest(),
                'directory_identity':{'dev':st.st_dev,'ino':st.st_ino},'file_identity':output.identity(p.stat())}
            if tag=='hash':binding['sha256']='0'*64
            if tag=='replace':
                swap=q/'other.payload';swap.write_bytes(data);os.replace(swap,p)
            claim=unit/'test_claim.json';raw=json.dumps(binding).encode();claim.write_bytes(raw)
            attempt=unit/'custody';pin=hashlib.sha256(raw).hexdigest()
            result=output.run(q,attempt,claim,pin,fixture=True)
            if tag=='baseline':note('Q0','independent byte readback','BYTE_CUSTODY_VERIFIED',result['status'])
            if tag=='hash':note(13,'expected output digest differs','OUTPUT_DIGEST_MISMATCH',result.get('reason'))
            if tag=='replace':note(14,'replace closed inode with identical payload','OUTPUT_FILE_REPLACED',result.get('reason'))
            if tag=='reused':
                try:output.run(q,attempt,claim,pin,fixture=True);observed='SECOND_CUSTODY'
                except FileExistsError:observed='ALREADY_ATTEMPTED'
                note('Q1','reuse reserved custody directory','ALREADY_ATTEMPTED',observed)
            assert (attempt/'raw_claim.json').read_bytes()==raw
        original=approval.inspect()
        schema=json.loads((ROOT/'approval/APPROVAL_RECEIPT_SCHEMA.json').read_text())
        props=schema['properties']['claim']['properties']
        fixture={k:v['const'] for k,v in props.items() if 'const' in v}
        # This incomplete-trust protocol fixture has no issuer or signature of legal effect.
        fixture.update(approver_id='SOFTWARE_FIXTURE_NOT_A_PERSON',source_reference='test-only fixture',
            approved_at='1970-01-01T00:00:00Z',public_key_sha256='0'*64,budget=original['requested_budget'])
        path=top/'unsigned_test_fields.json'
        path.write_text(json.dumps({'claim':fixture,'signature_algorithm':'Ed25519','signature_hex':'0'*128}))
        observed=approval.inspect(path,None,None)
        note(20,'schema-shaped fixture with no registered external public key','TRUST_SOURCE_UNBOUND',observed['review_status'])
        assert observed['effective_budget']['trycompile_temporary_mj_step']==0 and observed['execution_enabled'] is False
    return {'cases':cases,'scope':'opaque bytes and unsigned software fixture','new_model_files':0,'executions':0}
if __name__=='__main__':print(json.dumps(test(),indent=2))
