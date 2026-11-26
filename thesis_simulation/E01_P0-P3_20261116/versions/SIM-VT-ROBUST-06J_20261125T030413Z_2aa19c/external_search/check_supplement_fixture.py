"""Small software-only scanner tests. No real MJB, model API, or Windows host access."""
import hashlib
import io
import json
from pathlib import Path
import tempfile
import zipfile
from windows_incremental import scan,PRIOR,PRIOR_SHA

def zdata(entries):
    result=io.BytesIO()
    with zipfile.ZipFile(result,'w',zipfile.ZIP_DEFLATED) as z:
        for name,data in entries:z.writestr(name,data)
    return result.getvalue()

def main():
    target=b'06J independent scanner fixture'
    digest=hashlib.sha256(target).hexdigest()
    outer=zdata([('negative.mjb',b'wrong'),('unnamed_payload',zdata([('not_the_model_filename.xyz',target)]))])
    tested={}
    with tempfile.TemporaryDirectory() as td:
        p=Path(td)/'test.data';p.write_bytes(outer);a=scan([p],{},digest)
        tested['nested_magic_and_renamed_hash']=len(a['matches'])==1 and a['matches'][0]['sha256']==digest and a['new_archives_opened']==2
        tested['same_name_miss']=len(a['similar_candidates'])==1 and a['similar_candidates'][0]['sha256']!=digest
        b=scan([p],{hashlib.sha256(outer).hexdigest():'previous selected scope'},digest)
        tested['prior_identical_archive_scope_reused']=not b['matches'] and len(b['historical_archives_reused'])==1 and b['new_archives_opened']==0
        c=scan([Path(td)/'not_present'],{},digest)
        tested['missing_location_partial']=c['status']=='PARTIAL'
        q=Path(td)/'opaque.7z';q.write_bytes(b'opaque');d=scan([q],{},digest)
        tested['unsupported_format_partial']=d['status']=='PARTIAL'
        q=Path(td)/'invalid.zip';q.write_bytes(b'PK\x03\x04broken')
        e=scan([q],{},digest);tested['corrupt_zip_partial']=e['status']=='PARTIAL'
        tested['files_unchanged']=p.read_bytes()==outer
    tested['pinned_historical_receipt']=hashlib.sha256(PRIOR.read_bytes()).hexdigest()==PRIOR_SHA
    assert all(tested.values()),tested
    out=Path(__file__).resolve().parent/'supplement_fixture_receipt.json'
    result={'scope':'Linux temporary synthetic byte fixtures only; Windows running and Windows volume membership untested','passed':sum(tested.values()),'tests':tested,'model_api_calls':0,'raw_model_files':0}
    with out.open('x',encoding='utf-8') as f:json.dump(result,f,ensure_ascii=False,indent=2);f.write('\n')
    print(result)
if __name__=='__main__':main()
