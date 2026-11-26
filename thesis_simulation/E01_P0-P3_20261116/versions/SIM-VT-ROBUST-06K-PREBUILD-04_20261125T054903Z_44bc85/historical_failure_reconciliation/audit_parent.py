#!/usr/bin/env python3
"""Read-only archive reconciliation. No import or execution of parent project code."""
import argparse,csv,hashlib,io,json,os,sqlite3,stat,sys,zipfile
from pathlib import Path
from collections import Counter
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey
H=lambda b:hashlib.sha256(b).hexdigest()
def read(p):return json.loads(p.read_bytes())
def check(test,reason):
    if not test:raise ValueError(reason)
def table(out,name,data):
    if not data:return
    with (out/name).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(data[0]));w.writeheader();w.writerows(data)
def writej(out,name,data):
    with (out/name).open('x',encoding='utf-8') as f:json.dump(data,f,indent=2,ensure_ascii=False);f.write('\n')
def manifest(b):
    entries={}
    for line in b.decode('utf-8-sig').splitlines():
        h,n=line.split('  ',1)
        check(n not in entries and not Path(n).is_absolute() and '..' not in Path(n).parts,'unexpected path')
        entries[n]=h
    return entries
def compact(d):
    return d if isinstance(d,str) else json.dumps(d,sort_keys=True,ensure_ascii=False,separators=(',',':'))
def eventverify(ev,pk,seq,prev):
    base={k:v for k,v in ev.items() if k not in ('current_event_hash','observer_signature')}
    h=H(json.dumps(base,ensure_ascii=True,allow_nan=False,sort_keys=True,separators=(',',':')).encode())
    check(ev['current_event_hash']==h and ev['previous_event_hash']==prev and ev['sequence']==seq and ev['public_key_hex']==pk,'EVENT_CHAIN')
    check(ev['domain']=='PREBUILD03/SOFTWARE_FIXTURE/OBSERVER/v1','EVENT_DOMAIN')
    Ed25519PublicKey.from_public_bytes(bytes.fromhex(pk)).verify(bytes.fromhex(ev['observer_signature']),ev['domain'].encode()+b'\0'+bytes.fromhex(h))
    return h
def audit(parent,out):
    out.mkdir(exist_ok=True);all_local={};false=[];evaluations=[];unparsable=[];records=[]
    base=manifest((parent/'SHA256SUMS').read_bytes());hm=manifest((parent/'handoff/HANDOFF_SHA256SUMS').read_bytes())
    def objects(obj,route=()):
        if isinstance(obj,dict):
            if type(obj.get('pass')) is bool and ('expected' in obj or 'observed' in obj):yield route,obj
            for k,v in obj.items():yield from objects(v,route+(str(k),))
        elif isinstance(obj,list):
            for i,v in enumerate(obj):yield from objects(v,route+(str(i),))
    for p in sorted(parent.rglob('*')):
        check(not p.is_symlink(),'unexpected symlink '+str(p))
        if not p.is_file():continue
        n=p.relative_to(parent).as_posix();b=p.read_bytes();h=H(b);all_local[n]=h
        expected=(hm.get(n[len('handoff/'):]) if n.startswith('handoff/') else base.get(n))
        check(expected==h or (not expected and n in ('SHA256SUMS','handoff/HANDOFF_SHA256SUMS')),'current sha mismatch '+n)
        records.append(dict(collection='version_tree',path=n,bytes=len(b),sha256=h,matching_local=True,member_manifest=bool(expected)))
        if n.endswith('.json'):
            try:obj=json.loads(b)
            except (ValueError,UnicodeDecodeError):
                unparsable.append(n);continue
            for keys,x in objects(obj):
                row=dict(path=n,json_location='/'.join(keys),id=x.get('id'),name=x.get('name'),expected=x.get('expected'),observed=x.get('observed'),passed=x['pass'])
                evaluations.append(row)
                if not x['pass']:false.append(row)
    local_payload={n for n in all_local if not n.startswith('handoff/') and n!='SHA256SUMS'}
    check(local_payload==set(base),'file roster missing')
    check({n[len('handoff/'):] for n in all_local if n.startswith('handoff/')}==set(hm)|{'HANDOFF_SHA256SUMS'},'handoff roster missing')
    archives=[]
    for package,csvname in [('WINDOWS_HANDOFF','WINDOWS_HANDOFF_文件清单.csv'),('CHAT_REVIEW','CHAT_REVIEW_文件清单.csv')]:
        zz=next((parent/'handoff').glob('*_'+package+'.zip'))
        listed={c['path']:c for c in csv.DictReader((parent/'handoff'/csvname).open(encoding='utf-8-sig'))}
        with zipfile.ZipFile(zz) as z:
            members=z.infolist();check(len(members)==len(set(m.filename for m in members))==len(listed),'member duplicate')
            pm=manifest(z.read('PACKAGE_SHA256SUMS'))
            check(set(listed)==set(pm)|{'PACKAGE_SHA256SUMS'},'inner package manifest')
            for mem in members:
                b=z.read(mem);h=H(b);n=mem.filename
                check(n in listed and h==listed[n]['sha256'] and len(b)==int(listed[n]['bytes']),'archive list mismatch')
                check(n=='PACKAGE_SHA256SUMS' or h==pm[n],'archive digest')
                if n!='PACKAGE_SHA256SUMS':check(n in all_local and h==all_local[n],'source mismatch '+n)
                records.append(dict(collection=package,path=n,bytes=len(b),sha256=h,matching_local=n in all_local,member_manifest=n in pm))
            if package=='WINDOWS_HANDOFF':check(set(pm)==set(base)|{'SHA256SUMS'},'full package coverage')
            archives.append(dict(package=package,sha256=H(zz.read_bytes()),size_bytes=zz.stat().st_size,members=len(listed),
                    matching_local_members=len(pm),member_CRC='verified_by_read',early_failure_receipt_contains='persistent_ledger/raw/evidence01/case_19/receipt.json' in pm,
                    early_directory_entry_contains=any('evidence01/case_19/' in k and k.endswith('0002.intent.json/') for k in listed)))
    table(out,'PARENT_ARCHIVE_MEMBER_CHECKS.csv',records)
    integrated=read(parent/'fault_injection/INTEGRATED_TEST_RESULTS.json');K=lambda n:all_local[n]
    for n,h in integrated['raw_sources'].items():check(K(n)==h,'integrated source hash')
    check([r['id'] for r in integrated['cases']]==list(range(1,44)),'integrated ids')
    evidence_index=[]
    for r in integrated['cases']:
        check(K(r['raw'])==r['raw_sha256'] and r['pass'],'integrated raw mismatch')
        s=read(parent/r['source']);rr=next(c for c in s['cases'] if c['id']==r['id'])
        check(all(rr[k]==r[k] for k in ('raw','pass','expected','observed','name')),'case differs across sources')
        evidence_index.append(dict(phase='final_integrated',id=r['id'],case=r['name'],expected=compact(r['expected']),observed=compact(r['observed']),
                pass_flag=r['pass'],classification='documented rollback gap' if r['id']==36 else 'registered software expectation observed',
                receipt=r['raw'],sha256=K(r['raw']),source_group=r['source']))
    versions=[];key='persistent_ledger/raw/'
    for label in ('evidence01','evidence02','sealed'):
        cp=parent/key/label/'case_19';root=next((cp/'local').iterdir());rece=read(cp/'receipt.json')
        q=root/'0002.intent.json';st=q.lstat();rows=[]
        with sqlite3.connect((cp/'witness/witness.sqlite').absolute().as_uri()+'?mode=ro&immutable=1',uri=True) as conn:
            rows=[json.loads(t[0]) for t in conn.execute('SELECT receipt FROM events ORDER BY seq')]
        local_raw=read(root/'0001.committed.json')
        check([r['kind'] for r in rows]==['REQUEST','CRASH'] and local_raw==rows[0],'ledger and witness mismatch')
        pk=rows[0]['public_key_hex'];prev='0'*64
        for n,r in enumerate(rows,1):prev=eventverify(r,pk,n,prev)
        entry=dict(run=label,request=read(root/'0001.intent.json'),request_sha256=K((root/'0001.intent.json').relative_to(parent).as_posix()),
                outcome=rece['observed'],passed=rece['pass'],expected=rece['expected'],ack=rece['evidence']['acknowledged'],
                repeat=rece['evidence']['new_attempt'],fault=read(root/'fault.json'),target=str(q.relative_to(parent)),
                target_kind='directory' if stat.S_ISDIR(st.st_mode) else 'regular_file',entry_lstat_mode=oct(st.st_mode),target_regular_bytes=st.st_size if stat.S_ISREG(st.st_mode) else None,
                target_sha256=H(q.read_bytes()) if q.is_file() else None,empty_directory=(list(q.iterdir())==[] if q.is_dir() else None),
                sqlite_file=str((cp/'witness/witness.sqlite').relative_to(parent)),sqlite_sha256=K((cp/'witness/witness.sqlite').relative_to(parent).as_posix()),
                signed_events=[{k:r[k] for k in ('sequence','kind','monotonic_ns','current_event_hash','process_identity','observer_identity','event_id')} for r in rows],
                sha256_receipt=K((cp/'receipt.json').relative_to(parent).as_posix()),signed_events_verified_test_domain=2)
        versions.append(entry)
        evidence_index.append(dict(phase=label,id=19,case=rece['name'],expected=rece['expected'],observed=rece['observed'],pass_flag=rece['pass'],classification='development setup intercepted by earlier guard' if not rece['pass'] else 'induced local write failure observed',receipt=str((cp/'receipt.json').relative_to(parent)),sha256=entry['sha256_receipt'],source_group=key+label+'/index.json'))
    check(len({x['request_sha256'] for x in versions})==len({x['expected'] for x in versions})==1,'setup request/expectation diverged')
    table(out,'FAULT_EVIDENCE_INDEX.csv',evidence_index)
    writej(out,'CASE_19_EVIDENCE.json',dict(case=19,runs=versions,final_source_sha256={k:all_local[k] for k in ('persistent_ledger/test_transactions.py','persistent_ledger/transaction.py','persistent_ledger/summarize.py','observer/protocol.py','observer/service.py','fault_injection/aggregate.py')},early_exact_driver_bytes='NOT_ARCHIVED_IN_THIS_PARENT',old_internal_exception_matcher='UNVERIFIED',official_build_budget=0))
    writej(out,'HISTORICAL_AUDIT_RECEIPT.json',dict(parent=parent.name,root_manifest_sha256=all_local['SHA256SUMS'],
       handoff_manifest_sha256=all_local['handoff/HANDOFF_SHA256SUMS'],tree_regular_files=len(all_local),root_payload_files=len(base),handoff_listed=len(hm),
       archives=archives,compared_rows=len(records),regular_json_files=sum(n.endswith('.json') for n in all_local),non_parseable_json_files=unparsable,
       nested_boolean_test_records=len(evaluations),explicit_false_results=false,final_integrated_unique_cases=len(integrated['cases']),source_groups=len(integrated['raw_sources']),
       false_note='counted only pass=false in structured software test results; expected denials and synthetic flags are not failed test outcomes',
       historical_steps_executed=0,historical_tests_rerun=0,xml_loads=0,scope='targeted read-only verification of the complete specific parent directory and both handoff archives'))
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('parent',type=Path);ap.add_argument('out',type=Path);a=ap.parse_args();audit(a.parent.resolve(),a.out.resolve())
