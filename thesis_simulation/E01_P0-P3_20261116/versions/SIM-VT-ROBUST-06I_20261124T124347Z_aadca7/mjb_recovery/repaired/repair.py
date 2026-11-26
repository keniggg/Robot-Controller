"""Repair missing nested member reads, using only full-SHA-identical loose container aliases."""
import csv,gzip,json,collections,sys
from contextlib import ExitStack
from pathlib import Path
import scan_engine as s
D=s.D
base=s.I/'mjb_recovery/resumed'
def rows(path):
    with gzip.open(path,'rt',newline='') as f:yield from csv.DictReader(f)
def main():
    begin=s.utc()
    errors=json.loads((base/'exceptions.json').read_bytes())
    assert all(e=="'SpooledTemporaryFile' object has no attribute 'seekable'" for _,e in errors)
    wanted=collections.Counter(p.rsplit('!',1)[0] for p,e in errors)
    records=list(rows(base/'archives.csv.gz'))
    by_path={r['physical_or_virtual_archive']:r for r in records}
    by_hash={r['sha256']:r for r in records if not r['alias']}
    disk={}
    for r in records:
        if '!' not in r['physical_or_virtual_archive']: disk.setdefault(r['sha256'],r['physical_or_virtual_archive'])
    assert all(v in by_path and by_path[v]['sha256'] in disk and not by_path[v]['alias'] and n==int(by_path[v]['entries_at_this_level']) for v,n in wanted.items())
    pending=[]
    with ExitStack() as stack:
        rec=s.Recorder(stack)
        rec.seen={h:(r['physical_or_virtual_archive'],int(r['entries_at_this_level']),r['format']) for h,r in by_hash.items()}
        with (D/'recovery_sources.csv').open('w',newline='') as f:
            tab=csv.writer(f);tab.writerow(['old_container','physical_sha_matched_source','verified_sha256','size','missing_entries','new_valid_member_reads','exceptions'])
            for v,n in wanted.items():
                item=by_path[v]; key=item['sha256']; loose=Path(disk[key])
                assert s.hashfile(loose)==key
                lo=rec.count['regular_member_valid_reads'];eo=len(rec.err)
                focus=any(k.startswith(s.PREFIXES) for k in Path(v.split('!',1)[0]).parts) or Path(v.split('!',1)[0]).parent==s.SSD
                rec.seen.pop(key)
                with loose.open('rb') as fp:rec.archive(v,fp,item['format'],key,focus,1)
                tab.writerow([v,str(loose),key,loose.stat().st_size,n,rec.count['regular_member_valid_reads']-lo,len(rec.err)-eo])
        s.write(D/'exceptions.json',rec.err)
        s.write(D/'candidates.json',rec.candidates)
        s.write(D/'matches.json',rec.match)
        s.write(D/'repair_receipt.json',dict(start=begin,end=s.utc(),old_exceptions=len(errors),bad_containers=len(wanted),all_have_full_sha_matching_physical_alias=True,open_exceptions=len(rec.err),counters=dict(rec.count),before_categories=dict(rec.countmembers),matches=len(rec.match)))
    seen=collections.Counter((r['container_canonical_path']+'!'+r['member']) for r in rows(D/'members.csv.gz'))
    old=collections.Counter(p for p,e in errors)
    missing=old-seen
    assert not missing and not rec.err, (len(missing),len(rec.err))
    s.write(D/'exception_closure.json',dict(current_unresolved_exceptions=0,original_rows=len(errors),resolved_rows=sum(old.values()),resolved_container_count=len(wanted),check='Each failed archive path and full member name matched a recovered read with multiplicity, and source bytes matched the canonical SHA256.'))
    print('closed',len(errors),'from',len(wanted),'containers',dict(rec.count),'new_matches',len(rec.match),flush=True)
if __name__=='__main__':main()
