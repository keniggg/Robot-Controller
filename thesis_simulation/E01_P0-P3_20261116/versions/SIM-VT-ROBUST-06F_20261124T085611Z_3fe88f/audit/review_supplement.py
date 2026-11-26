"""Treat all ZIP members as evidence bytes. Independently recompute digest and cross references."""
import csv, hashlib, io, math, shutil, sys, zipfile
from pathlib import Path, PurePosixPath
from common import *
def main():
    name='ROBUST_06E_CHAT_REVIEW_20261124T084257Z_SUPPLEMENT.zip'
    p=VERS.parent.parent/name
    assert digest(p)=='48e0492da6ed1e2d32fcf2577e2d1df1d9c2b81447ab435bab0f1d064e76802c'
    def sha(b):return hashlib.sha256(b).hexdigest()
    checks=[]
    with zipfile.ZipFile(p) as z:
        assert not z.testzip()
        expected={n:h for h,n in (line.split('  ',1) for line in z.read('SHA256SUMS').decode('utf-8-sig').splitlines())}
        assert set(expected)|{'SHA256SUMS'}==set(z.namelist()) and len(z.namelist())==len(expected)+1
        def zrows(f):return list(csv.DictReader(io.StringIO(z.read(f).decode('utf-8-sig'))))
        for rel,h in expected.items():
            assert not PurePosixPath(rel).is_absolute() and '..' not in PurePosixPath(rel).parts
            assert sha(z.read(rel))==h
            match=rel.startswith('sealed/')
            if match:assert digest(source('E',rel[len('sealed/'):]))==h
            checks.append(dict(path=rel,sha256=h,compared_to_local_06E=match))
        comp=zrows('parent_source_mapping.csv')
        for row in comp:
            assert digest(source('E',row['member']))==row['sha256']==digest(VERS/row['version']/row['original'])
        receipts=json.loads(z.read('supplement/recheck_archives.json'))
        parentz={}
        for key,tag in [('full','WINDOWS_HANDOFF'),('small','CHAT_REVIEW')]:
            pp=next((PARENTS['E']/'handoff').glob('*_'+tag+'.zip'))
            assert pp.stat().st_size==receipts[key]['size'] and digest(pp)==receipts[key]['sha256']
            parentz[tag]=digest(pp)
        rc=json.loads(z.read('supplement/strip05_real_recompute.json'))
        native=get(source('E','nonlinear_invariance/native_inclusion.json'))
        assert rc['model_A_sha256']==digest(source('E','interval_branch_bound/model_A.dat'))
        assert rc['real_inclusion'] is True and rc['native_inclusion']=='UNKNOWN'
        windows=zrows('prefix_branch_audit.csv')
        active=[r for r in rows(ROOT/'prefix_rebinding/alternative_subcases.csv') if r['radius_denominator']=='32']
        assert len(windows)==len(active)==986
        for a,w in zip(active,windows):
            assert tuple(a[k] for k in ('prefix','branch','offset'))==tuple(w[k] for k in ('prefix','branch','offset'))
            assert abs(float(a['first_entry_s'])-float(w['entry_s']))<1e-12 and abs(float(a['finite_end_s'])-float(w['terminal_hold_end_s']))<1e-12
        us=get(ROOT/'terminal_invariance/strip5_interval_manifest.json')['projection_outer_m']
        their=[r for r in zrows('remaining_strip_05_audit.csv') if r['empty']=='False']
        assert len(their)==1 and their[0]['strip']=='5'
        theirbounds=[float(their[0][k]) for k in ('intersection_min_m','intersection_max_m')]
        assert all(abs(a-b)<=float(np.spacing(abs(a)))*2 for a,b in zip(us,theirbounds))
    with p.open('rb') as a,(ROOT/'audit'/name).open('xb') as b:shutil.copyfileobj(a,b)
    table('audit/windows_supplement_members.csv',checks)
    put('audit/windows_supplement_receipt.json',dict(path=str(p),version_embedded_copy='audit/'+name,size=p.stat().st_size,sha256=digest(p),zip_member_count=len(checks)+1,
        member_checksums_verified=len(checks),direct_06E_byte_matches=sum(r['compared_to_local_06E'] for r in checks),parent_source_files_compared=len(comp),
        original_package_hashes=parentz,new_to_06F_stop_orderings_compared=len(active),source_ellipsoid_bounds_m=us,windows_bounds_m=theirbounds,
        windows_real_cost_upper=rc['cost_upper'],parent_real_cost_upper=native['real_remainder_cost_upper'],budget=rc['sufficient_budget_lower'],
        windows_native_status=rc['native_inclusion'],windows_scripts_executed=0,physical_trials=0))
    print(len(checks),len(comp),len(active),rc['cost_upper'])
if __name__=='__main__':
    import numpy as np
    main()
