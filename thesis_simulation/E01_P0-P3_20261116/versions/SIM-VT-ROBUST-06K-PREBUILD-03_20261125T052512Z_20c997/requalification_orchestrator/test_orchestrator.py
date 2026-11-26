"""End-to-end integration tests using 02's sealed marker and synthetic evidence."""
import argparse,csv,io,json,os,shutil,subprocess,sys
from pathlib import Path
from orchestrator import ROOT,STAGES,STAGES as ORDER,sha,strict_json,emit,put,digest,require,verify_output,object_bytes
def test_all(out,export):
    out=out.resolve();out.mkdir()
    source=ROOT/'fixture_inputs'
    base=strict_json((source/'evidence.json').read_bytes())
    mbytes=(source/'inputs/model_blob.txt').read_bytes()
    runs=[];cases=[]
    def case(name,mode):
        area=out/name;area.mkdir(); stage_inputs=area/'bundle';shutil.copytree(source,stage_inputs)
        manifest=stage_inputs/'evidence.json';m=strict_json(manifest.read_bytes());fd=m['files']
        geo=strict_json((stage_inputs/fd['local_geometry']['path']).read_bytes())
        cert=dict(build_id=m['build_id'],model_sha256=m['model_sha256'],method='pair_distance_Lipschitz_on_full_joint_box/v1',
                  fcl_sha256=fd['fcl']['sha256'],state_sha256=fd['state_before']['sha256'],domain_sha256=fd['local_geometry']['sha256'],
                  scope='constant-distance synthetic field, no robot geometry',pairs=[dict(i=g['i'],j=g['j'],distance_lipschitz_upper=[0]*8,numeric_reserve_m=0) for g in geo['pair_lower_m']])
        if mode=='lower':cert['pairs'][0]['numeric_reserve_m']=1.
        ext=stage_inputs/'inputs/local_certificate.json';emit(ext,cert)
        fd['local_geometry_certificate']=dict(path='inputs/'+ext.name,sha256=digest(ext))
        if mode=='missing':del fd['raw_timing_493']
        manifest.unlink();emit(manifest,m)
        q=area/'producer_quarantine';q.mkdir();p=q/'fixture.payload';put(p,mbytes)
        st=p.stat();ds=q.stat()
        claim=area/'closed_output_claim.json'
        emit(claim,dict(schema='06K/closed-output/v1',request_id=verify_output.REQUEST,source_recipe_sha256=verify_output.RECIPE,
             scope=verify_output.SYNTHETIC,name=p.name,build_id=m['build_id'],directory_identity={'dev':ds.st_dev,'ino':ds.st_ino},
             file_identity=verify_output.identity(st),sha256=('a'*64 if mode=='hash' else sha(mbytes))))
        if mode=='replace':
            # Keep original inode alive while substituting same size and same content.
            p.rename(q/'previous.payload');put(p,mbytes)
        arg=[sys.executable,'-s','-B',str(ROOT/'orchestrator.py'),'--build',m['build_id'],'--manifest',str(manifest),
             '--pin',digest(manifest),'--claim',str(claim),'--claim-pin',digest(claim),'--quarantine',str(q),'--ledger',str(area/'ledger')]
        if mode!='domain':arg.append('--fixture')
        def launch(args,n):
            raw=subprocess.run(args,capture_output=True,env={'PATH':'/usr/bin:/bin','LANG':'C.UTF-8','OPENBLAS_NUM_THREADS':'1','PYTHONDONTWRITEBYTECODE':'1'},timeout=150)
            put(area/(n+'.stdout'),raw.stdout);put(area/(n+'.stderr'),raw.stderr)
            return raw.returncode,strict_json(raw.stdout)
        code,res=launch(arg,'run')
        ledger=next((area/'ledger').iterdir())
        path=area/'summary.json'
        got=res.get('reason',res['status'])
        exp={'positive':'SOFTWARE_CHAIN_COMPLETE','replace':'OUTPUT_FILE_REPLACED','hash':'OUTPUT_DIGEST_MISMATCH',
             'missing':'ValueError: MISSING_RAW_TIMING_493','lower':'LOCAL_CONTINUOUS_LOWER_BOUND','domain':'FROZEN_INPUT_CONTEXT'}[mode]
        expected_n={'positive':11,'replace':0,'hash':0,'missing':9,'lower':5,'domain':0}[mode]
        reserved=sorted(p.name[3:] for p in ledger.glob('[0-9][0-9]_*'))
        expected_stages=list(ORDER[:11 if mode=='positive' else expected_n+1])
        nchildren=sum(1 for p in (ledger/'child_ledger').glob('*/*/result.json'))
        expected_children={'positive':8,'replace':0,'hash':0,'missing':7,'lower':4,'domain':0}[mode]
        chain_ok=True;prev='0'*64
        for idx,stagename in enumerate(expected_stages):
            folder=ledger/(str(idx).zfill(2)+'_'+stagename)
            reservation=strict_json((folder/'reservation.json').read_bytes())
            receipt=strict_json((folder/'result.json').read_bytes())
            chain_ok=chain_ok and reservation['previous_receipt_sha256']==prev and reservation['attempt_budget']==1 and reservation['execution_budget']==0
            chain_ok=chain_ok and receipt['previous_receipt_sha256']==prev
            if receipt['status']=='COMPLETED' and stagename not in ('input_identity','leaves_32','local_continuous_geometry'):
                childroot=receipt['result'];childfile=ledger/childroot['receipt'];chain_ok=chain_ok and digest(childfile)==childroot['receipt_sha256']
            prev=digest(folder/'result.json')
        passed=(got==exp and code==(0 if mode=='positive' else 3) and res['completed']==expected_n and
                set(reserved)==set(expected_stages) and nchildren==expected_children and chain_ok)
        evidence=dict(name=name,mode=mode,status=res['status'],returncode=code,observed=got,expected=exp,
                completed=res['completed'],reserved_stages=expected_stages,actual_validator_child_returns=nchildren,chain_verified=chain_ok,
                real_model_calls=0,xml_loads=0,formal_grants=0,**{'pass':passed})
        if mode=='positive':
            again,twice=launch(arg,'repeat')
            require(again==3 and twice['status']=='ORCHESTRATOR_ALREADY_RESERVED','retry incorrectly permitted')
            evidence['repeated_identical_run']=twice['status']
        emit(path,evidence)
        relative='requalification_orchestrator/'+str(path.relative_to(ROOT)) if ROOT in path.parents else str(path)
        if mode in ('replace','hash','missing'):
            cases.append(dict(id={'replace':37,'hash':38,'missing':39}[mode],name=name,expected=exp,observed=got,**{'pass':passed},raw=relative))
        runs.append(evidence);return passed
    for name,mode in [('same_bundle_11_gates','positive'),('closed_output_replaced','replace'),('wrong_expected_mjb_digest','hash'),
                     ('late_validator_input_missing','missing'),('continuous_bound_nonpositive','lower'),('fixture_in_new_model_domain','domain')]:
        case(name,mode)
    emit(out/'suite.json',dict(cases=cases,runs=runs,passed=sum(r['pass'] for r in runs),total=len(runs)))
    if export:
        emit(ROOT/'tests.json',dict(cases=cases,complementary_checks=3,source='software_attempt/suite.json'))
        cols=['name','mode','status','returncode','expected','observed','completed','actual_validator_child_returns','chain_verified','pass']
        buf=io.StringIO();csv_writer=csv.DictWriter(buf,fieldnames=cols,extrasaction='ignore');csv_writer.writeheader();csv_writer.writerows(runs)
        put(ROOT/'ORCHESTRATOR_FIXTURE_RESULTS.csv',buf.getvalue().encode('utf-8-sig'))
    print(json.dumps([(x['mode'],x['observed'],x['pass']) for x in runs],ensure_ascii=False))
    return int(not all(x['pass'] for x in runs))
if __name__=='__main__':
    cmd=argparse.ArgumentParser();cmd.add_argument('out',type=Path);cmd.add_argument('--export',action='store_true');a=cmd.parse_args()
    sys.exit(test_all(a.out,a.export))
