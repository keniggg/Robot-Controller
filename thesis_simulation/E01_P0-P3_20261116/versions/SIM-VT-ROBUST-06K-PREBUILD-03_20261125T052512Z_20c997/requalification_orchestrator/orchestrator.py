"""Read-only post-build evidence orchestration. No model loader/actuator entry."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import stat
import subprocess
import sys
import time
from fractions import Fraction

ROOT=Path(__file__).resolve().parent
FROZEN=ROOT/'frozen_validators'
sys.path.insert(0,str(FROZEN))
from evidence import strict_json, object_bytes, RECIPE, XML, require, sha, table, basis
from inherited_custody import verify_output
STAGES=('input_identity','model_structure','state_108','geometry_136','fcl_85','local_continuous_geometry',
        'terminal_set','leaves_32','prefix_247','timing_493','inflight_986')
NATIVE={'model_structure','state_108','fcl_85','geometry_136'}
MATH={'local_continuous_geometry','terminal_set','leaves_32','prefix_247','timing_493','inflight_986'}
SPECIAL={'input_identity','local_continuous_geometry','leaves_32'}
INHERITED_PINS='2049ce390d536bfc88005f2301ab1bc1036c6c489bd13ade5d5b91e77702d52c'
HEX=re.compile('[a-f0-9]{64}')
def sync_dir(d):
    fd=os.open(d,os.O_RDONLY|os.O_DIRECTORY)
    try:os.fsync(fd)
    finally:os.close(fd)
def put(p,data):
    with p.open('xb') as f:
        f.write(data);f.flush();os.fsync(f.fileno())
    sync_dir(p.parent)
def mkdir(p):
    p.mkdir(mode=0o700);sync_dir(p.parent)
def emit(p,value):
    put(p,object_bytes(value))
def digest(name):
    h=hashlib.sha256()
    with name.open('rb') as f:
        for chunk in iter(lambda:f.read(1<<20),b''):h.update(chunk)
    return h.hexdigest()
def code_identity():
    pin_file=ROOT/'consumed_inputs.json'
    require(digest(pin_file)==INHERITED_PINS,'INHERITED_MANIFEST')
    for row in strict_json(pin_file.read_bytes())['files']:
        if row['local_path'].startswith(('frozen_validators/','inherited_custody/')):
            require(digest(ROOT/row['local_path'])==row['sha256'],'INHERITED_CODE_CHANGED')
def safe(base,name):
    p=base/name
    require(re.fullmatch(r'[A-Za-z0-9_./-]+',name) and not name.startswith('/') and '..' not in name.split('/') and
            p==p.resolve() and p.is_file(),'ABSENT_OR_UNSAFE_INPUT:'+name)
    return p
def gate_input(ctx,stage_dir):
    payload=ctx['manifest'].read_bytes()
    require(sha(payload)==ctx['pin'],'INDEPENDENT_EVIDENCE_PIN')
    m=strict_json(payload); files=m['files']
    require(m['schema']=='06K-PREBUILD/post-build/v1' and m['mode']==ctx['mode'] and m['build_id']==ctx['build'] and
            m['mujoco_version']=='3.2.3' and m['source_recipe_sha256']==RECIPE and m['xml_sha256']==XML,'FROZEN_INPUT_CONTEXT')
    require(HEX.fullmatch(m['model_sha256']) and len({r['path'] for r in files.values()})==len(files),'MODEL_HASH_OR_DUPLICATE_ARTIFACT')
    c=verify_output.run(ctx['quarantine'],stage_dir/'custody',ctx['claim'],ctx['claim_pin'],fixture=ctx['fixture'])
    require(c['status']=='BYTE_CUSTODY_VERIFIED',c.get('reason','CUSTODY'))
    require(c['sha256']==c['independently_reread_sha256']==m['model_sha256'] and
            c['build_id']==ctx['build'] and files['model_blob']['sha256']==m['model_sha256'],'MODEL_CUSTODY_BINDING')
    dest=ctx['snapshot']; mkdir(dest); indexes=[]
    for key,entry in files.items():
        require(isinstance(key,str) and HEX.fullmatch(entry['sha256']),'INVALID_FILE_PIN')
        original=safe(ctx['manifest'].resolve().parent,entry['path']); copied=dest/entry['path']
        require(copied!=dest/'manifest.json','RESERVED_MANIFEST_PATH')
        copied.parent.mkdir(parents=True,exist_ok=True)
        checked=(stage_dir/'custody/received.bytes') if key=='model_blob' else original
        require(digest(original)==entry['sha256'],'INPUT_HASH:'+key)
        buf=checked.read_bytes();require(sha(buf)==entry['sha256'],'SNAPSHOT_IDENTITY:'+key)
        put(copied,buf);indexes.append(dict(key=key,sha256=sha(buf),size=len(buf)))
    put(dest/'manifest.json',payload); emit(stage_dir/'verified_inputs.json',indexes)
    return {'inputs':len(indexes),'custody_digest':c['sha256'],'outcome':'STATIC_BYTE_IDENTITY_VERIFIED'}
def read_entry(ctx,m,key):
    require(key in m['files'],'MISSING_'+key.upper());ref=m['files'][key]
    b=safe(ctx['snapshot'],ref['path']).read_bytes()
    require(sha(b)==ref['sha256'],'FROZEN_INPUT_CHANGED:'+key);return b
def doc(ctx,m,key):
    a=strict_json(read_entry(ctx,m,key))
    require(a['build_id']==m['build_id'] and a['model_sha256']==m['model_sha256'],'EVIDENCE_CROSS_BUILD:'+key)
    return a
def geometry(ctx,m,folder):
    q=doc(ctx,m,'equilibrium')['q8'];dom=doc(ctx,m,'local_geometry')
    proof=doc(ctx,m,'local_geometry_certificate'); fcl=doc(ctx,m,'fcl')
    require(proof['method']=='pair_distance_Lipschitz_on_full_joint_box/v1' and dom['unresolved']==0 and
            proof['fcl_sha256']==m['files']['fcl']['sha256'] and proof['state_sha256']==m['files']['state_before']['sha256'] and
            proof['domain_sha256']==m['files']['local_geometry']['sha256'],'LOCAL_PROOF_BINDING')
    if not ctx['fixture']:
        require(proof['derivation_sha256']==sha(read_entry(ctx,m,'pair_lipschitz_derivation')),'LOCAL_BOUND_DERIVATION')
    rr=table(basis('pairs.csv'))
    expected=[(int(r['i']),int(r['j'])) for r in rr if r['relation']=='must_check']
    rows,registry,recorded=proof['pairs'],dom['pair_lower_m'],fcl['pairs']
    lo,hi=dom['lower'],dom['upper']
    require(len(q)==len(lo)==len(hi)==8 and all(math.isfinite(x) for x in [*q,*lo,*hi]) and
            all(l<=v<=u for l,v,u in zip(lo,q,hi)),'LOCAL_FULL_DOMAIN')
    require(len(expected)==len(rows)==len(registry)==len(recorded)==85,'LOCAL_PAIR_COUNT')
    Q=Fraction; widths=[max(Q(v)-Q(l),Q(u)-Q(v)) for l,v,u in zip(lo,q,hi)]
    checked=[]
    for (i,j),r,g,s in zip(expected,rows,registry,recorded):
        require(all((c['i'],c['j'])==(i,j) for c in (r,g,s)) and s['collision'] is False,'LOCAL_PAIR_ID')
        lip=[Q(x) for x in r['distance_lipschitz_upper']];reserve=Q(r['numeric_reserve_m'])
        require(len(lip)==8 and min(lip)>=0 and reserve>=0,'LOCAL_BOUND_SIGN')
        bound=Q(s['clearance_m'])-sum(a*b for a,b in zip(lip,widths))-reserve
        require(0<Q(g['lower_m'])<=bound,'LOCAL_CONTINUOUS_LOWER_BOUND')
        checked.append(dict(i=i,j=j,lower_num=bound.numerator,lower_den=bound.denominator,claimed_lower_m=g['lower_m']))
    emit(folder/'pair_bounds.json',checked)
    return dict(pairs=len(checked),unresolved=0,min_published_lower_m=min(r['lower_m'] for r in registry),
                scope='conditional on whole-box per-pair Lipschitz envelopes and current measured FCL anchor')
def leaves(ctx,m,folder,terminal):
    tree=doc(ctx,m,'terminal'); rows=tree['nodes']; by={r['id']:r for r in rows}
    require(len(by)==len(rows)==63 and terminal['values']['leaves']==32,'LEAF_PARENT_GATE')
    visit=set();partition=[]
    def walk(cid,parent,region):
        require(cid not in visit,'LEAF_CYCLE_OR_DUPLICATE');visit.add(cid); node=by[cid]
        require(node['parent']==parent and node['region']==region,'LEAF_DOMAIN_GAP')
        if not node['children']:
            xy=[[Fraction(x) for x in r] for r in region]
            area=(xy[0][1]-xy[0][0])*(xy[1][1]-xy[1][0])
            partition.append(dict(id=cid,area=str(area),region=region));return
        a=node['axis'];cut=node['cut']
        require(type(a) is int and a in (0,1) and len(node['children'])==2 and region[a][0]<cut<region[a][1],'LEAF_CUT')
        for k,child in enumerate(node['children']):
            sub=[r.copy() for r in region];sub[a][1-k]=cut;walk(child,cid,sub)
    walk(tree['root'],None,[[-1,1],[-1,1]])
    require(len(visit)==63 and len(partition)==32 and sum(Fraction(r['area']) for r in partition)==4,'LEAF_VOLUME')
    if not ctx['fixture']:
        native=strict_json(read_entry(ctx,m,'native_tree'))
        nleaves=[n for n in native if n['leaf']]
        # Reconcile the actual represented leaf partitions independent of differing cell names.
        intervals=lambda a,b:tuple(Fraction(k) for k in [*a,*b])
        require(sorted(intervals(*r['region']) for r in partition)==sorted(intervals(n['common'],n['secondary']) for n in nleaves)
                and all(n['radius_den']==32 for n in nleaves),'LEAF_NATIVE_PARTITION')
    emit(folder/'leaf_index.json',partition)
    return dict(unique_leaves=32,root_normalized_area='4',covered_normalized_area='4')
def child_check(stage,ctx,stage_dir):
    script=FROZEN/(stage+'_check.py')
    argv=[sys.executable,'-s','-B',str(script),'--manifest',str(ctx['snapshot']/'manifest.json'),'--manifest-sha256',ctx['pin'],
          '--ledger',str(ctx['run']/'child_ledger')]
    if ctx['fixture']:argv.append('--fixture')
    env={'PATH':'/usr/bin:/bin','LANG':'C.UTF-8','OPENBLAS_NUM_THREADS':'1','PYTHONDONTWRITEBYTECODE':'1','PYTHONNOUSERSITE':'1'}
    with (stage_dir/'stdout.log').open('xb') as so,(stage_dir/'stderr.log').open('xb') as se:
        p=subprocess.run(argv,stdout=so,stderr=se,env=env,timeout=600)
        for stream in (so,se):stream.flush();os.fsync(stream.fileno())
    cpath=ctx['run']/'child_ledger'/stage/ctx['pin']/'result.json'
    require(cpath.is_file(),'CHILD_NO_RECEIPT')
    result=strict_json(cpath.read_bytes())
    require(p.returncode==0 and result['status']==('FIXTURE_CONSISTENT' if ctx['fixture'] else 'PINNED_EVIDENCE_CONSISTENT'),
            result.get('reason','CHILD_FAILURE'))
    require(result['stage']==stage and result['manifest_pin']==ctx['pin'] and result['fixture'] is ctx['fixture'] and
            result['motion_permission'] is False,'CHILD_RECEIPT_BINDING')
    return dict(script=script.name,code_sha256=digest(script),receipt=str(cpath.relative_to(ctx['run'])),receipt_sha256=digest(cpath),
                status=result['status'],values=result['values'])
def run(ctx):
    require(HEX.fullmatch(ctx['pin']) and HEX.fullmatch(ctx['claim_pin']),'MALFORMED_PIN')
    require(re.fullmatch(r'[A-Za-z0-9_.-]{1,128}',ctx['build']),'BAD_BUILD_ID')
    ctx['mode']='synthetic' if ctx['fixture'] else 'new_model'
    ledger=ctx['ledger'].resolve();ledger.mkdir(mode=0o700,exist_ok=True)
    # Stable build identity across changed evidence pins, retry IDs or manifests.
    run_dir=ledger/(ctx['mode']+'-'+sha(ctx['build'].encode()));ctx['run']=run_dir;ctx['snapshot']=run_dir/'frozen_inputs'
    try:mkdir(run_dir)
    except FileExistsError:return dict(status='ORCHESTRATOR_ALREADY_RESERVED',retry=False)
    hand={'build_id':ctx['build'],'mode':ctx['mode'],'manifest_sha256':ctx['pin'],'custody_claim_sha256':ctx['claim_pin']}
    emit(run_dir/'attempt_reserved.json',dict(**hand,pid=os.getpid(),monotonic_ns=time.monotonic_ns(),automatic_retry=False))
    chain=[];prior='0'*64
    try:
        for ix,stage in enumerate(STAGES):
            folder=run_dir/('%02d_'%ix+stage);mkdir(folder)
            reserve=dict(**hand,index=ix,stage=stage,previous_receipt_sha256=prior,attempt_budget=1,
                         execution_budget=0,start_monotonic_ns=time.monotonic_ns())
            emit(folder/'reservation.json',reserve)
            code_identity()
            if stage=='input_identity':result=gate_input(ctx,folder)
            else:
                path=ctx['snapshot']/'manifest.json';require(digest(path)==ctx['pin'],'STAGE_INPUT_PIN')
                m=strict_json(path.read_bytes())
                if stage=='local_continuous_geometry':result=geometry(ctx,m,folder)
                elif stage=='leaves_32':result=leaves(ctx,m,folder,chain[-1]['result'])
                else:result=child_check(stage,ctx,folder)
            latest=dict(**reserve,status='COMPLETED',result=result,end_monotonic_ns=time.monotonic_ns(),
                        evidence_domain='SOFTWARE_FIXTURE' if ctx['fixture'] else ('STATIC_BYTES' if stage=='input_identity' else
                        'REVIEWED_MATH_EVIDENCE' if stage in MATH else 'REVIEWED_NATIVE_EVIDENCE'))
            emit(folder/'result.json',latest);prior=digest(folder/'result.json');chain.append(latest)
        status='SOFTWARE_CHAIN_COMPLETE' if ctx['fixture'] else 'PINNED_NEW_MODEL_EVIDENCE_CHAIN_COMPLETE'
        result=dict(**hand,status=status,completed=len(chain),terminal_receipt_sha256=prior,retry=False,
                    motion_permission=False,real_model_executions_by_orchestrator=0)
    except (ValueError,KeyError,IndexError,TypeError,OSError,ArithmeticError,subprocess.TimeoutExpired) as exc:
        failure=dict(stage=stage,ordinal=ix,reason=str(exc),completed=len(chain),monotonic_ns=time.monotonic_ns(),
                     previous_receipt_sha256=prior,retry=False,status='FAILED_CLOSED')
        if folder.is_dir() and not (folder/'result.json').exists():emit(folder/'result.json',failure)
        result=dict(**hand,**failure,motion_permission=False,real_model_executions_by_orchestrator=0)
    emit(run_dir/'closure.json',result);return result
def main():
    ap=argparse.ArgumentParser(description=__doc__)
    for k in ('manifest','quarantine','claim','ledger'):ap.add_argument('--'+k,required=True,type=Path)
    ap.add_argument('--build',required=True);ap.add_argument('--pin',required=True);ap.add_argument('--claim-pin',required=True)
    ap.add_argument('--fixture',action='store_true');args=vars(ap.parse_args())
    result=run(args);print(json.dumps(result,ensure_ascii=False))
    return 0 if result['status'] in ('SOFTWARE_CHAIN_COMPLETE','PINNED_NEW_MODEL_EVIDENCE_CHAIN_COMPLETE') else 3
if __name__=='__main__':sys.exit(main())
