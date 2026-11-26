"""Bind four numeric readers to a persisted MJB and measured, read-only native observations."""
import argparse, concurrent.futures, csv, difflib, hashlib, json, os, shutil, subprocess, sys
from pathlib import Path
from derive_taylor import reconstruct
import numpy as np
O=Path(__file__).resolve().parent
ROOT=O.parent
S=O/'inputs'
BASE=ROOT/'checks/base'
T=O/'terminal'
PRIMARY=ROOT/'qualification/primary'
STAGES=('terminal_set','prefix_247','timing_493','inflight_986')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_bytes())
def put(p,d):
    with p.open('x',encoding='utf-8') as f:json.dump(d,f,indent=2,allow_nan=False);f.write('\n')
def numerical_fields(observed,old,exempt):
    assert old.keys()-observed.keys()==set(exempt)
    result={}
    for k in sorted(old.keys()-set(exempt)):
        a=np.asarray(old[k]);b=np.asarray(observed[k]);assert a.shape==b.shape,k
        if a.dtype.kind in 'iuf':
            assert a.astype('<f8').tobytes()==b.astype('<f8').tobytes(),k
        else:assert a.tolist()==b.tolist(),k
        result[k]={'shape':a.shape,'exact_value':True}
    return result
def build():
    b=O/'bound_math';b.mkdir(exist_ok=False)
    identity=read(ROOT/'model/identity.json');m=ROOT/'model/new_stop_bench.mjb'
    assert sha(m)==identity['sha256']==identity['independent_readback_sha256']
    oldfiles=list((S/'A/controller_integration').glob('*/result.json'))
    assert len(oldfiles)==4 and all(read(p)['compiled_mjb_sha256']==sha(m) for p in oldfiles)
    case=read(ROOT/'sources/IDENTITY.json')
    binding=dict(build_id=case['case_id'],model_sha256=sha(m))
    old=read(S/'E/nonlinear_invariance/compiled.json');abi=read(S/'F/crb_analysis/model_abi.json')
    assert old['model_sha256']==case['frozen_xml']==abi['xml_sha256']
    dyn=numerical_fields(read(PRIMARY/'matched_06E_dynamics.json'),old,('model_sha256','native_forwards','integrations','mujoco'))
    abi_fields=numerical_fields(read(PRIMARY/'raw_model.json'),abi,('native_sha256','xml_sha256','FE_rounding','steps','native_forwards'))
    nr=read(PRIMARY/'native_runtime.json');fp=nr['fp'];maps=read(PRIMARY/'runtime_hashes.json')
    expected=read(S/'F/crb_analysis/native_abi_audit.json');trig=read(S/'F/crb_analysis/trig_abi.json')
    assert nr['callbacks_absent'] and nr['SDK']==323
    assert (fp['mxcsr'] & ((3<<13)|(1<<15)|(1<<6)))==0 and fp['fegetround']==0 and fp['x87_control']&(3<<10)==0
    sdk=next(Path(p) for p,h in maps.items() if h==expected['native_sha']==identity['sdk_sha256'])
    rt={}
    for name in ('sin','cos'):
        f=Path(fp[name]['mapped_path']).resolve()
        assert maps[str(f)]==sha(f)==trig['sha256']==expected['GOT'][name]['sha']
        assert fp[name]['offset']==expected['GOT'][name]['offset']==trig['kernel_offsets'][name]
        reldump=subprocess.check_output(['readelf','-Wr',str(sdk)],text=True)
        wanted=int(expected['GOT'][name]['GOT'],16)
        entries=[l.split() for l in reldump.splitlines() if 'JUMP_SLOT' in l and (name+'@' in l or ' '+name+' ' in l)]
        assert any(int(e[0],16)==wanted for e in entries)
        rt[name]={'sdk_elf_relocation':wanted,'live_IFUNC_offset':fp[name]['offset'],'libm_file':str(f),'libm_sha256':sha(f)}
    assert sha(sdk)==expected['native_sha']==abi['native_sha256']==identity['sdk_sha256']
    transfer=read(T/'implicitfast_error/native_transfer.json')
    original_sources=read(O/'extra_input_manifest.json')
    for key,h in transfer['sources'].items(): assert original_sources[key]['sha256']==h,key
    tail=reconstruct(O,PRIMARY)
    assert sha(S/'E/interval_branch_bound/model_A.dat')==tail['sha256']
    checks=read(PRIMARY/'STATIC_QUALIFICATION.json')
    assert checks['restoration_exact'] and checks['same_binary64_as_06F']==85 and checks['collisions']==0 and checks['coupled_constraints']==1 and not checks['mismatched_fields']
    local=read(O/'geometry/local_geometry.json');numeric=read(O/'finite/numeric_receipt.json')
    assert local['new_mjb_sha256']==sha(m) and local['historical_lower_values_equal']==85 and numeric['unresolved_memberships']==0
    own=read(ROOT/'checks/control_record/receipt.json');history=read(S/'F/prefix_rebinding/final_binding.json')
    assert own['identity']['model_hash']==sha(m) and own['second_claim_refused'] and own['freeze']['stop_latched']
    assert sha(ROOT/'checks/ownership/stop_owner.py')==history['unchanged_STOP_owner']
    assert sha(ROOT/'checks/ownership/bench_path.npz')==sha(S/'E/bench_single_axis/bench_path.npz')
    ev=dict(binding,origin_receipt_sha256=sha(ROOT/'model/identity.json'),four_historical_digest_receipts=[sha(p) for p in oldfiles],
        dynamics_fields=dyn,abi_fields=abi_fields,taylor_reconstruction=tail,paired_input_hashes={str(p.relative_to(ROOT)):sha(p) for p in (PRIMARY/'matched_06E_dynamics.json',PRIMARY/'raw_model.json',S/'F/crb_analysis/model_abi.json',S/'E/nonlinear_invariance/compiled.json',S/'F/implicitfast_error/native_transfer.json',ROOT/'checks/control_record/receipt.json')},
        sdk_sha256=sha(sdk),live_fp=fp,abi_relocations=rt,source_transfer_dependencies=len(transfer['sources']),
        external_qualification='Scoped to pinned MuJoCo, libm kernels and floating-point environment; actual SDK GOT slots independently captured during P7. No dynamic authority.',
        graph_provenance=sha(O/'inputs_manifest.json'),frozen_owner=history['unchanged_STOP_owner'])
    put(b/'model_operator_identity.json',ev)
    files={'model_blob':m,'origin':ROOT/'checks/static_01/binding/origin.json','oracle_binary':S/'F/strip5_branch_bound/tail_oracle','numerical_model':S/'E/interval_branch_bound/model_A.dat','operator_identity':b/'model_operator_identity.json','state_before':PRIMARY/'state_before.bin','graph':O/'finite/graph_nonnegative.npz'}
    for k,rel in {'native_summary':'strip5_branch_bound/full_inclusion.json','native_tree':'strip5_branch_bound/correlated_real_tree.json','native_cells':'strip5_branch_bound/strip5_cells.csv','native_oracle':'strip5_branch_bound/oracle_build.json','coefficient_bounds':'roundoff_joint_bounds/joint_coefficient_error.json','native_fp_transfer':'implicitfast_error/native_transfer.json','direct_metric':'strip5_branch_bound/direct_metric_certificate.json','strip5_domain':'terminal_invariance/strip5_full_domain.json'}.items():
        files[k]=T/rel
    def wrap(name,d):
        p=b/(name+'.json');put(p,dict(d,**binding));files[name]=p
    wrap('terminal_shape',read(T/'terminal_shape.json'))
    wrap('terminal_kernel',read(T/'terminal_kernel.json'))
    t=read(T/'terminal.json');t.update(shape_sha256=sha(files['terminal_shape']),kernel_sha256=sha(files['terminal_kernel']))
    wrap('terminal',t);wrap('local_geometry',local)
    wrap('graph_meta',dict(terminal_sha256=sha(files['terminal']),terminal_shape_sha256=sha(files['terminal_shape']),source_state_sha256=sha(files['state_before']),reference_csv_sha256=sha(BASE/'basis/reference.csv')))
    for st,receipt in zip(STAGES,[T/'numeric_receipt.json']+[O/'finite/numeric_receipt.json']*3):
        wrap('raw_'+st,dict(stage=st,mode='new_model',producer_instance=sha(receipt),postbuild_step_calls=0,numeric_receipt_sha256=sha(receipt),geometry_operator_sha256=sha(b/'model_operator_identity.json')))
    mf=ROOT/'MODEL_EVIDENCE_math.json';put(mf,dict(binding,schema='06K-PREBUILD/post-build/v1',mode='new_model',mujoco_version='3.2.3',xml_sha256=case['frozen_xml'],source_recipe_sha256=case['source_recipe'],files={k:{'path':p.relative_to(ROOT).as_posix(),'sha256':sha(p)} for k,p in files.items()}))
    return mf
def command(mf,ledger,st,adapt):
    folder=O/'reader' if adapt else BASE
    env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1')
    cmd=[sys.executable,'-B',str(folder/(st+'_check.py')),'--manifest',str(mf),'--manifest-sha256',sha(mf),'--ledger',str(ledger)]
    p=subprocess.run(cmd,capture_output=True,env=env)
    (ledger/(st+'.log')).write_bytes(p.stdout+p.stderr)
    return read(ledger/st/sha(mf)/'result.json')
def run(mf):
    first=O/'legacy_attempt';first.mkdir(exist_ok=False)
    old=command(mf,first,'terminal_set',False)
    assert old['reason']=='ValueError: current model / actual oracle binding',old
    d=O/'reader';shutil.copytree(BASE,d)
    p=d/'evaluate.py';old=p.read_text();prev="        proof=run(sub,e.model,sha(e.bytes('oracle_binary')))"
    new="""        identity=e.doc('operator_identity')
        dat_sha=sha(e.bytes('numerical_model'))
        require(identity['taylor_reconstruction']['datum_exact_bytes'] is True and
                identity['taylor_reconstruction']['sha256']==dat_sha,'NUMERIC_MODEL_RECONSTRUCTION')
        proof=run(sub,dat_sha,sha(e.bytes('oracle_binary')))"""
    assert old.count(prev)==1
    p.write_text(old.replace(prev,new))
    (d/'reader_change.diff').write_text(''.join(difflib.unified_diff(old.splitlines(True),p.read_text().splitlines(True),fromfile='frozen/evaluate.py',tofile='bound/evaluate.py')))
    jobs=O/'reader_results';jobs.mkdir(exist_ok=False)
    with concurrent.futures.ThreadPoolExecutor(max_workers=min(3,len(os.sched_getaffinity(0)))) as ex:
        rr=list(ex.map(lambda s:command(mf,jobs,s,True),STAGES))
    put(jobs/'summary.json',{s:{k:v for k,v in r.items() if k in ('status','reason','values','manifest_pin','fixture')} for s,r in zip(STAGES,rr)})
    print([(s,r['status'],r.get('reason')) for s,r in zip(STAGES,rr)])
if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('phase',choices=['bind','run'])
    ns=parser.parse_args()
    if ns.phase=='bind':build()
    else:run(ROOT/'MODEL_EVIDENCE_math.json')
