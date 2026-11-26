"""Portable semantic readback of 06F artifacts. Only Python standard library, no native imports."""
import argparse,csv,gzip,hashlib,json,subprocess,sys,struct,zipfile
from math import isfinite
from pathlib import Path
def require(check,label):
    if not check:raise ValueError(label)
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()
def get(p):return json.loads(p.read_text(encoding='utf8'))
def rows(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def run(root):
    root=root.resolve()
    read=lambda rel:get(root/rel)
    def bound(rel,expected):
        p=(root/rel).resolve();require(root in p.parents and p.is_file() and sha(p)==expected,rel)
    dec=read('admission/decision.json');m=rows(root/'admission/matrix.csv')
    require([r['id'] for r in m]==list('ABCDEFGHIJKLMNO') and all(r['status']=='PASS' for r in m),'15 obligations')
    for r in m:
        for p,h in json.loads(r['evidence']).items():bound(p,h)
    bound('admission/matrix.csv',dec['matrix_sha256'])
    require(not dec['formal_motion_allowed'] and dec['review']=='APPLICATION_READY_ONLY' and dec['formal_M0_M6']=='HOLD' and all(v==0 for v in dec['actual'].values()),'zero permission')
    for k in ('permitted_native_steps','permitted_simulation_seconds','permitted_actuator_dispatch','permitted_hardware'):require(dec[k]==0,k)
    fr=read('prefix_rebinding/final_binding.json');s=rows(root/'prefix_rebinding/986_inflight.csv')
    bound('strip5_branch_bound/full_inclusion.json',fr['proof_sha256']);ro=read('single_axis_preflight/receipt.json')
    require(fr['source_terminal_sha256']==ro['identity']['terminal_set_hash'],'shape binding')
    keys={(int(r['prefix']),int(r['last_reference_row'])-int(r['prefix']),int(r['offset'])) for r in s}
    require(len(s)==len(keys)==986 and keys=={(j,d,o) for j in range(247) for d in (0,1) if j+d<247 for o in (0,1)},'causal cases')
    for r in s:
        require(r['finite']=='True' and r['finite_and_same_fiber_invariance']=='True' and r['terminal_proof_sha256']==fr['proof_sha256'] and r['path_sha256']==ro['identity']['bench_path_hash'],'subcase binding')
        require(abs(float(r['finite_end_s'])-float(r['qualified_hold_start_s'])-.2)<1e-12 and float(r['geometry_lower_m'])>0,'finite hold interval')
    require(len(rows(root/'prefix_rebinding/247_prefix.csv'))==247 and len(rows(root/'prefix_rebinding/493_timing.csv'))==493,'groups')
    fault=rows(root/'fault_injection/all_assertions.csv')
    require(len(fault)==45 and all(r['passed']=='True' for r in fault) and {int(r['id']) for r in fault}==set(range(1,41)),'fault assertions')
    for r in fault:bound(r['source'],r['source_sha256'])
    sig=read('crb_analysis/native_abi_audit.json');tg=read('crb_analysis/trig_tight.json')
    for fn in ('sin','cos'):require(sig['GOT'][fn]['offset']==tg['offsets'][fn] and sig['GOT'][fn]['sha']==tg['libm_sha256'],fn)
    ck=read('terminal_invariance/independent_regression.json');require(ck['cases']==32 and ck['component_violations']==[],'high precision regression')
    bound('roundoff_joint_bounds/joint_coefficient_error.json',ck['bound_sha256']);require(read('crb_analysis/regrouping_tests.json')['component_tests']==3712,'native numeric work')
    w=read('audit/windows_supplement_receipt.json');bound(w['version_embedded_copy'],w['sha256'])
    with zipfile.ZipFile(root/w['version_embedded_copy']) as z:require(z.testzip() is None and len(z.infolist())==w['zip_member_count'],'supplement CRC/count')
    figs=rows(root/'figures/figure_manifest.csv')
    require(len(figs)==6,'figures')
    for r in figs:
        for k in ('numbers','png','pdf','script'):bound(r[k],r[k+'_sha256'])
        for k,h in read(r['numbers'])['inputs'].items():bound(k,h)
        with (root/r['png']).open('rb') as f:
            hdr=f.read(24);require(hdr[:8]==b'\x89PNG\r\n\x1a\n' and min(struct.unpack('>II',hdr[16:24]))>=400,'PNG geometry')
        with (root/r['pdf']).open('rb') as f:require(f.read(5)==b'%PDF-','PDF')
    cover=json.loads(subprocess.check_output([sys.executable,'-B',str(root/'strip5_branch_bound/verify_cover.py'),'--root',str(root)]))
    stat=subprocess.check_output([sys.executable,'-B',str(root/'single_axis_preflight/offline_readback.py')],text=True).strip()
    full=(root/'phase2_data/observations/causal_decision_index.csv.gz').exists()
    lineage=0
    if full:
        for name in ('audit/originals_index.csv','audit/supplementary_runtime_inputs.csv'):
            for r in rows(root/name):bound(r['copy'],r['sha256']);lineage+=1
        it=read('phase2_data/interface.json')
        bound('phase2_data/observations/causal_decision_index.csv.gz',it['derived_observations_sha256'])
        for name,h in it['source_identity'].items():bound('phase2_data/'+name,h)
        with gzip.open(root/'phase2_data/observations/causal_decision_index.csv.gz','rt',encoding='utf-8-sig',newline='') as f:require(sum(1 for _ in csv.DictReader(f))==it['counts']['paired_references'],'paired observations')
    return dict(status='PASS',scope='full' if full else 'review',matrix=15,cover=cover['checked_cells'],leaves=cover['checked_leaves'],prefixes=247,timings=493,subcases=986,native_static=stat,software_assertions=len(fault),figures=len(figs),checked_parent_source_rows=lineage,supplement_sha256=w['sha256'],native_steps=0,motion_permission=False)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,default=Path(__file__).resolve().parents[1]);a=p.parse_args();print(json.dumps(run(a.root),ensure_ascii=False))
