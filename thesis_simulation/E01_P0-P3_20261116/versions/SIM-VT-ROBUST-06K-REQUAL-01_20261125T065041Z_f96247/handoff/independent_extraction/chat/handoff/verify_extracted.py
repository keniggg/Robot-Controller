"""Reconcile the extracted mathematical coverage and an independent native MJB readback."""
import argparse
import ast
import csv
import hashlib
import json
import math
import struct
from collections import defaultdict
from pathlib import Path

EXPECTED_MODEL="d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645"
def require(ok,description):
    if not ok:raise ValueError(description)
def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(1024*1024),b''):h.update(chunk)
    return h.hexdigest()
def rd(path):return json.loads(path.read_text())
def csvrows(path):
    with path.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def match(a,b,label):require(a==b,label+' '+repr(a)+' vs '+repr(b))
def terminal(root):
    p=root/'certificates/terminal'; t=rd(p/'terminal.json'); cells=csvrows(p/'strip5_branch_bound/strip5_cells.csv')
    num=rd(p/'numeric_receipt.json'); cover=rd(p/'strip5_branch_bound/full_inclusion.json')
    match(t['kernel_sha256'],sha(p/'terminal_kernel.json'),'terminal kernel')
    match(t['shape_sha256'],sha(p/'terminal_shape.json'),'terminal shape')
    match(cover['real_cells_sha256'],sha(p/'strip5_branch_bound/correlated_real_tree.json'),'real cell tree')
    match(cover['closed_cells_sha256'],sha(p/'strip5_branch_bound/strip5_cells.csv'),'bound cell table')
    match(cover['abi_identity'],rd(root/'model/identity.json')['sdk_sha256'],'ABI')
    match(cover['model_identity'],rd(root/'sources/IDENTITY.json')['frozen_xml'],'frozen compiler input')
    match(sha(p/'oracle_stdout.txt'),num['oracle_stdout_sha256'],'oracle rows')
    items={n['id']:n for n in t['nodes']};match(len(items),63,'terminal node count')
    match(set(items),{r['id'] for r in cells},'node/row identities')
    match(len(cells),63,'terminal bound rows')
    for r in cells:
        require(r['status_A']==r['status_B']=='PASS' and int(r['reference_count'])==247 and int(r['radius_den'])==32,'per-cell certificate')
        require(float(r['direct_successor_P_norm_upper'])<1/32 and float(r['schur_slack_W_squared'])>0.,'per-cell strict slack')
    rootnode=items[t['root']];match(rootnode['region'],[[-1.,1.],[-1.,1.]],'terminal root')
    seen=set();leaves=[]
    def visit(n):
        require(n['id'] not in seen,'duplicate node traversal');seen.add(n['id'])
        if not n['children']:leaves.append(n['id']);return
        match(len(n['children']),2,'number of children');axis=n['axis'];lo,hi=n['region'][axis];cut=n['cut']
        require(lo<cut<hi,'binary split strictly inside parent')
        lower,upper=sorted((items[i] for i in n['children']),key=lambda d:d['region'][axis][0])
        match(lower['region'][axis],[lo,cut],'lower child partition')
        match(upper['region'][axis],[cut,hi],'upper child partition')
        for child in (lower,upper):
            match(child['parent'],n['id'],'parent pointer')
            match(child['region'][1-axis],n['region'][1-axis],'other generator range')
            visit(child)
    visit(rootnode)
    match(seen,set(items),'all nodes reached');match(len(leaves),32,'all leaf intervals')
    match(num['scalar_cover']['checked_leaves'],len(leaves),'numeric leaf identity')
    return {'nodes':len(seen),'leaves':len(leaves),'radius_den':32,'oracle_rows':num['real_oracle_rows'],
            'strict_slack':num['strict_slack'],'floating_point_conditions':cover['conditions'],
            'frozen_xml_sha256':cover['model_identity'],'sdk_sha256':cover['abi_identity']}
def finite(root):
    p=root/'certificates/finite'; num=rd(p/'numeric_receipt.json'); dt=num['dt_ns']
    reference=root/'certificates/inputs/02/validators/basis/reference.csv'
    match(sha(reference),num['delivered_reference_sha256'],'reference binding')
    match(sha(reference),sha(root/'validators/basis/reference.csv'),'native and math references')
    refs=csvrows(reference);match(len(refs),247,'frozen reference count')
    keys=['q1_rad','q2_rad','q3_rad','q4_rad','q5_rad','q6_rad','left_m','right_m']
    refhash={i:hashlib.sha256(struct.pack('<8d',*(float(r[k]) for k in keys))).hexdigest() for i,r in enumerate(refs)}
    branches=csvrows(p/'493_timing.csv');pre=csvrows(p/'247_prefix.csv');rows=csvrows(p/'986_inflight.csv')
    match([len(pre),len(branches),len(rows)],[247,493,986],'case table counts')
    match(num['counts'],[247,493,986],'frozen count receipt')
    match(dt,2000000,'physical tick')
    grouped=defaultdict(list);seen=set()
    for r in rows:
        i,b,j,off=(int(r[k]) for k in ('prefix','branch','last_reference_row','offset'))
        require((i,b,j,off) not in seen,'duplicate inflight');seen.add((i,b,j,off))
        require(j in (i,min(246,i+1)) and off in (0,1),'inflight domain')
        match(r['ref_sha256'],refhash[j],'8-channel reference')
        match((int(r['entry'])-off)*dt,int(r['entry_ns']),'entry time')
        match((int(r['terminal_end'])-off)*dt,int(r['hold_end_ns']),'hold time')
        require(int(r['entry_ns'])<=int(r['hold_end_ns']),'time order')
        grouped[b].append((i,j,off,int(r['entry_ns']),int(r['hold_end_ns'])))
    prefixgroups=defaultdict(list)
    for b,r in enumerate(branches):
        match(int(r['branch']),b,'frozen branch index');i=int(r['prefix']);j=int(r['last_reference_row'])
        match([(v[0],v[1],v[2]) for v in grouped[b]],[(i,j,0),(i,j,1)],'branch association')
        a=max(v[3] for v in grouped[b]);z=max(v[4] for v in grouped[b])
        match((a,z),(int(r['latest_entry_ns']),int(r['latest_hold_end_ns'])),'branch latest')
        prefixgroups[i].append((b,j,a,z))
    for i,r in enumerate(pre):
        match(int(r['prefix']),i,'complete prefixes')
        vals=prefixgroups[i];match([v[0] for v in vals],ast.literal_eval(r['branches']),'prefix branches')
        match([v[1] for v in vals],list(range(i,min(246,i+1)+1)),'reference family')
        match((max(v[2] for v in vals),max(v[3] for v in vals)),(int(r['latest_entry_ns']),int(r['latest_hold_end_ns'])),'prefix latest')
    last_in=max(int(r['entry_ns']) for r in rows);last_hold=max(int(r['hold_end_ns']) for r in rows)
    match([last_in,last_hold],[num['last_entry_ns'],num['last_hold_end_ns']],'time maxima')
    return {'prefixes':len(pre),'reference_timings':len(branches),'inflight':len(seen),'dt_ns':dt,
            'latest_entry_ns':last_in,'latest_hold_end_ns':last_hold,'reference_sha256':sha(reference),
            'unresolved_memberships':num['unresolved_memberships'],'time_basis':'offline original 2 ms clock; no physical trial'}
def static(root,capture):
    old=root/'qualification/primary'; calls=rd(capture/'call_counts.json')
    q=rd(capture/'request.json');match(q['new_mjb_sha256'],EXPECTED_MODEL,'MJB request identity')
    match(Path(q['command'][-3]).resolve(),(root/'model/new_stop_bench.mjb').resolve(),'fresh extracted MJB sent to native worker')
    e=calls['entries'];counts={k:e.get(k,0) for k in ['mj_loadModel','mj_setState','mj_makeData','mj_forward','fcl_distance','fcl_collide','mj_loadXML','mj_step','mj_step1','mj_step2']}
    match(counts,dict(mj_loadModel=1,mj_setState=1,mj_makeData=2,mj_forward=1,fcl_distance=85,fcl_collide=85,mj_loadXML=0,mj_step=0,mj_step1=0,mj_step2=0),'independent runtime calls')
    require(calls['normal_exit'] and calls['returncode']==0,'normal native exit')
    src=(root/'validators/basis/initial.bin').read_bytes()
    match(len(src),108*8,'double state layout')
    state={}
    for name in ['restored.bin','state_before.bin','state_after.bin']:
        new=(capture/name).read_bytes()
        require(new==src and new==(old/name).read_bytes(),'state bytes '+name);state[name]=sha(capture/name)
    pairs=csvrows(capture/'fcl_native.csv');orig=csvrows(old/'fcl_native.csv')
    roster=[(int(r['i']),int(r['j'])) for r in pairs]
    require(len(pairs)==len(set(roster))==85 and len(orig)==85,'85 unique pairs')
    match(pairs,orig,'reproduced all native FCL rows')
    clearance=[float(r['clearance_m']) for r in pairs]
    require(all(math.isfinite(x) and x>0 for x in clearance) and all(int(r['collision'])==0 for r in pairs),'collision or unresolved clearance')
    idx=clearance.index(min(clearance))
    return {'source_slots':108,'source_state_sha256':sha(root/'validators/basis/initial.bin'),'state_files':state,'fcl_pairs':85,
      'collisions':0,'minimum_clearance_m':clearance[idx],'closest_indices':list(roster[idx]),'all_native_fcl_rows_reproduced':True,'actual_new_worker_stops':counts}
def verify_native_got(root, capture):
    basis = rd(root/'certificates/inputs/F/crb_analysis/native_abi_audit.json')
    runtime = rd(capture/'native_runtime.json')
    maps = rd(capture/'runtime_hashes.json')
    calls = [json.loads(line) for line in (capture/'calls.jsonl').read_text().splitlines()]
    records = [e for e in calls if e['kind']=='sdk_got_before_model_release']
    match(len(records), 1, 'SDK GOT capture')
    require(basis['native_sha'] in maps.values(), 'frozen SDK missing from process image')
    actual = {}
    for name in ('sin','cos'):
        entry = records[0]['entries'][name]
        ref = basis['GOT'][name]
        match(entry['sdk_got_offset'], int(ref['GOT'],16), 'MuJoCo import slot '+name)
        match(entry['libm_image_offset'], ref['offset'], 'resolved image offset '+name)
        match(runtime['fp'][name]['offset'], ref['offset'], 'runtime native trigonometric offset '+name)
        resolved = Path(entry['actual_library']).resolve()
        match(maps.get(str(resolved)), ref['sha'], 'resolved libm image '+name)
        actual[name] = {'sdk_got_offset':entry['sdk_got_offset'], 'libm_image_offset':entry['libm_image_offset'], 'libm_sha256':ref['sha']}
    fp = runtime['fp']
    match(fp['fegetround'],0,'round-to-nearest')
    require((fp['mxcsr'] & 0xe040)==0 and (fp['x87_control'] & 0xc00)==0, 'x86 rounding/flush controls')
    return {'abi_basis_sha256':sha(root/'certificates/inputs/F/crb_analysis/native_abi_audit.json'), 'runtime_sha256':sha(capture/'runtime_hashes.json'),
            'got':actual,'fegetround':fp['fegetround'],'mxcsr':fp['mxcsr'],'x87_control':fp['x87_control']}
def process_accounting(root,capture):
    # Compiled nested kernels are kept within their own top-level temporary step.
    build = rd(root/'build/closed_audit.json')['actual_compiler_active_calls']
    phases = {}
    for label,src in [('P4_initial',root/'qualification/primary'),('P5_operator',root/'qualification/operator_got'),('P7_extraction',capture)]:
        counts=rd(src/'call_counts.json')
        require(counts['normal_exit'] and counts['returncode']==0,'native child did not exit normally '+label)
        match(counts['events_sha256'],sha(src/'calls.jsonl'),'process event log binding '+label)
        ent=counts['entries']
        summary={k:ent.get(k,0) for k in ('mj_loadModel','mj_setState','mj_forward','mj_forwardSkip','mj_step','mj_loadXML','fcl_collide','fcl_distance')}
        match(list(summary.values()),[1,1,1,1,0,0,85,85],'classified per-child calls '+label)
        phases[label]=summary
    keys=next(iter(phases.values())).keys()
    total={k:build.get(k,0)+sum(p[k] for p in phases.values()) for k in keys}
    match(total['mj_step'],1,'whole package accounting mj_step')
    match(total['mj_loadXML'],1,'whole package accounting XML load')
    match(build['TryCompile'],1,'actual TryCompile')
    return {'observed_compiler':build,'MJB_only_static_children':phases,'total_classified_native_entries':total,
            'temporary_mj_step':build['mj_step'],'formal_steps':0,'external_dispatch':0,
            'software_only_crash_fixture':rd(root/'checks/control_record/receipt.json')['software_fixtures'],
            'precompile_same_ELF_no_model_probe':rd(root/'build/latest_probe_pass.json').get('mode','see sealed probe receipt'),
            'nested_forwardskip_is_not_an_additional_timestep':True}
def main():
    a=argparse.ArgumentParser();a.add_argument('root',type=Path);a.add_argument('native_capture',type=Path);a.add_argument('output',type=Path);x=a.parse_args()
    j={'model_sha256':sha(x.root/'model/new_stop_bench.mjb'),'model_bytes':(x.root/'model/new_stop_bench.mjb').stat().st_size,'terminal':terminal(x.root),'finite':finite(x.root),'static':static(x.root,x.native_capture)}
    match(j['model_sha256'],EXPECTED_MODEL,'model identity')
    got0=verify_native_got(x.root,x.root/'qualification/operator_got')
    got1=verify_native_got(x.root,x.native_capture)
    match(got0['got'],got1['got'],'independent import bindings')
    j['actual_got']=got1
    j['process_accounting']=process_accounting(x.root,x.native_capture)
    j['status']='PASS'
    with x.output.open('x') as f:json.dump(j,f,sort_keys=True,indent=2);f.write('\n')
if __name__=='__main__':main()
