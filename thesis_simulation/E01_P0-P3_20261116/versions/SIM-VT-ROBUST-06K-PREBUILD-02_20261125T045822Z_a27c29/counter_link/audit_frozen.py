"""Static binutils/source audit + replay of records only. No dynamic loads, debugger or model calls."""
import hashlib,json,re,subprocess,sys
from pathlib import Path
from edge_machine import TemporaryEdge,Denied
from frozen_events import FrozenStops,SDK_SHA,TIME_OFFSET,OFFSETS
D=Path(__file__).resolve().parent
K=D.parents[1]/'SIM-VT-ROBUST-06K_20261125T033326Z_ba3d6e'
def load(p):return json.loads(p.read_bytes())
def dump(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,ensure_ascii=False);f.write('\n')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def get(*args):return subprocess.check_output([str(x) for x in args],text=True)
def main():
    n=K/'compiler_step_accounting';profile=load(n/'frozen_profile.json');layout=load(n/'frozen_time_layout.json')
    sdk=Path(profile['frozen_library']);forward=Path(profile['source']);io=forward.parent/'engine_io.c'
    header=Path(profile['data_layout_header']);assert sha(sdk)==profile['library_sha256']==SDK_SHA and sha(forward)==profile['source_sha256'] and sha(header)==profile['data_layout_header_sha256']
    assert layout['mjData_time_offset_bytes']==TIME_OFFSET and layout['fixture_time_offset_bytes']==0
    archive=Path(profile['archived_disassembly']);assert sha(archive)==profile['archived_sha256']
    asm=get('objdump','-dC','--start-address=0x2cf510','--stop-address=0x2cf57c',sdk)
    for addr,cal in [(0x2cf526,'mj_makeRawData'),(0x2cf55f,'mj_step'),(0x2cf568,'mj_deleteData')]:
        assert re.search(f'{addr:x}:.*callq?.*<{cal}@plt>',asm)
    (D/'frozen_trycompile.asm.txt').write_text(asm)
    nm=get('nm','-nS',sdk)
    body={}
    for name,offset in profile['body_offsets'].items():
        rx=re.search(r'^([0-9a-f]+) ([0-9a-f]+) [tT] '+name+'$',nm,re.M)
        assert rx and int(rx[1],16)==offset
        body[name]={'start':offset,'size':int(rx[2],16)}
    logs={}; names=['ok','fixed_dso_no_model','crash']
    for key in names:
        p=K/'tests/counter/attempt_3'/key/'events.jsonl'
        data=[json.loads(l) for l in p.read_text().splitlines()]
        assert all(r['seq']==i for i,r in enumerate(data,1))
        logs[key]={'path':str(p),'sha256':sha(p),'records':len(data),'final':data[-1]}
        if key=='fixed_dso_no_model':
            armed=next(r for r in data if r['kind']=='FROZEN_LIBRARY_BODY_SENTINELS_ARMED')
            base=int(armed['load_base'],16)
            assert all(int(armed['resolved_addresses'][name],16)==base+b['start'] for name,b in body.items())
            assert len(armed['resolved_addresses'])==16 and data[-1]['counts']['admitted_entries']==0
        if key=='crash':
            assert data[-1]['unmatched_entries']==1
            logs[key]['postmortem_verdict']='OUTCOME_UNKNOWN'
    src=forward.read_text().splitlines();ios=io.read_text().splitlines()
    def locus(lines,s):return next(i for i,x in enumerate(lines,1) if s in x)
    code={'step_start':locus(src,'void mj_step('),'step_forward':next(i for i in range(1065,1090) if 'mj_forward(m, d)' in src[i-1]),
        'step_integrator_switch':locus(src,'switch ((mjtIntegrator) m->opt.integrator)'), 'time_advance':locus(src,'d->time += m->opt.timestep'),
        'allocator':locus(ios,'void mj_makeRawData('),'delete_data':locus(ios,'void mj_deleteData(')}
    files=[sdk,archive,forward,io,header,n/'observe.py',n/'frozen_profile.json',n/'frozen_time_layout.json',
        K/'build_isolation/build_only_worker.c',K/'build_isolation/prospective_worker.o',D/'edge_machine.py',D/'frozen_events.py']
    obj=K/'build_isolation/prospective_worker.o'
    r=get('objdump','-drwC','--disassemble=build_under_observation',obj)
    s=get('nm','-u',obj);assert ' U k06_verified_parent_build_grant_and_live_counter' in s
    assert r.index('k06_verified_parent_build_grant_and_live_counter') < r.index('k06_compile_begin-') < r.index('callq  *%r14') < r.index('k06_compile_end-')
    assert 'REL (Relocatable file)' in get('readelf','-hW',obj)
    (D/'frozen_worker.asm.txt').write_text(r)
    dump(D/'static_audit.json',{'sdk_sha256':SDK_SHA,'sources':{str(p):sha(p) for p in files},'engine_line_numbers':code,
         'SDK_function_extent':body,'trycompile_call_offsets':OFFSETS,'time_layout':layout,'archived_observations':logs,
         'actual_K02_model_calls':0,'real_positive_body_returns_observed_in_K02':0,
         'real_pinned_runtime_binding':'06K historical load-only 13 function and 3 site sentinels; no model, no positive flow',
         'original_build_abi':'int k06_verified_parent_build_grant_and_live_counter(void), strong unresolved C symbol',
         'actual_formal_build_worker_linked':False})
    return body,base

def replay(body,base):
    """Feed the SDK decoder recorded-shape inputs against private synthetic memory."""
    sites={k:base+OFFSETS[k] for k in ['alloc_return','step_return','free_return']}
    sites.update(step_body=base+body['mj_step']['start'],step_end=base+body['mj_step']['start']+body['mj_step']['size'])
    results=[]
    for case in ('nominal','data_unknown','main_data','return_without_entry','wrong_caller','second_entry','time_missing','thread_changed'):
        records=[];ma=TemporaryEdge(sites,123,'SYNTHETIC',lambda k,e:records.append(k),1,main_data=808)
        ma.arm(independent_budget_checked=True,counter_identity_checked=True)
        t=FrozenStops(base,{n:v['start'] for n,v in body.items()},SDK_SHA,sites,ma)
        seed={'pid':123,'tid':123,'instance':'SYNTHETIC','mono_ns':1,'pc':0,'stack':[],'regs':{}}
        ma.accept(dict(seed,event='BEGIN',model=0,data=0,site=0))
        model,data,slot,sp=101,300,500,700
        words={slot:data,sp:sites['step_return']};memory={data+TIME_OFFSET:0.0}
        def feed(addr,**regs):
            s=dict(seed,pc=addr,regs=regs,stack=[addr,sites['step_return']])
            if case=='thread_changed':s['tid']=321
            t.consume(s,words.__getitem__,memory.__getitem__)
        try:
            feed(base+OFFSETS['alloc_call'],rdi=slot,rsi=model);feed(sites['alloc_return'])
            if case=='return_without_entry':feed(sites['step_return'])
            if case=='data_unknown':data=399
            if case=='main_data':data=808
            if case=='wrong_caller':words[sp]+=8
            if case=='time_missing':memory.clear()
            feed(sites['step_body'],rdi=model,rsi=data,rsp=sp)
            memory[data+TIME_OFFSET]=0.002
            feed(sites['step_return'])
            if case=='second_entry':feed(sites['step_body'],rdi=model,rsi=data,rsp=sp)
            feed(base+OFFSETS['free_call'],rdi=data);feed(sites['free_return'])
            ma.accept(dict(seed,event='END',model=0,data=0,site=0))
            reason='';state=ma.phase
        except (ValueError,KeyError) as exc:
            reason=str(exc);state=ma.phase
        expected='FINISHED' if case=='nominal' else 'FAULT'
        assert state==expected and ma.entries==ma.returns==(1 if case in ('nominal','second_entry') else 0)
        results.append({'case':case,'expected_phase':expected,'actual_phase':state,'reservations':records,'reason':reason})
    dump(D/'sdk_decoder_fixture.json',{'scope':'synthetic register and object memory at pinned SDK offsets; offline decoder, zero actual SDK symbols entered',
        'runtime_body_bounds':sites,'time_address_offset':TIME_OFFSET,'cases':results})
if __name__=='__main__':replay(*main())
