"""Reconcile frozen ELF symbol extents and callsites with the previous GDB registration, without loading a library."""
import csv,hashlib,json,re,subprocess
from pathlib import Path
D=Path(__file__).resolve().parent
P3=D.parent.parent/'SIM-VT-ROBUST-06K-PREBUILD-03_20261125T052512Z_20c997'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def run(*argv):return subprocess.check_output(argv,text=True)
def main():
 old=json.loads((P3/'counter_integration/sdk_zero_only/receipt.json').read_bytes())
 used=json.loads((P3/'counter_integration/consumed_inputs.json').read_bytes())
 sdk=Path(next(x['path'] for x in used if x['path'].endswith('libmujoco.so.3.2.3')))
 assert sha(sdk)==old['sdk_sha256']=='78f5455cbcbc2b4c1452f09a096aaa1d79893d63bbeb0bad93f610ddde19d264'
 symbols={}
 for line in run('nm','-anS',str(sdk)).splitlines():
    m=re.match(r'^(\w+)\s+(\w+)\s+([A-Za-z])\s+(.+)',line)
    if m and re.fullmatch('[0-9a-fA-F]+',m[1]):symbols[m[4]]=(int(m[1],16),int(m[2],16),m[3])
 compiler=next(k for k in symbols if 'TryCompile' in k and symbols[k][2] in ('t','T'))
 roles={'mj_step':'top_level','mj_step1':'split_phase_without_normal_time_advance','mj_step2':'split_phase_integrator',
    'mj_stepSkip':'alternate_step','mj_Euler':'Euler','mj_EulerSkip':'Euler_skip','mj_RungeKutta':'Runge_Kutta',
    'mj_implicit':'implicit','mj_implicitSkip':'implicit_skip','mj_advance':'state_and_clock_advancement',
    'mj_makeRawData':'allocation','mj_deleteData':'release','mj_loadXML':'XML_loader','mj_compile':'compiler','mj_loadModel':'MJB_loader',
    'mj_parseXML':'parser','TryCompile_entry':'compiler_try','mj_integratePos':'position_vector_helper_no_clock_or_full_step',
    'mj_parseXMLString':'string_parser','mj_forwardSkip':'control_callback_dispatch','mj_loadPluginLibrary':'dynamic_plugin_loading',
    'mj_loadAllPluginLibraries':'dynamic_plugin_loading','mj_initPlugin':'plugin_initialization',
    'mjcb_control':'callback_pointer_slot','mjcb_passive':'callback_pointer_slot'}
 record=[];code=[];loc=[];site_offsets={'alloc_call':0x2cf526,'alloc_return':0x2cf52b,'step_call':0x2cf55f,'step_return':0x2cf564,'free_call':0x2cf568,'free_return':0x2cf56d}
 for role,category in roles.items():
    name=compiler if role=='TryCompile_entry' else role
    x=symbols.get(name)
    if x is None:
       record.append(dict(name=role,category=category,relative_pc=None,bytes=None,registered_03=False,direct_calls=None,indirect_calls=None));continue
    offset,size,kind=x;oldaddr=old['registered'].get(role);seen=oldaddr is not None
    if seen:assert int(oldaddr,16)-old['base']==offset
    calls=[];fnptr=[]
    if kind in ('T','t'):
       asm=run('objdump','-dw','--start-address='+hex(offset),'--stop-address='+hex(offset+size),str(sdk))
       for line in asm.splitlines():
          if re.search(r'\b(?:callq?|jmpq?)\s+\*',line):fnptr.append(line.strip())
          elif re.search(r'\b(?:callq?|jmpq?)\s+',line) and '@plt>' in line or re.search(r'\bcallq?\s+\w+ <mj_advance>',line):calls.append(line.strip())
       code.append(dict(name=role,assembled_sha256=hashlib.sha256(asm.encode()).hexdigest(),indirect_count=len(fnptr),
          indirect_records=fnptr,direct_count=len(calls),selected_direct=[s for s in calls if any(k in s for k in ('mj_step','mj_Euler','mj_advance','mj_implicit','mj_RungeKutta','mj_integratePos','mj_makeRawData','mj_deleteData','mj_initPlugin','mj_compile','mj_forward','dlopen','dlsym'))]))
    record.append(dict(name=role,category=category,relative_pc=hex(offset),bytes=size,registered_03=seen,direct_calls=len(calls),indirect_calls=len(fnptr)))
 for k,n in site_offsets.items():
    assert int(old['registered'][k],16)-old['base']==n
    record.append(dict(name=k,category='inside_TryCompile',relative_pc=hex(n),bytes=None,registered_03=True,direct_calls=None,indirect_calls=None))
 assert sum(r['registered_03'] for r in record)==len(old['registered'])==23 and old['hits']==[]
 with (D/'INTEGRATOR_ENTRYPOINT_AUDIT.csv').open('x',newline='') as f:
    w=csv.DictWriter(f,fieldnames=record[0].keys());w.writeheader();w.writerows(record)
 rel=run('readelf','-rW',str(sdk))
 selected=[s for s in rel.splitlines() if re.search(r'\s(?:mj_step\w*|mj_Euler\w*|mj_implicit\w*|mj_RungeKutta|mjcb_control|mjcb_passive|dlopen|dlsym)\b',s)]
 input_rows=[{'path':str(sdk),'sha256':sha(sdk)}]
 for file in ('counter_integration/sdk_zero_only/receipt.json','counter_integration/consumed_inputs.json'):
    input_rows.append({'path':str(P3/file),'sha256':sha(P3/file)})
 static=json.loads(next(Path(x['path']) for x in used if x['path'].endswith('counter_link/static_audit.json')).read_bytes())
 src=next(Path(k) for k in static['sources'] if k.endswith('engine_forward.c'))
 assert sha(src)==static['sources'][str(src)];input_rows.append(dict(path=str(src),sha256=sha(src)))
 lines=src.read_text().splitlines()
 for num,line in enumerate(lines,1):
    if any(c in line for c in ('mj_advance(m,','d->time +=','plugin->advance(','mjcb_control(m,','mj_integratePos(m,','mj_Euler(m, d)','mj_implicit(m, d)','mj_RungeKutta(m, d')):loc.append(dict(line=num,text=line.strip()))
 (D/'static_evidence.json').write_text(json.dumps(dict(inputs=input_rows,frozen_disassembly=code,selected_relocations=selected,engine_lines=loc,
 historical_hits=old['hits'],current_dso_load=0,current_registration=0,current_model_calls=0),indent=2,ensure_ascii=False)+'\n')
if __name__=='__main__':main()
