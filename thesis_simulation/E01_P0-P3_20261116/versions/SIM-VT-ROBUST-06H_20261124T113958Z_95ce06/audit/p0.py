"""Pin parent evidence before permitting H builds; no physics executor is imported."""
import csv
import hashlib
import json
import os
import platform
import shutil
import struct
import subprocess
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
V=ROOT.parent
G=V/'SIM-VT-ROBUST-06G_20261124T103641Z_0bd430'
F=V/'SIM-VT-ROBUST-06F_20261124T085611Z_3fe88f'
E=V/'SIM-VT-ROBUST-06E_20261124T065303Z_32d678'
def sha(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()
def read(p):return json.loads(Path(p).read_bytes())
def put(p,obj):Path(p).write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def check(yes,label):
    if not yes:raise ValueError(label)
def tab(p):return list(csv.DictReader(p.read_text(encoding='utf-8-sig').splitlines()))
def main():
    expectations={'G':G,'F':F,'E':E}
    parents={}
    for k,folder in expectations.items():
        for name in ('SHA256SUMS','handoff/HANDOFF_SHA256SUMS'):
            m=folder/name
            proc=subprocess.run(['sha256sum','-c','--quiet',m.name],cwd=m.parent,check=True)
            parents[k+'_'+m.name]={'sha256':sha(m),'files_checked':len(m.read_text().splitlines())}
    # Pin parent G to its known published ZIP before treating its own receipts as authoritative.
    full=next((G/'handoff').glob('*_WINDOWS_HANDOFF.zip'));small=next((G/'handoff').glob('*_CHAT_REVIEW.zip'))
    check(sha(full)=='d045e67ef8185e084f7021a07b93ccea1ca5a014f67f272c752be5bb967b7be6' and
          sha(small)=='0d5b738497fe1205bb4b3ae5cdf1ce496265de0811077f1fc4d7428ff1522d20','parent G seals')
    import zipfile
    with zipfile.ZipFile(full) as z:
        check(z.read('SHA256SUMS')==(G/'SHA256SUMS').read_bytes(),'G manifest vs archived package')
    sys.path.insert(0,str(F/'native_launcher_06f'))
    import identity
    ids=identity.derive()
    cfg=read(G/'source_inputs/freeze.json')
    check(ids==read(F/'native_launcher_06f/identity_receipt.json') and ids['identities']==cfg['identities'] and len(cfg['identities'])==10,'derived ten identities')
    for name,h in cfg['provenance'].items():check(sha(F/name)==h,name)
    b=read(G/'one_shot_executor/native/build_receipt.json')
    for name,h in b['artifacts'].items():check(sha(G/'one_shot_executor/native'/name)==h,name)
    for p,h in b['runtime_dependencies'].items():check(sha(p)==h,p)
    compiler=Path(b['compiler_commands'][0][0]);check(sha(compiler)==b['compiler_sha256'],'compiler')
    cc= b['compiler_commands'][0]
    check(all(flag in cc for flag in ['-fno-fast-math','-ffp-contract=off','-frounding-math']), 'compiler options')
    fpenv=cfg['float_env'];lib=next(p for p in b['runtime_dependencies'] if '/libm-' in p)
    fp=json.loads(subprocess.check_output([str(G/'audit/probe_fp'),lib]))
    for k in ['mantissa_bits','double_bytes','rounding_mode','sin_offset','cos_offset','mxcsr_control_masked']:
        check(fp[k]==read(G/'audit/fp_probe.json')[k],k)
    aff=os.sched_getaffinity(0);seen=set()
    for block in Path('/proc/cpuinfo').read_text().strip().split('\n\n'):
        c=dict((k.strip(),v.strip()) for k,v in (r.split(':',1) for r in block.splitlines() if ':' in r))
        n=int(c['processor'])
        if n in aff:
            seen.add(n)
            actual=[platform.machine(),c['vendor_id'],c['cpu family'],c['model'],c['stepping'],c['model name'],hashlib.sha256(' '.join(sorted(c['flags'].split())).encode()).hexdigest()]
            check(actual==[fpenv[k] for k in ['machine','cpu_vendor','cpu_family','cpu_model','cpu_stepping','cpu_name','flags_sha256']], 'CPU '+str(n))
    check(aff==seen,'all allowed CPUs')
    initial=G/'source_inputs/initial.bin'
    check(sha(initial)==cfg['identities']['initial_state_hash'] and struct.unpack('<108d',initial.read_bytes())[25:33]==tuple(cfg['reference']),'initial/ctrl')
    proof=read(F/'strip5_branch_bound/full_inclusion.json')
    rad=next(x for x in proof['radii'] if x['radius_den']==32)
    check(rad['C_leaves']==32 and rad['C_unresolved']==0 and rad['B_P_norm_upper']==cfg['p_norm_upper']==0.03113479698499538,'proof')
    check([len(tab(F/('prefix_rebinding/'+n))) for n in ['247_prefix.csv','493_timing.csv','986_inflight.csv']]==cfg['case_counts']==[247,493,986],'prefixes')
    check(len({(v['i'],v['j']) for v in cfg['pairs']})==85 and cfg['local_clearance_lower_m']==0.04348810025886266,'local geometric certificate')
    check(read(G/'admission/decision.json')['status']=='APPLICATION_READY_ONLY','parent decision')
    out=ROOT/'inputs'
    for p,dest in [(G/'source_inputs/freeze.json','freeze.json'),(initial,'initial.bin'),(G/'source_inputs/parent_watchdog_policy.json','watchdog_policy.json'),(G/'SHA256SUMS','06G_SHA256SUMS'),(F/'strip5_branch_bound/full_inclusion.json','full_inclusion.json'),(F/'single_axis_preflight/static_fcl_comparison.csv','static_fcl_comparison.csv'),(G/'one_shot_executor/native/build_receipt.json','parent_build_receipt.json'),(G/'admission/decision.json','06G_decision.json')]:
        shutil.copyfile(p,out/dest)
    put(ROOT/'audit/input_identity.json',dict(status='PASS',parent_archives=parents,parent_G_zip_sha256=sha(full),identities=ids['identities'],
        freeze_sha256=sha(out/'freeze.json'),source_inputs={p.name:sha(p) for p in out.iterdir() if p.is_file()},compiler=str(compiler),
        compiler_sha256=sha(compiler),compiler_options=cc,abi_dependencies=b['runtime_dependencies'],host_cpu=fpenv,active_cpus=sorted(seen),
        host_fp_probe=fp,mujoco_version='3.2.3',checked_abi_headers=b['headers'],source_binary_sha256=sha(G/'one_shot_executor/native/native_zero.so'),
        A_R_32={'radius':1/32,'successor_upper':cfg['p_norm_upper'],'leaves':32,'unresolved':0,'proof_sha256':sha(F/'strip5_branch_bound/full_inclusion.json')},
        geometry={'pairs':85,'local_lower_m':cfg['local_clearance_lower_m'],'roster_hash':ids['fcl_roster']},prefix_counts=cfg['case_counts'],
        physical_steps=0))
if __name__=='__main__':main()
