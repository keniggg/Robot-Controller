"""Assemble and verify release inputs without loading either MuJoCo executable."""
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
from p0 import ROOT,G,sha,check,read
def under(p):return p.relative_to(ROOT).as_posix()
def cmd(*args):return subprocess.check_output(args,text=True,env=dict(os.environ,LC_ALL='C'))
def sources():
    names={'audit/input_identity.json','admission/ONE_SHOT_RELEASE_CONTRACT.json','audit/windows_input_receipt.json',
        'atomic_preflight/qualification_receipt.json','final_deadline/FINAL_DEADLINE_GATE.json',
        'inputs/freeze.json','inputs/initial.bin','inputs/watchdog_policy.json','inputs/static_fcl_comparison.csv',
        'inputs/full_inclusion.json','inputs/parent_build_receipt.json','trust_anchor/release_candidate.pub',
        'trust_anchor/software_ledger_origin.json','trust_anchor/release_candidate.identity.json','trust_anchor/test_witness.identity.json',
        'trust_anchor/test_witness.pub','audit/release_manifest.py'}
    roots=['release_candidate','zero_budget_build','one_shot_build','parent_child_handshake','final_deadline',
        'persistent_ledger','independent_observer','trust_anchor','atomic_preflight']
    code={'.py','.cpp','.c','.hpp','.h','.map','.so','.o','.sh','.cc'}
    for name in roots:
        for p in (ROOT/name).rglob('*'):
            if not p.is_file() or p.is_symlink():continue
            if name=='atomic_preflight' and p.parent!=ROOT/name:continue
            if p.suffix in code or (name in ('one_shot_build','zero_budget_build') and p.suffix in ('','.json','.txt','.log')):
                if any(s in p.parts for s in ['__pycache__','software_witness_store']):continue
                names.add(under(p))
    return sorted(names)
def main():
    inputs=read(ROOT/'audit/input_identity.json')
    files={name:sha(ROOT/name) for name in sources()}
    deps=dict(inputs['abi_dependencies']); binary={}
    for label,budget in [('zero_budget_build',0),('one_shot_build',1)]:
        candidates=[p for p in (ROOT/label).rglob('*') if p.is_file() and p.suffix!='.o' and p.open('rb').read(4)==b'\x7fELF']
        check(len(candidates)==1,'exactly one runtime ELF '+label+' '+str(candidates))
        p=candidates[0];rel=under(p)
        dis=cmd('objdump','-d','-C',str(p));syms=cmd('nm','-D',str(p));ld=cmd('ldd',str(p))
        call=re.findall(r'^\s*([0-9a-f]+):.*\s(callq?|jmpq?)\s+[^\n]*?<mj_step@plt>\s*$',dis,re.M)
        check(len(call)==budget and all(op.startswith('call') for _,op in call),'mj_step site count')
        check((' U mj_step' in syms)==bool(budget),'dynamic symbol count')
        objects=[name for name in files if name.startswith(label+'/') and name.endswith('.o')]
        check(len(objects)>=1,'objects missing '+label)
        for token in re.findall(r'(?:=>\s+|^\s*)(/\S+)\s+\(0x',ld,re.M):
            resolved=str(Path(token).resolve(strict=True));h=sha(resolved)
            check(resolved not in deps or deps[resolved]==h,'live dependency changed')
            deps[resolved]=h
        files[rel]=sha(p)
        binary[label]=dict(compiled_budget=budget,path=rel,sha256=files[rel],objects=objects,step_call_sites=call,
            mj_step_in_dynamic_symbols=bool(budget),required_libraries=cmd('readelf','-d',str(p)).splitlines())
    parent_seal={n:h for h,n in (line.split('  ',1) for line in (G/'SHA256SUMS').read_text().splitlines())}
    for n in ['authorization/ticket.py','crash_protection/ledger.py','post_step_audit/check.py','one_shot_executor/substitute.py','one_shot_executor/transaction.py']:
        deps[str(G/n)]=parent_seal[n]
    for path,h in deps.items():check(sha(path)==h,path)
    check(files['trust_anchor/release_candidate.pub']=='2f9edc7d660b270efa74136efb52cbd4b54c15313e6b90059f8013ab33b77a08','release key')
    check(files['trust_anchor/test_witness.pub']=='d437ed6381ae11eecc553919ef8627899cd1ef49bd8e2b7c10f2d81fe3dc7dc6','substitute witness key')
    data=dict(schema='SIM-VT-ROBUST-06H/release-manifest/v1',version=ROOT.name,members=files,dependencies=deps,
        native_builds=binary,identities=inputs['identities'],physics_abi=inputs['mujoco_version'],compiler=inputs['compiler'],
        compiler_sha256=inputs['compiler_sha256'],cpu_fp=inputs['host_cpu'],fp_probe=inputs['host_fp_probe'],
        local_geometry=inputs['geometry'],prefix_counts=inputs['prefix_counts'],terminal_proof=inputs['A_R_32'],
        reference_index=0,proposed_steps=1,dt=0.002,effective_budget=0,
        disposition='BLOCKED_NO_QUALIFIED_FINAL_NATIVE_PREFLIGHT',
        model_import={'required_format':'MJB','expected_sha256':read(ROOT/'atomic_preflight/qualification_receipt.json')['mjb_sha256'],
            'qualified_bytes_available':False,'final_native_validation':'NOT_RUN'},whole_round_zero_step_requirement='FAILED')
    out=ROOT/'release_candidate/RELEASE_CANDIDATE_MANIFEST.json'
    with out.open('x') as f:json.dump(data,f,sort_keys=True,indent=2);f.write('\n')
    print(len(files),len(deps),sha(out))
if __name__=='__main__':main()
