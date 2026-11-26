"""Read freeze evidence, never load a simulation library or model."""
from pathlib import Path
import hashlib, json, re, subprocess
D = Path(__file__).resolve().parent
V = D.parent.parent
H = V / 'SIM-VT-ROBUST-06H_20261124T113958Z_95ce06'
S = V / 'SIM-REUSE-01_20261119T012026Z_3b8ebc/source_snapshot/.worktrees/protocol-v3-upgrade/.runtime/mujoco-3.2.3/mujoco'
LIB = S / 'libmujoco.so.3.2.3'
EXPECTED = '78f5455cbcbc2b4c1452f09a096aaa1d79893d63bbeb0bad93f610ddde19d264'
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def output(*cmd):
    return subprocess.check_output(cmd,text=True)
def audit():
    assert sha(LIB)==EXPECTED
    archived = H / 'atomic_preflight/incident_xml_compiler/TryCompile_objdump.txt'
    src = V/'SIM-VT-ROBUST-06B_20261124T045009Z_1f3921/native_discrete_model/upstream_3.2.3/src/engine/engine_forward.c'
    nearby=output('objdump','-d','-C','--start-address=0x2cf510','--stop-address=0x2cf56d',str(LIB))
    calls={int(i,16):n for i,n in re.findall(r'\s([a-f0-9]+):[^\n]*?callq?\s+\S+\s+<([^>]+)>',nearby)}
    good={0x2cf526:'mj_makeRawData@plt',0x2cf55f:'mj_step@plt',0x2cf568:'mj_deleteData@plt'}
    for pc,sym in good.items():
        assert calls[pc]==sym and (hex(pc)[2:]+':') in archived.read_text() and sym in archived.read_text()
    syms=output('nm','-n',str(LIB))
    names=('mj_step','mj_step1','mj_step2','mj_stepSkip','mj_Euler','mj_EulerSkip','mj_RungeKutta','mj_implicit','mj_implicitSkip','mj_advance','mj_makeRawData','mj_deleteData','mj_loadXML')
    off={n:int(re.search(r'^([a-f0-9]+) [tT] '+n+'$',syms,re.M).group(1),16) for n in names}
    dis=output('objdump','-d',str(LIB)).splitlines()
    edges=[x.strip() for x in dis if re.search(r'\b(?:callq?|jmpq?)\s+\S+\s+<mj_step(?:@plt)?>',x)]
    rels=[x.strip() for x in output('readelf','-Wr',str(LIB)).splitlines() if re.search(r'\bmj_step\s',x)]
    header=S/'include/mujoco/mjdata.h'
    return {'frozen_library':str(LIB),'library_sha256':EXPECTED,'archived_disassembly':str(archived),'archived_sha256':sha(archived),'source':str(src),'source_sha256':sha(src),'data_layout_header':str(header),'data_layout_header_sha256':sha(header),'expected_callsite_return_offset':'0x2cf564','temporary_allocator_return_offset':'0x2cf52b','temporary_destroy_return_offset':'0x2cf56d','body_offsets':off,'fixed_call_instructions':nearby,'direct_branches_to_step_body_or_plt':edges,'step_relocations':rels,'coverage_note':'Function-body sentinel covers resolved direct/indirect/PLT calls on the pinned ELF. Disassembly direct-edge inventory alone is not an indirect-call proof.'}
if __name__=='__main__':
    print(json.dumps(audit(),indent=2))
