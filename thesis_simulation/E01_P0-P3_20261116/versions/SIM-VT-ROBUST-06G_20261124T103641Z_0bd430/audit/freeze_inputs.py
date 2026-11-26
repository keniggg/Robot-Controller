"""Re-derive frozen parent identities and independently read the Windows document as data."""
import csv
import hashlib
import io
import json
import platform
import re
import shutil
import struct
import sys
import zipfile
from pathlib import Path, PurePosixPath

ROOT = Path(__file__).resolve().parents[1]
VERS = ROOT.parent
F = VERS / 'SIM-VT-ROBUST-06F_20261124T085611Z_3fe88f'
PREP = VERS / 'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
C = VERS / 'SIM-VT-ROBUST-06C_20261124T051440Z_5bc589'
WINDOWS = VERS.parent.parent / 'ROBUST_06F_CHAT_REVIEW_20261124T094617Z.zip'
OUT = ROOT / 'source_inputs'

def require(test, name):
    if not test:
        raise ValueError(name)

def digest(data):
    return hashlib.sha256(data).hexdigest()

def filehash(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1048576), b''):
            h.update(block)
    return h.hexdigest()

def load(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))

def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf-8')

def manifest(text):
    pairs = [line.rstrip('\r').split('  ', 1) for line in text.splitlines()]
    result = {p:h for h,p in pairs}
    require(len(pairs)==len(result), 'ambiguous checksum manifest')
    return result

def read_csv(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))

def prepare():
    indexed = manifest((F/'SHA256SUMS').read_text())
    sources = {}
    def src(rel):
        p=F/rel
        h=filehash(p)
        require(indexed[rel]==h, rel)
        sources[rel]=h
        return p
    sys.path.insert(0,str(F/'native_launcher_06f'))
    import identity # audited zero-step file identity derivation, no native library loading
    pin=load(src('native_launcher_06f/identity_receipt.json'))
    require(identity.derive()==pin, '06F identities and dependencies')
    app=load(src('admission/future_edge_review.json'))
    src('admission/首次积分申请_待独立审批.md')
    state=src('native_launcher_06f/initial.bin').read_bytes()
    shape=load(src('terminal_invariance/strip5_full_domain.json'))
    incl=load(src('strip5_branch_bound/full_inclusion.json'))
    radius=next(r for r in incl['radii'] if r['radius_den']==32)
    pre=load(src('single_axis_preflight/receipt.json'))
    raw=load(src('watchdog/sessions/fea5a38583ce472fb21fd0d16eadc863/private_state.json'))
    abi=load(src('crb_analysis/native_abi_audit.json'))
    build=load(src('native_launcher_06f/build_receipt.json'))
    private=load(src('audit/originals/'+C.name+'/interval_transition/new_edges.json'))
    edge=private['steps'][0]
    require(app['reference_8']==shape['frozen_references'][0] and list(struct.unpack('<108d',state)[25:33])==app['reference_8'], 'row zero controls')
    require(digest(state)==pin['identities']['initial_state_hash'] and len(state)==864, 'state')
    require(edge['q1_enclosure']==app['expected_q_at_end'] and edge['v1_enclosure']==app['expected_dq_at_end'], 'edge bounds')
    require(radius['C_leaves']==32 and radius['C_unresolved']==0 and radius['B_P_norm_upper']<1/32 and radius['whole_native_inclusion'], 'terminal inclusion')
    roster=read_csv(src('single_axis_preflight/static_fcl_comparison.csv'))
    pairs=[dict(i=int(r['i']), j=int(r['j']), a=r['geometry1'], b=r['geometry2'], distance_m=float(r['current_m'])) for r in roster]
    require(len({(r['i'],r['j']) for r in pairs})==len(pairs)==85,'FCL roster')
    require([pre[k] for k in ['finite_prefixes','finite_reference_orderings','finite_inflight_subcases']]==[247,493,986],'case counts')
    cpu_block=Path('/proc/cpuinfo').read_text().split('\n\n')[0]
    cpu=dict(k.strip() and (k.strip(),v.strip()) for k,v in (r.split(':',1) for r in cpu_block.splitlines() if ':' in r))
    fp=dict(machine=platform.machine(),cpu_vendor=cpu['vendor_id'],cpu_family=cpu['cpu family'],cpu_model=cpu['model'],cpu_stepping=cpu['stepping'],cpu_name=cpu['model name'],flags_sha256=digest(' '.join(sorted(cpu['flags'].split())).encode()),binary64_bytes=8,mantissa_bits=53,mujoco_version=323,mujoco_hash=build['library_sha256'],libm_hash=abi['GOT']['sin']['sha'],sin_offset=abi['GOT']['sin']['offset'],cos_offset=abi['GOT']['cos']['offset'],rounding='nearest_even',ftz=False,daz=False)
    require(sys.float_info.mant_dig==53 and sys.byteorder=='little' and raw['abi'][:6]==[323,323,8,8,0,0] and raw['abi'][6] & 0xe040 == 0, 'frozen ABI control bits')
    require(filehash(Path(abi['GOT']['cos']['module']))==fp['libm_hash']==abi['GOT']['cos']['sha'],'libm')
    center=shape['center_template'][:];center[0]=app['reference_8'][0]
    freeze=dict(identities=pin['identities'],reference=app['reference_8'],initial_hex=state.hex(),source_id=digest(state),pairs=pairs,float_env=fp,model_path=str(PREP/'models/stop_bench/model.xml'),P=shape['P'],scale_D=shape['scale_D'],center=center,radius=1/32,p_norm_upper=radius['B_P_norm_upper'],q1_enclosure=edge['q1_enclosure'],v1_enclosure=edge['v1_enclosure'],warm1=edge['warmstart1'],q1=edge['q1'],v1=edge['v1'],local_clearance_lower_m=pre['continuous_safe_domain_lower_m'],provenance=sources,historical_primary_abi=raw['abi'],membership=shape['membership'],case_counts=[247,493,986],leaves=32,unresolved=0,current_native_budget=0)
    require(abs(pre['continuous_safe_domain_lower_m']*1000-43.488100)<0.000001,'clearance lower')
    (OUT/'initial.bin').write_bytes(state)
    save(OUT/'freeze.json',freeze)
    return sources

def windows():
    members=[]
    hand=manifest((F/'handoff/HANDOFF_SHA256SUMS').read_text())
    for rel,h in hand.items():require(filehash(F/'handoff'/rel)==h,rel)
    with zipfile.ZipFile(WINDOWS) as z:
        names=z.namelist()
        require(len(names)==len(set(names)) and z.testzip() is None, 'duplicate/CRC')
        checks=manifest(z.read('SHA256SUMS').decode('utf-8-sig'))
        require(set(checks)|{'SHA256SUMS'}==set(names), 'Windows coverage')
        for p,h in checks.items():
            require('\\' not in p and not PurePosixPath(p).is_absolute() and '..' not in PurePosixPath(p).parts,p)
            require(digest(z.read(p))==h,p)
            eq=p.startswith('sealed/')
            if eq:require(filehash(F/p[7:])==h,p)
            members.append(dict(path=p,sha256=h,matched_06F=eq))
        def rows(name):
            return list(csv.DictReader(io.StringIO(z.read(name).decode('utf-8-sig'))))
        for r in rows('package_source_mapping.csv'):
            require(checks[r['member']]==r['sha256'],r['member'])
        verification=json.loads(z.read('verification.json'))
        packages={}
        for tag,kind in [('full','WINDOWS_HANDOFF'),('small','CHAT_REVIEW')]:
            archive=next((F/'handoff').glob('*_'+kind+'.zip'))
            require(verification['inputs'][tag]['sha256']==hand[archive.name] and verification['inputs'][tag]['bytes']==archive.stat().st_size,tag)
            packages[tag]=dict(file=archive.name,sha256=hand[archive.name],size=archive.stat().st_size)
        common=rows('zip_source_mapping.csv')
        small=next((F/'handoff').glob('*_CHAT_REVIEW.zip'))
        large=next((F/'handoff').glob('*_WINDOWS_HANDOFF.zip'))
        with zipfile.ZipFile(small) as s,zipfile.ZipFile(large) as l:
            for r in common:
                p=r['path'];sb=s.read(p);lb=l.read(p)
                require(digest(sb)==r['sha256'] and ((sb==lb)==(r['match']=='True')) and len(sb)==int(r['bytes']), p)
        text=z.read('admission_final.md').decode('utf-8-sig')
        require('APPLICATION_READY_ONLY' in text,'Windows disposition')
    with (OUT/'windows_members.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=members[0]);w.writeheader();w.writerows(members)
    shutil.copyfile(WINDOWS,OUT/WINDOWS.name)
    save(OUT/'windows_receipt.json', dict(zip_sha256=filehash(WINDOWS),size=WINDOWS.stat().st_size,members=len(names),verified_payload=len(members),sealed_matches=sum(r['matched_06F'] for r in members),cross_zip_pairs_checked=len(common),handoff=packages,decision='APPLICATION_READY_ONLY',windows_code_executed=0))
if __name__=='__main__':
    prepare()
    windows()
