"""Check frozen inputs with standard library and ELF binutils. Never load the DSOs."""
import csv
import hashlib
import json
from pathlib import Path
import re
import struct
import subprocess

ROOT = Path(__file__).resolve().parents[1]
H = ROOT / 'inputs/06H'
MAN = json.loads((H/'release_candidate/RELEASE_CANDIDATE_MANIFEST.json').read_bytes())
FREEZE = json.loads((H/'inputs/freeze.json').read_bytes())

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def table(path, rows):
    with (ROOT/path).open('w', newline='', encoding='utf-8') as out:
        writer = csv.DictWriter(out, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

def tool(*args):
    return subprocess.check_output(args, encoding='utf-8', errors='strict')

def main():
    static = H/'atomic_preflight/one_shot_static'
    initial = (H/'inputs/initial.bin').read_bytes()
    assert len(initial)==864 and bytes.fromhex(FREEZE['initial_hex'])==initial
    assert hashlib.sha256(initial).hexdigest()==FREEZE['identities']['initial_state_hash']
    with (static/'state108.csv').open() as f:
        layout = list(csv.DictReader(f))
    slots = []
    for i, (old, (value,)) in enumerate(zip(layout,struct.iter_unpack('<d',initial))):
        raw = initial[8*i:8*i+8].hex()
        assert i==int(old['slot']) and raw==old['source_bytes_hex']
        slots.append(dict(slot=i,component=old['component'],signed_source_hex=raw,value=value,
                          final_zero_readback=None,final_one_readback=None))
    assert len(slots)==len(layout)==108 and slots[0]['value']==0
    ctrl = [s['value'] for s in slots if s['component']=='ctrl']
    assert ctrl==FREEZE['reference'] and ctrl[-2:]==[-.02499,.02499]
    table('final_elf_preflight/frozen_slots.csv', slots)
    pairs = FREEZE['pairs']
    with (static/'fcl85.csv').open() as f:
        archived = list(csv.DictReader(f))
    distances = []
    for i,(p,old) in enumerate(zip(pairs,archived)):
        assert (p['a'],p['b'])==(old['a'],old['b']) and i==int(old['row'])
        assert struct.pack('<d',p['distance_m'])==struct.pack('<d', float(old['expected_m']))
        distances.append(dict(index=i,body_a=p['a'],body_b=p['b'],signed_reference_m=p['distance_m'],
                              historical_xml_observation_m=float(old['distance_m']),
                              final_zero_observation_m=None, final_one_observation_m=None))
    assert len(distances)==len(archived)==85
    table('same_state_fcl/pair_reference.csv', distances)
    builds = {}
    for name in ('zero_budget_build/native_zero.so','one_shot_build/native_one.so'):
        path=H/name
        assert sha(path)==MAN['members'][name]
        sym=tool('readelf','--dyn-syms','--wide',str(path))
        reloc=tool('readelf','-Wr',str(path))
        dyn=tool('readelf','-dW',str(path))
        callsites=[]
        for line in tool('objdump','-d',str(path)).splitlines():
            if re.search(r'\bcallq?\s+.*<mj_step@plt>',line):
                callsites.append(line.strip())
        def imported(func):
            return bool(re.search(r'\bUND\s+'+func+r'(?:@[^\s]+)?\s*$',sym,re.M))
        files = []
        for suffix,body in [('dynsym',sym),('reloc',reloc),('dynamic',dyn)]:
            dest=ROOT/'final_elf_preflight'/(path.stem+'_'+suffix+'.txt')
            dest.write_text(body, encoding='utf-8')
            files.append(str(dest.relative_to(ROOT)))
        builds[path.stem]=dict(path='inputs/06H/'+name,bytes=path.stat().st_size,sha256=sha(path),
            direct_dynamic_needs=re.findall(r'\(NEEDED\).*?\[(.*?)\]',dyn),
            loadModel_import=imported('mj_loadModel'),loadXML_import=imported('mj_loadXML'),
            step_import=imported('mj_step'),step_plt_call_sites=callsites,artifacts=files)
        assert imported('mj_loadModel') and not imported('mj_loadXML') and not imported('mj_compile')
        assert len(callsites)==int(path.stem=='native_one') and imported('mj_step')==(path.stem=='native_one')
    payload=dict(scope='FILE_BYTES_ONLY',final_elf=builds,signed_manifest='inputs/06H/release_candidate/RELEASE_CANDIDATE_MANIFEST.json',
                 inputs_hashes={str(p.relative_to(ROOT)):sha(p) for p in
                                (H/'inputs/initial.bin',H/'inputs/freeze.json',static/'state108.csv',static/'fcl85.csv',
                                 H/'release_candidate/native/native.cpp',H/'release_candidate/native/geometry.cpp')},
                 source_state_sha=hashlib.sha256(initial).hexdigest(),reference=ctrl,
                 source_qpos=[s['value'] for s in slots if s['component']=='qpos'],
                 source_slots=108,pair_reference_count=85,min_reference_pair=min(distances,key=lambda p:p['signed_reference_m']),
                 expected_mjb=MAN['model_import']['expected_sha256'],queue_and_owner_evidence='source contract; no final worker observations in this static audit')
    (ROOT/'final_elf_preflight/file_identity.json').write_text(json.dumps(payload,ensure_ascii=False,indent=2)+'\n')
    print('Verified two signed ELF images, 108 input slots and 85 reference pairs, offline.')
if __name__=='__main__': main()
