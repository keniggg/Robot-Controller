"""Read a pinned parent release as data; do not dlopen an ELF or run a parent program."""
import gzip
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]
H = ROOT.parent / 'SIM-VT-ROBUST-06H_20261124T113958Z_95ce06'
J = ROOT.parent / 'SIM-VT-ROBUST-06J_20261125T030413Z_2aa19c'
OUT = ROOT / 'one_shot_rebinding'

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def write(path, result):
    with path.open('x', encoding='utf-8') as f:
        json.dump(result, f, ensure_ascii=False, indent=2)
        f.write('\n')

def main():
    manifest_name = 'release_candidate/RELEASE_CANDIDATE_MANIFEST.json'
    archived = J/'historical_evidence/H'/manifest_name
    assert digest(archived) == digest(H/manifest_name)
    manifest = json.loads(archived.read_text())
    assert len(manifest['members']) == 76
    for name, expected in manifest['members'].items():
        assert digest(H/name) == expected, name
    evidence = {}
    for name, budget in [('zero_budget_build/native_zero.so', 0), ('one_shot_build/native_one.so', 1)]:
        binary = H/name
        text = subprocess.check_output(['objdump', '-dC', str(binary)], text=True)
        calls = [s.strip() for s in text.splitlines() if re.search(r'\bcallq?\s+[\da-f]+\s+<mj_step@plt>',s)]
        imports = subprocess.check_output(['nm','-Du',str(binary)],text=True)
        assert len(calls) == budget and bool(re.search(r'\bU mj_step$',imports,re.M)) == bool(budget)
        evidence[name] = dict(sha256=digest(binary), direct_step_calls=calls, old_only=True)
    copied = ['release_candidate/native/edge_lock.hpp','release_candidate/native/release.hpp',
              'release_candidate/native/receipt.cpp','release_candidate/native/channel.cpp',
              'release_candidate/native/native.cpp','parent_child_handshake/supervisor.py',
              'release_candidate/native/build.py','fault_injection/handshake/qualified_cases.json']
    for name in copied:
        dest = OUT/'archived_sources'/name
        dest.parent.mkdir(parents=True, exist_ok=True)
        with dest.open('xb') as f:
            f.write((H/name).read_bytes())
    cases = json.loads((H/copied[-1]).read_text())
    status = json.loads((J/'historical_evidence/I/off_guest_witness/deployment_status.json').read_text())
    write(OUT/'historical_software.json', {
        'parent_manifest_sha256':digest(archived),'verified_old_release_files':len(manifest['members']),
        'historical_ELFs':evidence,'copies':{name:digest(H/name) for name in copied},
        'historical_handshake_rows':len(cases['rows']),
        'historical_cases_meeting_target':sum(bool(x['pass_at_target']) for x in cases['rows']),
        'historical_authority':status['authority_status'],'historical_witness':status['off_guest_witness_status'],
        'new_worker_executed':False,'new_elf_files':[], 'new_native_abi_validated':False,
        'scope':'06K static readback of 06H bytes. Neither parent binary is loaded.'})

if __name__=='__main__':main()
