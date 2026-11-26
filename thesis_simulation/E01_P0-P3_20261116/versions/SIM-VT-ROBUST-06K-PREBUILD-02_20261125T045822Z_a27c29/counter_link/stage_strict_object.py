"""Prepare and read back a relocatable object only, never link or execute it."""
import hashlib, json, re, subprocess, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
PARENT = HERE.parent.parent / 'SIM-VT-ROBUST-06K_20261125T033326Z_ba3d6e'
OUT = HERE / 'strict_worker'
NAME = 'k06_verified_parent_build_grant_and_live_counter'
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def run(*args):
    return subprocess.run(args, text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=True).stdout

def main():
    original = PARENT / 'build_isolation/build_only_worker.c'
    obj = original.with_name('prospective_worker.o')
    assert sha(original) == '6f76d2793104372bda7c193b30adec26ed5461416bf42191c6a525a65e89ae29'
    assert sha(obj) == '7156efed72eff08ba804f0ac673cec5c007984b15416549341ab89502eda0318'
    historical = json.loads((PARENT / 'tests/isolation/attempt_03/compiler_1.json').read_text())
    cmd = historical['command']
    assert '-c' in cmd and cmd[-3:] == [str(original), '-o', str(obj)] and cmd[0] == '/usr/bin/gcc'
    old = original.read_text()
    expr = '||!' + NAME + '()'
    assert old.count(expr) == 1
    new = old.replace(expr, '||' + NAME + '()!=1')
    OUT.mkdir(exist_ok=False)
    src = OUT / original.name
    output = OUT / 'strict_prospective_worker.o'
    src.write_text(new)
    header = original.with_name('environment_guard.h')
    hcopy = OUT / header.name
    hcopy.write_bytes(header.read_bytes())
    command = [*cmd[:-3], str(src), '-o', str(output)]
    run(*command)
    hdr = run('readelf', '-hW', str(output))
    assert re.search(r'Type:\s+REL\s', hdr)
    undefined = run('nm', '-u', str(output))
    assert NAME in undefined
    asm = run('objdump', '-drw', str(output))
    lines = asm.splitlines()
    ix = next(i for i,s in enumerate(lines) if 'PLT32' in s and NAME in s)
    check = '\n'.join(lines[ix:ix+4])
    assert re.search(r'cmp\s+\$0x1,%eax', check) and re.search(r'jne\s', check)
    result = dict(scope='ET_REL compile-only; never linked, loaded or executed',
        old_c=sha(original),old_o=sha(obj),source=sha(src),object=sha(output),headers_sha256=sha(hcopy),
        tool_path=str(Path(cmd[0]).resolve()),tool_sha256=sha(Path(cmd[0])),argv=command,
        file_header=hdr,undefined=undefined,strict_branch=check,
        unresolved_grant=True,generic_negative_errors_allowed=False,positive_executable_produced=False)
    (OUT / 'readback.json').write_text(json.dumps(result, indent=2)+'\n')

if __name__=='__main__':
    main()
