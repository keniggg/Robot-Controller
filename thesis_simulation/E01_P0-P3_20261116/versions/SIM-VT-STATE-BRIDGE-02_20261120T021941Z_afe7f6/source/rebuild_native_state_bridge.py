"""Rebuild the isolated native readback tool under Linux using the staged Noetic flags.

The previous frozen native build supplied compiler flags/library locations only.
No command, IK, planning, or KDL source file is compiled by this tool.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys


def sha(p):
    with p.open('rb') as f:
        h=hashlib.sha256()
        for batch in iter(lambda:f.read(1024*1024),b''):
            h.update(batch)
    return h.hexdigest()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--stem',choices=('observed_state_bridge','observed_state_bridge_v2'),default='observed_state_bridge_v2')
    options=p.parse_args()
    source=Path(__file__).resolve().parent
    out=options.output.resolve()
    out.mkdir(parents=True,exist_ok=False)
    code=source/(options.stem+'.cpp')
    shutil.copyfile(code,out/code.name)
    cmd_file=source/(options.stem+'_build_command.json')
    cmd=json.loads(cmd_file.read_bytes())
    if cmd[:3]!=['g++','-std=c++14','-O2'] or [x for x in cmd if x.endswith('.cpp')]!=[code.name]:
        raise ValueError('Unexpected recipe or extra C++ translation unit')
    record={'source_sha256':sha(code),'recipe_sha256':sha(cmd_file),'compiler_version':subprocess.check_output(
        ['g++','--version'],text=True).splitlines()[0],'command':cmd,
        'other_cpp_translation_units':0,'archive_only':True}
    with (out/'build_stdout.log').open('xb') as log:
        proc=subprocess.run(cmd,cwd=out,stdout=log,stderr=subprocess.STDOUT,timeout=120)
    record['returncode']=proc.returncode
    if proc.returncode==0:
        record['binary_sha256']=sha(out/options.stem)
    (out/'build_receipt.json').write_text(json.dumps(record,indent=2)+'\n',encoding='utf-8')
    return proc.returncode


if __name__=='__main__':
    sys.exit(main())
