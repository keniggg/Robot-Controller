import hashlib
import json
from pathlib import Path
import subprocess

HERE=Path(__file__).resolve().parent
binary=HERE/'lock_probe'
cc=Path('/usr/bin/x86_64-linux-gnu-g++-9')
sha=lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
assert sha(cc)=='0c0b987719385f8e242819dfef6a3e97b4b2540ce4035dbc11565df2966bd69e'
flags=['-std=c++17','-O2','-Wall','-Wextra','-Werror']
subprocess.run([str(cc),*flags,str(HERE/'lock_probe.cpp'),'-o',str(binary)],check=True)
expected={'zero':[0,0,0,0,1],'invalid':[0,0,0,0,1],'stopped':[0,0,1,0,1],
          'twice':[1,1,1,1,1],'callback_failure':[1,0,1,0,2]}
observed={}
for scenario,want in expected.items():
    received=list(map(int,subprocess.check_output([str(binary),scenario],text=True).split()))
    observed[scenario]={'observed':received,'expected':want,'pass':received==want}
imports=subprocess.check_output(['nm','-Du',str(binary)],text=True)
assert 'mujoco' not in imports.lower() and 'mj_' not in imports
result={'headers':['software_entries','software_returns','latch','test_notifications','expected_exceptions'],
        'cases':observed,'scope':'06H process-local OneEdgeLock only; no production ABI or simulated plant',
        'compiler_sha256':sha(cc),'flags':flags,'test_elf_sha256':sha(binary),'mj_step_calls':0}
with (HERE/'receipt.json').open('x') as f: json.dump(result,f,indent=2)
assert all(x['pass'] for x in observed.values())
