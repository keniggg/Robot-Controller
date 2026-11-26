import json
import os
import platform
import shutil
import subprocess
import sys
from pathlib import Path
from common import *

def system_identity():
    cpu_lines=Path('/proc/cpuinfo').read_text().split('\n\n')[0].splitlines()
    fields={line.partition(':')[0].strip():line.partition(':')[2].strip() for line in cpu_lines}
    return {k:fields.get(k) for k in ['vendor_id','cpu family','model','model name','stepping','microcode','flags']}

def identities(e):
    for name,r in e['toolchain'].items():yield 'compiler' if name=='cc' else 'toolchain:'+name,r
    for r in e['header_pins']:yield 'mujoco_header',r
    for r in e['libs']:yield 'runtime:'+r['guest_path'],r
    for name,r in e['workers'].items():yield 'worker:'+name,r
def inspect(e):
    for role,r in identities(e):check_tool_file(r,role)
    require(platform.machine()==e['architecture'] and platform.release()==e['kernel'],'OS_ABI')
    require(system_identity()==e['cpu'],'CPU_ID')
    cc=e['toolchain']['cc']['path']
    def query(*args):return subprocess.check_output([cc,*args],text=True,env={'LC_ALL':'C','PATH':'/usr/bin:/bin'}).strip()
    require(query('--version').splitlines()[0]==e['compiler'] and query('-dumpmachine')==e['compiler_target'],'COMPILER_TARGET')
    require(str(Path(query('-print-prog-name=cc1')).resolve())==e['toolchain']['cc1']['realpath'],'CC1')
    require(all(shutil.which(n) and Path(shutil.which(n)).resolve()==Path(e['toolchain'][n]['realpath']) for n in ('ld','as','bwrap')),'TOOLS_RESOLVED')
    return sum(1 for _ in identities(e))
def create():
    raw=read_parent('build_isolation/environment_identity.json');e=raw['identity']
    require(digest(canonical(e))==raw['environment_sha256'],'PARENT_TOOLCHAIN_ID')
    count=inspect(e)
    host={}
    for n in ['gdb','objdump','readelf','nm','python3']:
        p=Path(shutil.which(n)).resolve();host[n]={'path':str(p),'sha256':digest(p.read_bytes()),'bytes':p.stat().st_size}
    structural=read_parent('model_structure/expected_from_source.json')
    pins={'previous_environment_identity_sha256':raw['environment_sha256'],'architecture':e['architecture'],'kernel':e['kernel'],'cpu':e['cpu'],
          'toolchain':e['toolchain'],'compiler_version':e['compiler'],'target_ABI':e['compiler_target'],
          'compiler_flags':e['compiler_flags'],'previous_worker_compiler_invocations':e['invocation'],
          'linked_runtime_objects':e['libs'],'frozen_323_headers':e['header_pins'],'worker_objects':e['workers'],
          'audit_tools_this_host':host,'model_defaults_lexical':structural['solver_defaults'],'model_option_lexical':structural['option'],
          'vDSO':'kernel-provided; not a regular filesystem dependency. Identified by kernel and runtime object roster.'}
    return {'domain':'06K-PREBUILD-02/tools/v1','status':'PASS_PINNED_NO_MODEL_TOOLCHAIN','checked_file_records':count,
            'identity_sha256':digest(canonical(pins)),'identity':pins,'real_model_runtime':None,
            'floating_environment':'See current no-model probe in ISOLATION_FINAL_CHECK.json; actual prospective build process has never run.'}
if __name__=='__main__':save(R/'BUILD_TOOLCHAIN_IDENTITY.json',create())
