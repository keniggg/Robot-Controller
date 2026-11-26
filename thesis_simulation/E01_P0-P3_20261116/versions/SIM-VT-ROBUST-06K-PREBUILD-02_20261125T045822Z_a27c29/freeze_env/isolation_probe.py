"""Run exactly the pinned 06K no-model binary with its own original namespace policy.
No compilation, model read, GDB attach, sensor or compiled-worker invocation."""
import fcntl
import json
import os
import subprocess
from contextlib import ExitStack
from pathlib import Path
from common import *

def memfd(raw,mode):
    fd=os.memfd_create('06k-prebuild-input',os.MFD_ALLOW_SEALING|os.MFD_CLOEXEC)
    try:
        with os.fdopen(os.dup(fd),'wb') as f:f.write(raw)
        os.fchmod(fd,mode)
        mask=fcntl.F_SEAL_SEAL|fcntl.F_SEAL_GROW|fcntl.F_SEAL_SHRINK|fcntl.F_SEAL_WRITE
        fcntl.fcntl(fd,fcntl.F_ADD_SEALS,mask)
        require(fcntl.fcntl(fd,fcntl.F_GET_SEALS)&mask==mask,'MEMFD_NOT_SEALED')
        os.lseek(fd,0,os.SEEK_SET)
        return fd
    except BaseException:
        os.close(fd);raise

def main():
    ledger=read_parent('tests/isolation/attempt_03/smoke_receipt.json')
    e=read_parent('build_isolation/environment_identity.json')['identity']
    tool=e['toolchain']['bwrap'];check_tool_file(tool,'bwrap')
    smoke=e['workers']['smoke']
    check_tool_file(smoke,'no-model-worker')
    expected='eb09f548d02ac678e3947d703d75959e005c63e7320265b1b33555151b9cf037'
    require(smoke['sha256']==expected,'SMOKE_SUBSTITUTION')
    symbols=subprocess.check_output(['strings','-a',smoke['path']],text=True).splitlines()
    deny={'mj_loadXML','mj_parseXML','mj_compile','mj_loadModel','mj_saveModel','mj_makeData','mj_step','mj_step1','mj_step2'}
    require(not deny.intersection(symbols) and 'mj_version' in symbols,'MODEL_API_IN_SMOKE')
    t=D/'probe';t.mkdir()
    out=t/'private_output';out.mkdir(mode=0o700)
    args=[tool['path'],'--unshare-all','--die-with-parent','--new-session','--cap-drop','ALL']
    for gd in ['/lib','/lib/x86_64-linux-gnu','/lib64','/sdk','/app','/inputs','/inputs/assets']:
        args+=['--dir',gd]
    args+=['--bind',str(out),'/output']
    with ExitStack() as stack:
        fds=[];mounts=[];staged=[]
        for row in ledger['files_bound']:
            guest=row['guest_path']
            path=D/guest.lstrip('/') if guest.startswith('/inputs/') else Path(row['host_path'])
            raw=frozen(path,row['sha256'],row['bytes'],'bind:'+guest)
            if guest in ('/app/no_model_smoke','/lib64/ld-linux-x86-64.so.2'):
                p=t/(row['sha256']+'.elf')
                copy_once(p,raw);p.chmod(0o555);staged.append((p,row['sha256']))
                args+=['--ro-bind',str(p),guest]
                method='exclusive verified file, read-only bind'
            else:
                fd=memfd(raw,0o444 if guest.startswith('/inputs/') else 0o555)
                stack.callback(os.close,fd);fds.append(fd);args+=['--ro-bind-data',str(fd),guest]
                method='sealed memfd, read-only data bind'
            mounts.append({'guest':guest,'sha256':row['sha256'],'method':method})
        args+=['--remount-ro','/','--chdir','/','--','/app/no_model_smoke']
        cp=subprocess.run(args,cwd=t,env={'LC_ALL':'C'},stdin=subprocess.DEVNULL,pass_fds=fds,capture_output=True,text=True,timeout=40)
    save(t/'raw_result.json',{'returncode':cp.returncode,'argv':args,'bound_input':mounts,
            'parent_pid':os.getpid(),'stdout':cp.stdout,'stderr':cp.stderr,'parent_environment_forwarded':False})
    for p,h in staged:frozen(p,h)
    require(cp.returncode==0,'ISOLATION_SMOKE_EXIT')
    event=json.loads(cp.stdout)
    require(all(event[k]==1 for k in ['input_ro','host_file_hidden','device_tree_hidden','socket_inet_denied','socket_unix_denied','fork_denied','ros_master_absent','isolated_output','fe_tonearest']),'ISOLATION_POLICY')
    require(event['extra_fds']==0 and event['ftz']==event['daz']==0 and event['sizeof_mjtNum']==event['sizeof_double']==8 and event['double_mantissa']==53,'FD_OR_FP')
    require(event['runtime_elf_mask']==255 and event['version']==323,'SDK_OR_MAPPING')
    require((out/'isolated-probe.txt').read_bytes()==b'06K-no-model\n','ISOLATED_OUTPUT')
    fields={'domain':'06K-PREBUILD-02/no-model-isolation/v1','status':'PASS_NO_MODEL_ENVIRONMENT_ONLY','current_probe':event,
        'scope':'Original no-model code and pinned runtime DSO; no genuine model-compile process was started.',
        'parent_pid_host':os.getpid(),'child_pid_private_namespace':event['pid'],'pid_semantics':'separate namespaces; host and child PID values do not share a numerical domain',
        'raw_receipt':str((t/'raw_result.json').relative_to(R)),'raw_receipt_sha256':digest((t/'raw_result.json').read_bytes()),
        'write_mount':'/output only; parent-owned exclusive directory','no_network':True,'ros_environment':'clean LC_ALL only',
        'hardware':'no host /dev tree or other host directory in namespace; inherited descriptor count above stderr zero',
        'actuator_dispatch':'no execution ABI/queue, devices, sockets or inherited control fd',
        'budget_ledger':'No positive budget ledger mounted or inherited in this probe. Dedicated fixture ledger/crash handling checked independently by counter_link; integration with a real signed compile remains unmeasured.',
        'real_build_worker':None,'real_integrations':0,'xml_model_loads':0,'new_mjb':0,'physical_trials':0,'sdk_version_queries':1}
    save(R/'ISOLATION_FINAL_CHECK.json',fields)
if __name__=='__main__':main()
