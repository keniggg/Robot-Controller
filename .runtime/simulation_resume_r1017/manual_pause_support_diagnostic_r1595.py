"""One explicitly invoked manual pause for the current isolated batch.

Default describe is read-only. Only 'pause' latches the operator pause and
controls precisely registered same-invocation simulation units. No experiments,
services, timers, Windows commands or hardware operations are started here.
"""
import argparse
from datetime import datetime,timezone
import fcntl
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import time
import uuid

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(W));sys.path.insert(0,str(W/'tools'))
from simulation_validation.evidence import reference,checked_path,write_new
from simulation_validation.gpu_wire import atom
from simulation_validation.gpu_session_service import BROKER,DISPATCH
from experiment_storage import select
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
MASTER=C/'support_diagnostic_full_plan_r1595/criteria.json';REGISTRY=MASTER.parent/'owned_registry.json'
SOURCE=C/'source_manifest_r1592.json';CONTROL=C/'checkpoint/PAUSED.json'
SOURCE_SHA='7419fbf38de0879b422c1f6624590b75e280691908356b497d7c211db969b77b'
MASTER_SHA='6fca6c852be9f3895d92ab4faabc95dfda38b586b90e3d27a44162b70a8f2097'
DISPLAY='simulation-resident-display-r1017.service'
STOP=W/'.runtime/simulation_resume_r1017/render_stop_owned_r1092.py'
STOP_SHA='779ffea341645ac1eeeedbae0878f62b11a9d212e69b2ef1180b461286d74e94'
SSD_UUID='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
LIVE=('active','activating','deactivating')


def need(value,reason):
    if not value:raise ValueError(reason)


def confined(path):
    path=Path(path).absolute()
    need(path.resolve()==path and C in path.parents,'canonical campaign child required')
    return path


def document(path):
    path=confined(path);before=path.stat();need(path.is_file() and before.st_size<=8*1024**2,'bounded JSON metadata required')
    raw=path.read_bytes();after=path.stat()
    need((before.st_dev,before.st_ino,before.st_size,before.st_mtime_ns)==
         (after.st_dev,after.st_ino,after.st_size,after.st_mtime_ns),'metadata changed while reading')
    return json.loads(raw),dict(path=str(path),sha256=hashlib.sha256(raw).hexdigest()),raw


def inactive(info):
    return ((info.get('ActiveState') in ('inactive','failed') or info.get('LoadState')=='not-found')
        and str(info.get('MainPID','0'))=='0')


def query(unit,timeout=2.):
    need(isinstance(unit,str) and re.fullmatch(r'simulation-[a-z0-9-]+\.service',unit),'explicit simulation unit required')
    props=('Id','LoadState','ActiveState','SubState','MainPID','ExecStart','InvocationID','ControlGroup','Result')
    r=subprocess.run(['systemctl','--user','show',unit,*['--property='+p for p in props]],
        capture_output=True,text=True,timeout=timeout)
    info=dict(line.split('=',1) for line in r.stdout.splitlines() if '=' in line)
    need(info.get('Id')==unit or info.get('LoadState')=='not-found','unit metadata unavailable')
    return info


def argv_of(info):
    parts=re.findall(r'argv\[\]=(.*?)(?:\s+;|$)',info.get('ExecStart',''))
    need(len(parts)==1,'one reviewable ExecStart required')
    return shlex.split(parts[0])


def flag(argv,key,value):
    return argv.count(key)==1 and argv.index(key)+1<len(argv) and argv[argv.index(key)+1]==str(value)


def identity(info,expected):
    need(re.fullmatch(r'[0-9a-f]{32}',info.get('InvocationID','')),'active invocation identity required')
    pid=int(info.get('MainPID','0'));need(pid>1 and pid!=os.getpid(),'valid owned main PID required')
    proc=Path('/proc')/str(pid);before=proc.joinpath('stat').read_text().rsplit(')',1)[1].split()[19]
    raw=proc.joinpath('cmdline').read_bytes();argv=[x.decode() for x in raw.split(b'\0') if x]
    need(proc.stat().st_uid==os.getuid() and argv==expected,'owned main PID UID/argv mismatch')
    need(proc.joinpath('stat').read_text().rsplit(')',1)[1].split()[19]==before,'owned PID start ticks changed')
    need(os.readlink(proc/'exe')==str(Path('/usr/bin/python3').resolve(strict=True)),'owned Python executable differs')
    return dict(pid=pid,start_ticks=before,uid=os.getuid(),argv=argv,argv_sha256=hashlib.sha256(raw).hexdigest(),
        invocation_id=info['InvocationID'],control_group=info.get('ControlGroup'))


def pin_task(row,info,source_ref):
    unit=row['unit'];output=confined(row['output']);physics=confined(row['physics_output'])
    need(re.fullmatch(r'simulation-support-diagnostic-full-r1599\.service',unit),'declared full-task unit required')
    need(physics==output/'physics' and row.get('source_manifest')==source_ref,'exact source/physics output required')
    argv=argv_of(info);module='simulation_validation.a_physics_run'
    prefixes=([ '/usr/bin/python3','-B','-m',module,'run'],['/usr/bin/python3','-B','-s','-m',module,'run'])
    need(any(argv[:len(p)]==p for p in prefixes) and flag(argv,'--output',output)
         and flag(argv,'--source-manifest',SOURCE),'task module/output/source ownership differs')
    need(info.get('ControlGroup','').endswith('/'+unit),'exact owned task cgroup required')
    return identity(info,argv)


def same_task(row,pin,timeout=2.):
    info=query(row['unit'],timeout)
    if inactive(info):return info,False
    need(info.get('InvocationID')==pin['invocation_id'] and argv_of(info)==pin['argv']
         and info.get('ControlGroup')==pin['control_group'],'registered task invocation changed')
    # An exited parent with the same still-deactivating invocation may retain
    # only its known children. Never accept a replacement positive main PID.
    if int(info.get('MainPID','0'))>0:
        need(identity(info,pin['argv'])==pin,'registered main PID identity changed')
    else:need(info.get('ActiveState')=='deactivating','unexpected main-PID-less active unit')
    return info,True


def bound_registry(master,master_ref):
    registry,ref,_=document(REGISTRY);need(registry.get('batch_plan')==master_ref,'registry belongs to another batch')
    cases={r['case_id']:r for r in master['cases']}
    for role in ('owned_tasks','owned_renders','owned_cuda','owned_observers'):
        rows=registry.get(role);need(isinstance(rows,list) and len(rows)<=1,'bounded declared ownership rows required')
        need(len({r['case_id'] for r in rows})==len(rows),'duplicate owned case')
        for row in rows:
            need(row['case_id'] in cases,'unknown owned case');case=cases[row['case_id']]
            if role=='owned_tasks':
                need(row['unit']==case['task_unit'] and row['output']==str(Path(case['link_root'])/'experiments'/case['task_name'])
                     and row['physics_output']==str(Path(row['output'])/'physics')
                     and row['source_manifest']==master['source_manifest'],'declared task ownership differs')
            elif role=='owned_renders':
                need(row['unit']==case['render_unit'] and row['session']==str(Path(case['render_root'])/'session.json')
                     and row['output']==str(Path(case['render_root'])/'broker'),'declared render ownership differs')
            elif role=='owned_cuda':need(row['session']==str(Path(case['link_root'])/'session.json'),'declared CUDA ownership differs')
            else:need(row['unit']==case['load_unit']=='simulation-support-diagnostic-load-r1601.service'
                and row['output']==case['load_output']==str(C/'performance_r1601')
                and row['helper']==master['load_helper'],'declared resource observer ownership differs')
    return registry,ref


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('operation',choices=('describe','pause'),nargs='?',default='describe')
    p.add_argument('--output',type=Path,default=C/'pause_r1595');args=p.parse_args()
    if args.operation=='describe':
        print(json.dumps(dict(operation='describe',execution_started=False,output=str(args.output),master=str(MASTER),
            registry=str(REGISTRY),pause_control=str(CONTROL),total_stop_wait_budget_sec=60,
            physical_graceful_limit_sec=55,resident_display_retained=True,automatic_resume=False),indent=2));return 0
    need(os.environ.get('INTEGRATED_SANDBOX')!='1','manual pause is host-only')
    out=confined(args.output);need(out.parent==C and re.fullmatch(r'pause_r[0-9]+[a-z]?',out.name),'new direct pause output required')
    need(not out.exists(),'single-use output exists; preserve it and choose a fresh pause output')
    storage=select('ssd');binding=storage.validate(C)
    need(binding.get('filesystem_uuid')==SSD_UUID and binding.get('filesystem_type')=='ext4','verified SSD identity required')
    master,master_ref,_=document(MASTER);source_ref=reference(SOURCE)
    old,old_ref,old_raw=document(CONTROL);out.mkdir();(out/'previous_control.json').write_bytes(old_raw)
    request_ref=write_new(out/'request.json',dict(schema=1,user_request='先暂停',explicit_pause=True,
        at_utc=datetime.now(timezone.utc).isoformat(),batch_plan=master_ref,source_manifest=source_ref,
        previous_control=reference(out/'previous_control.json'),storage_binding=binding,automatic_resume=False))
    # Latch before ownership enumeration, process waits, snapshots or controls.
    latched=dict(old,user_paused=True,automatic_resume=False,new_user_deadline=None,timed_pause_request=None,
        reason='explicit user manual pause',paused_utc=datetime.now(timezone.utc).isoformat(),manual_pause_request=request_ref)
    atom(CONTROL,latched)
    began=time.monotonic();deadline=began+60.;normal_end=began+55.
    result=dict(schema=1,request=request_ref,batch_plan=master_ref,source_manifest=source_ref,
        at_utc=datetime.now(timezone.utc).isoformat(),user_paused=True,automatic_resume=False,
        simulation_phase_success=None,full_task_success=None,hardware_connected=False,lift_tested=False,
        real_time_performance_accepted=False,original_results_never_promoted_to_success=True,
        total_stop_wait_budget_sec=60,physical_graceful_limit_sec=55,storage_binding=binding,
        task_actions=[],render_actions=[],cuda_actions=[],errors=[],refs={},snapshots=[],unknown_processes_controlled=False)
    def left():return deadline-time.monotonic()
    def limit(cap=2.):
        value=left();need(value>.01,'shared manual-pause stop budget exhausted');return min(cap,value)
    def guard():
        current,_,_=document(CONTROL)
        need(current.get('user_paused') is True and current.get('manual_pause_request')==request_ref,
             'later resume superseded this manual pause')
        storage.validate(C,expected=binding)
    def snap(label,path):
        path=Path(path)
        if not path.exists():return
        try:
            value,ref,raw=document(path);dest=out/('snapshot__'+label+'.json')
            with dest.open('xb') as stream:stream.write(raw)
            snap_ref=reference(dest);need(snap_ref['sha256']==ref['sha256'],'pause snapshot differs')
            result['refs'][label]=snap_ref;result['snapshots'].append(dict(original=ref,snapshot=snap_ref))
            return value
        except Exception as exc:result['errors'].append(dict(stage='snapshot',label=label,error=repr(exc)))
    active=[];registry=None
    try:
        with (out/'owner.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            # A bad or superseded owner binding cannot unlatch the user pause.
            need(source_ref['sha256']==SOURCE_SHA and master_ref['sha256']==MASTER_SHA
                 and master.get('source_manifest')==source_ref and master.get('schema')==1
                 and [r['case_id'] for r in master.get('cases',[])]==['A'],
                 'current frozen batch/source required')
            need(old.get('resume')==master.get('user_resume'),'registered batch belongs to another resume')
            guard();registry,registry_ref=bound_registry(master,master_ref)
            result['registry_reference']=registry_ref;result['registry_snapshot']=registry
            for row in registry['owned_tasks']:
                action=dict(unit=row['unit'],output=row['output'],physics_output=row['physics_output']);result['task_actions'].append(action)
                try:
                    guard();info=query(row['unit'],limit());action['before']=info
                    if inactive(info):action['already_stopped']=True;continue
                    pin=pin_task(row,info,source_ref);action['ownership']=pin;active.append((row,pin,action))
                    latest=Path(row['physics_output'])/'latest.json'
                    if latest.exists():
                        live,live_ref,_=document(latest);need(re.fullmatch(r'mujoco-[0-9a-f]{32}',live.get('run_id','')),'actual live run ID required')
                        command,_,_=document(Path(row['physics_output'])/'command.json')
                        need(flag(command['command'],'--run-id',live['run_id']),'actual physical run identity differs')
                        action['last_observation']=live_ref
                        if live.get('mode')=='live_mj_step':
                            stop=Path(row['physics_output'])/'display_stop.json';guard();same_task(row,pin,limit())
                            if not stop.exists():write_new(stop,dict(run_id=live['run_id'],reason='explicit_user_manual_pause',request=request_ref))
                            existing,_,_=document(stop);need(existing.get('run_id')==live['run_id'],'existing stop file belongs to another run')
                            action['graceful_stop_file']=reference(stop)
                        else:need(live.get('phase')=='finished','unexpected physical publication phase')
                    else:
                        guard();_,still=same_task(row,pin,limit())
                        if still:
                            cmd=['systemctl','--user','kill','--kill-who=main','--signal=SIGINT',row['unit']]
                            r=subprocess.run(cmd,capture_output=True,text=True,timeout=limit(3.))
                            action['startup_no_latest_sigint']=dict(command=cmd,returncode=r.returncode)
                except Exception as exc:action['error']=repr(exc)
            remaining=active
            while remaining and time.monotonic()<normal_end and left()>.05:
                pending=[]
                for row,pin,action in remaining:
                    try:
                        guard();info,still=same_task(row,pin,limit());action['after_graceful_wait']=info
                        if still:pending.append((row,pin,action))
                    except Exception as exc:action['wait_error']=repr(exc)
                remaining=pending
                if remaining:time.sleep(min(.2,max(0.,normal_end-time.monotonic()),max(0.,left())))
            for row,pin,action in remaining:
                try:
                    guard();_,still=same_task(row,pin,limit())
                    if not still:continue
                    cmd=['systemctl','--user','kill','--kill-who=main','--signal=SIGINT',row['unit']]
                    r=subprocess.run(cmd,capture_output=True,text=True,timeout=limit(2.));action['fallback_sigint']=dict(command=cmd,returncode=r.returncode)
                    guard();_,still=same_task(row,pin,limit())
                    if still:
                        cmd=['systemctl','--user','--no-block','stop',row['unit']]
                        r=subprocess.run(cmd,capture_output=True,text=True,timeout=limit(2.));action['fallback_unit_stop']=dict(command=cmd,returncode=r.returncode)
                    action['forced_stop_is_not_success']=True
                except Exception as exc:action['fallback_error']=repr(exc)
            task_after={}
            for row in registry['owned_tasks']:
                try:task_after[row['unit']]=query(row['unit'],limit())
                except Exception as exc:task_after[row['unit']]=dict(query_error=repr(exc))
            result['tasks_after_controls']=task_after
            tasks_stopped=all(inactive(x) for x in task_after.values());result['all_owned_tasks_stopped']=tasks_stopped
            if tasks_stopped:
                render_helper=None
                for row in registry['owned_renders']:
                    action=dict(unit=row['unit'],session=row['session'],output=row['output']);result['render_actions'].append(action)
                    try:
                        guard();info=query(row['unit'],limit());action['before']=info
                        if inactive(info):action['already_stopped']=True;continue
                        need(reference(STOP)['sha256']==STOP_SHA,'frozen owned-render stop helper differs')
                        if render_helper is None:
                            spec=importlib.util.spec_from_file_location('manual_bound_render_stop',STOP)
                            render_helper=importlib.util.module_from_spec(spec);spec.loader.exec_module(render_helper)
                        action['owned_stop']=render_helper.stop_render_owned(row['unit'],confined(row['session']),confined(row['output']),timeout_sec=limit(8.))
                    except Exception as exc:action['error']=repr(exc)
                seen=set()
                for row in registry['owned_cuda']:
                    session=confined(row['session'])
                    for unit,module in ((DISPATCH,'simulation_validation.gpu_registration_dispatch'),(BROKER,'simulation_validation.gpu_broker')):
                        action=dict(unit=unit,session=str(session));result['cuda_actions'].append(action)
                        try:
                            guard();info=query(unit,limit());action['before']=info
                            if inactive(info):action['already_stopped']=True;continue
                            argv=argv_of(info)
                            if not (flag(argv,'--session',session) and '-m' in argv and argv[argv.index('-m')+1]==module):
                                action['not_current_registered_session']=True;continue
                            need(unit not in seen,'duplicate live CUDA stop');seen.add(unit)
                            pin=identity(info,argv);action['ownership']=pin
                            again=query(unit,limit());need(again.get('InvocationID')==pin['invocation_id'] and identity(again,argv)==pin,'CUDA invocation changed before stop')
                            # Invoke the unchanged owner helper in a bounded host child.
                            # No arbitrary PID is signalled; it rechecks exact session argv.
                            code="import sys;from pathlib import Path;sys.path.insert(0,"+repr(str(W))+");from simulation_validation.gpu_session_service import stop_owned;stop_owned(sys.argv[1],Path(sys.argv[2]))"
                            cmd=['/usr/bin/python3','-B','-c',code,unit,str(session)]
                            r=subprocess.run(cmd,capture_output=True,text=True,timeout=limit(20.))
                            action['original_stop_owned']=dict(command=cmd,returncode=r.returncode,stderr=r.stderr[-1000:])
                        except Exception as exc:action['error']=repr(exc)
            else:result['errors'].append(dict(stage='data_cleanup',reason='owned task remains or could not be verified; data services left intact'))
    except Exception as exc:result['errors'].append(dict(stage='pause_controls',error=repr(exc)))
    # Save evidence regardless of a scoping/timeout failure. The pause remains
    # latched unless a later explicit resume has superseded it.
    if registry is not None:
        result['task_progress']=[]
        for row in registry['owned_tasks']:
            stem=row['case_id'];physics=Path(row['physics_output'])
            progress=dict(case_id=stem,unit=row['unit'],output=row['output'],
                worker_result=None,latest_observation=None,physical_steps=None,
                original_phase_result=None,closed_worker_record_present=False)
            for name in ('worker_results.json','stepping_finished.json','isolation_result.json','latest.json','round_00/results.json'):
                key=stem+'__'+name.replace('/','__').replace('.json','')
                value=snap(key,physics/name)
                if name=='worker_results.json' and value is not None:
                    progress['worker_result']=result['refs'].get(key)
                    progress['closed_worker_record_present']=True
                    count=value.get('physical_steps')
                    if type(count) is int and count>=0:progress['physical_steps']=count
                if name=='latest.json' and value is not None:
                    progress['latest_observation']=dict(reference=result['refs'].get(key),
                        **{k:value.get(k) for k in ('run_id','mode','phase','sequence','simulation_time_sec')})
                if name=='round_00/results.json' and value is not None:
                    progress['original_phase_result']=result['refs'].get(key)
            result['task_progress'].append(progress)
        # The read-only observer exits itself on the already-latched pause or
        # stopped owned task. Observe only its declared unit; never signal it.
        observer_end=time.monotonic()+min(3.,max(0.,left()-.2))
        for observer in registry.get('owned_observers',[]):
            while time.monotonic()<observer_end:
                if inactive(query(observer['unit'],limit())):break
                time.sleep(min(.1,max(0.,observer_end-time.monotonic())))
        result['owned_units_after']={}
        for unit in sorted({r['unit'] for r in registry['owned_tasks']+registry['owned_renders']+registry.get('owned_observers',[])}|{BROKER,DISPATCH}):
            try:result['owned_units_after'][unit]=query(unit,limit())
            except Exception as exc:result['owned_units_after'][unit]=dict(query_error=repr(exc))
        result['all_owned_task_and_data_units_stopped']=all(inactive(x) for x in result['owned_units_after'].values())
    for label,path in [('source_manifest',SOURCE),('batch_plan',MASTER),('checked_candidate',C/'production_candidate_checks_r1383/results.json'),
            ('resume_progress',C/'resume_r1513/authorization.json')]:snap(label,path)
    pointer=Path('/tmp/simulation_current_checkpoint_path')
    if pointer.exists():
        try:snap('prior_current_checkpoint',confined(pointer.read_text().strip())/'PROGRESS.json')
        except Exception as exc:result['errors'].append(dict(stage='prior_pointer',error=repr(exc)))
    try:result['display_retained_observation']=query(DISPLAY,limit())
    except Exception as exc:result['display_retained_observation']=dict(query_error=repr(exc))
    current,_,_=document(CONTROL);still_current=current.get('user_paused') is True and current.get('manual_pause_request')==request_ref
    result.update(pause_lock_retained=still_current,status='paused' if still_current else 'superseded_by_later_resume',
        control_operation_wall_sec=time.monotonic()-began,display_and_windows_not_controlled=True,
        full_review_executed=False,missing_worker_counts_not_fabricated=True)
    write_new(out/'PROGRESS.json',result)
    (out/'PROGRESS.md').write_text('手动暂停：'+result['status']+'。\n\n暂停锁：'+str(still_current)+'；本轮登记任务与数据服务全部停止：'+str(result.get('all_owned_task_and_data_units_stopped',False))+'。\n\n原worker/部分记录、候选441项检查与新loader检查与恢复索引按PROGRESS.json保存；未执行完整审计，未把中断、未知或缺失结果判为成功。常驻查看器及Windows监听器未控制，不自动恢复。\n',encoding='utf-8')
    storage.validate(out,expected=binding)
    if still_current:
        guard();temp=pointer.with_name(pointer.name+'.manual-pause-'+uuid.uuid4().hex)
        with temp.open('x') as stream:stream.write(str(out)+'\n')
        os.replace(temp,pointer)
    print(json.dumps(dict(output=str(out),status=result['status'],pause_lock_retained=still_current,
        all_owned_task_and_data_units_stopped=result.get('all_owned_task_and_data_units_stopped',False)),ensure_ascii=False))
    return 0 if still_current and result.get('all_owned_task_and_data_units_stopped') else 2


if __name__=='__main__':raise SystemExit(main())
