"""One explicit timed pause; only exact registered campaign-owned units.

This helper never installs timers, starts experiments, controls Windows or
hardware, or signals unregistered processes. --inspect-only is read-only.
"""
import argparse
from datetime import datetime, timezone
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

W = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(W))
from simulation_validation.evidence import reference, write_new
from simulation_validation.gpu_wire import atom
from simulation_validation.gpu_session_service import BROKER, DISPATCH, stop_owned
from simulation_validation.isolation import _storage

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
         'simulation_supplement_completion_20261109T041430Z')
ROOT = C/'deadline_r1418'
UUID = '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
DEADLINE = datetime(2026,11,13,20,42,49,tzinfo=timezone.utc).timestamp()
DISPLAY = 'simulation-resident-display-r1017.service'
STOP = W/'.runtime/simulation_resume_r1017/render_stop_owned_r1092.py'
STOP_SHA = '779ffea341645ac1eeeedbae0878f62b11a9d212e69b2ef1180b461286d74e94'
LIVE = ('active','activating','deactivating')


def need(value, message):
    if not value: raise ValueError(message)


def under(path):
    path = Path(path).absolute()
    need(path.resolve() == path and C in path.parents, 'canonical campaign child path required')
    return path


def read_json(path):
    path = under(path); before = path.stat()
    need(path.is_file() and before.st_size <= 8*1024**2, 'bounded JSON metadata required')
    raw = path.read_bytes(); after = path.stat()
    need((before.st_dev,before.st_ino,before.st_size,before.st_mtime_ns)==
         (after.st_dev,after.st_ino,after.st_size,after.st_mtime_ns), 'metadata changed while reading')
    return json.loads(raw),dict(path=str(path),sha256=hashlib.sha256(raw).hexdigest()),raw


def epoch(value):
    if type(value) in (int,float): return float(value)
    if isinstance(value,str):
        parsed = datetime.fromisoformat(value.replace('Z','+00:00'))
        need(parsed.tzinfo is not None, 'deadline timezone required')
        return parsed.timestamp()
    raise ValueError('explicit deadline required')


def query(unit, timeout=5.):
    need(isinstance(unit,str) and re.fullmatch(r'simulation-[a-z0-9-]+\.service',unit),
         'explicit simulation unit required')
    props = ('Id','LoadState','ActiveState','SubState','MainPID','ExecStart','InvocationID','ControlGroup','Result')
    result = subprocess.run(['systemctl','--user','show',unit,
        *['--property='+p for p in props]],capture_output=True,text=True,timeout=timeout)
    info = dict(line.split('=',1) for line in result.stdout.splitlines() if '=' in line)
    need(info.get('Id') == unit or info.get('LoadState') == 'not-found', 'unit metadata unavailable')
    return info


def inactive(info):
    return ((info.get('ActiveState') in ('inactive','failed') or info.get('LoadState')=='not-found')
            and str(info.get('MainPID','0')) == '0')


def argv_of(info):
    parts = re.findall(r'argv\[\]=(.*?)(?:\s+;|$)',info.get('ExecStart',''))
    need(len(parts)==1, 'one reviewable ExecStart required')
    return shlex.split(parts[0])


def flag(argv,key,value):
    return argv.count(key)==1 and argv.index(key)+1<len(argv) and argv[argv.index(key)+1]==str(value)


def process_identity(info, expected):
    need(info.get('InvocationID') and re.fullmatch(r'[0-9a-f]{32}',info['InvocationID']),
         'active invocation identity required')
    pid = int(info['MainPID']); need(pid>1 and pid!=os.getpid(),'valid owned main PID required')
    proc = Path('/proc')/str(pid)
    start = proc.joinpath('stat').read_text().rsplit(')',1)[1].split()[19]
    argv = [p.decode() for p in proc.joinpath('cmdline').read_bytes().split(b'\0') if p]
    need(proc.stat().st_uid==os.getuid() and argv==expected, 'main PID argv/uid differs')
    return dict(pid=pid,starttime=start,invocation=info['InvocationID'],argv=argv)


def physics_owner(row, info):
    unit = row['unit']; output = under(row['output']); physics = under(row['physics_output'])
    need(re.fullmatch(r'simulation-production-(?:full-chain-r1394|withheld-r1414)\.service',unit), 'registered full-task unit required')
    need(physics == output/'physics', 'exact physical output child required')
    argv = argv_of(info); module = 'simulation_validation.a_physics_run'
    prefixes = (['/usr/bin/python3','-B','-m',module,'run'],
                ['/usr/bin/python3','-B','-s','-m',module,'run'])
    need(any(argv[:len(p)]==p for p in prefixes) and flag(argv,'--output',output),
         'physical launcher module/output ownership differs')
    if row.get('source_manifest'):
        ref = row['source_manifest']; source = under(ref['path']) if isinstance(ref,dict) else under(ref)
        need(flag(argv,'--source-manifest',source), 'physical source argument differs')
        if isinstance(ref,dict): need(reference(source)==ref, 'physical source manifest bytes differ')
    return process_identity(info,argv)


def same_owner(row, pinned, timeout=5.):
    info = query(row['unit'],timeout=timeout)
    if inactive(info): return info,False
    need(physics_owner(row,info)==pinned, 'physical invocation/PID ownership changed')
    return info,True


def current_request(request_ref):
    value,_,_ = read_json(C/'checkpoint/PAUSED.json')
    try: matches = value.get('timed_pause_request')==request_ref and epoch(value.get('new_user_deadline'))==DEADLINE
    except (ValueError,TypeError): matches = False
    return matches,value


def registry(config):
    if config.get('registry_path'):
        value,ref,_ = read_json(config['registry_path'])
    else: value,ref = config,None
    result = {k:value.get(k,[]) for k in ('owned_tasks','owned_renders','owned_cuda')}
    need(all(isinstance(v,list) and len(v)<=64 for v in result.values()), 'bounded explicit registry required')
    for row in result['owned_tasks']:
        need(isinstance(row,dict) and all(k in row for k in ('unit','output','physics_output')), 'task registry fields missing')
        need(re.fullmatch(r'simulation-production-(?:full-chain-r1394|withheld-r1414)\.service',row['unit']), 'invalid task unit')
        need(under(row['physics_output'])==under(row['output'])/'physics', 'task output pair differs')
        if row.get('review_output'): under(row['review_output'])
    for row in result['owned_renders']:
        need(isinstance(row,dict) and re.fullmatch(r'simulation-render-data-r[0-9]+[a-z]?\.service',row.get('unit','')), 'invalid render unit')
        need(under(row['output'])==under(row['session']).parent/'broker','render session/output pair differs')
    for row in result['owned_cuda']:
        need(isinstance(row,dict) and 'session' in row,'CUDA session required'); under(row['session'])
    for key in ('owned_tasks','owned_renders'):
        units = [r['unit'] for r in result[key]]; need(len(units)==len(set(units)), 'duplicate registered units')
    return result,ref


def snapshots(out, config, reg, when):
    paths = []
    pointer = Path('/tmp/simulation_current_checkpoint_path')
    if pointer.is_file():
        target = under(pointer.read_text().strip()); target = target/'PROGRESS.json' if target.is_dir() else target
        if target.is_file(): paths.append(('checkpoint',target))
    for i,row in enumerate(reg['owned_tasks']):
        output,physics = under(row['output']),under(row['physics_output'])
        for name in ('worker_results.json','isolation_result.json','stepping_finished.json','progress.json'):
            paths.append(('task_%d_%s'%(i,name),physics/name))
        paths.append(('task_%d_outer_results.json'%i,output/'results.json'))
        if row.get('review_output'): paths.append(('task_%d_review.json'%i,under(row['review_output'])/'results.json'))
        if row.get('source_manifest'):
            ref = row['source_manifest']; paths.append(('task_%d_source.json'%i,under(ref['path'] if isinstance(ref,dict) else ref)))
    for label, path in config.get('progress_references', {}).items():
        paths.append((label,under(path)))
    saved = []
    for label,path in paths:
        if not path.is_file(): continue
        try:
            value,ref,raw = read_json(path)
            target = out/(when+'_'+label)
            if not target.exists(): target.write_bytes(raw)
            need(target.read_bytes()==raw, 'snapshot differs')
            saved.append(dict(label=label,original=ref,snapshot=reference(target),
                original_task_result_is_none=value.get('original_task_result','absent') is None,
                success=value.get('success'),physical_steps=value.get('total_physical_steps',value.get('real_steps'))))
        except Exception as exc: saved.append(dict(label=label,error=repr(exc)))
    return saved


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--request',type=Path,required=True)
    parser.add_argument('--inspect-only',action='store_true'); args = parser.parse_args()
    need(args.request.absolute()==C/'deadline_r1405/request.json', 'this explicit deadline request path required')
    config,request_ref,_ = read_json(args.request)
    need(config.get('schema')==1 and config.get('campaign')==str(C)
         and epoch(config.get('deadline_epoch_sec'))==DEADLINE,'fixed explicit timed-pause request required')
    derived,_,_ = read_json(ROOT/'binding.json')
    need(derived.get('original_request')==request_ref and derived.get('helper')==reference(__file__)
         and derived.get('registry')==reference(ROOT/'owned_registry.json'), 'derived timer owner binding differs')
    reg,registry_ref = registry(dict(config,registry_path=str(ROOT/'owned_registry.json')))
    storage,binding = _storage(ROOT/('identity-check-'+uuid.uuid4().hex),'ssd')
    expected = config['storage_binding']
    need(binding.get('filesystem_uuid')==expected.get('filesystem_uuid')==UUID
         and binding.get('filesystem_type')==expected.get('filesystem_type')=='ext4','verified SSD UUID/type required')
    differences = {k:[expected.get(k),binding.get(k)] for k in set(expected)|set(binding) if expected.get(k)!=binding.get(k)}
    need(set(differences)<={'device','mount_id'}, 'SSD binding changed beyond reboot device/mount identity')
    matches,pause = current_request(request_ref)
    if args.inspect_only:
        print(json.dumps(dict(inspect_only=True,deadline_epoch_sec=DEADLINE,due=time.time()>=DEADLINE,
            active_request=matches,registry=reg,registry_reference=registry_ref,
            storage_binding=binding,reboot_binding_differences=differences),ensure_ascii=False)); return
    need(time.time()>=DEADLINE, 'deadline not reached; refusing early timed pause')
    out = ROOT/'paused_result'; storage.validate(ROOT,expected=binding); out.mkdir(exist_ok=True)
    with (out/'fire.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        result_path = out/'results.json'
        if result_path.exists():
            previous,_,_ = read_json(result_path)
            need(previous.get('request')==request_ref,'existing deadline result belongs to another request')
            print(json.dumps(dict(already_recorded=True,status=previous.get('status')),ensure_ascii=False)); return
        attempt = out/('attempt_%d_%d'%(time.time_ns(),os.getpid())); attempt.mkdir()
        matches,pause = current_request(request_ref)
        result = dict(schema=1,request=request_ref,registry_reference=registry_ref,
            registry_snapshot=reg,at_utc=datetime.now(timezone.utc).isoformat(),
            deadline_epoch_sec=DEADLINE,automatic_resume=False,hardware_connected=False,
            lift_tested=False,full_task_success_inferred=False,storage_binding=binding,
            reboot_binding_differences=differences,task_actions=[],render_actions=[],cuda_actions=[])
        if not matches:
            result.update(status='obsolete',reason='a later pause/resume replaced this timed request; no controls issued')
            write_new(result_path,result); print(json.dumps(dict(status='obsolete'))); return
        write_new(attempt/'previous_pause.json',pause)
        latched = dict(pause,user_paused=True,automatic_resume=False,
            paused_utc=datetime.now(timezone.utc).isoformat(),reason='explicit five-hour timed user pause',
            timed_pause_fired=request_ref,deadline_pause_progress=str(out/'PROGRESS.md'))
        storage.validate(C,expected=binding); atom(C/'checkpoint/PAUSED.json',latched)
        result['before_snapshots'] = snapshots(attempt,config,reg,'before')
        def guard():
            storage.validate(C,expected=binding)
            need(current_request(request_ref)[0], 'later resume superseded timed pause during shutdown')
        active = []
        for row in reg['owned_tasks']:
            action = dict(unit=row['unit'],output=row['output'],physics_output=row['physics_output'])
            result['task_actions'].append(action)
            try:
                guard(); before = query(row['unit']); action['before']=before
                if inactive(before): action['already_stopped']=True; continue
                pinned = physics_owner(row,before); action['ownership']=pinned
                active.append((row,pinned,action))
                latest,latest_ref,_ = read_json(under(row['physics_output'])/'latest.json')
                need(latest.get('mode')=='live_mj_step' and re.fullmatch(r'mujoco-[0-9a-f]{32}',latest.get('run_id','')),
                     'actual live physics state required before stop-file request')
                command,_,_ = read_json(under(row['physics_output'])/'command.json')
                need(flag(command['command'],'--run-id',latest['run_id']), 'physical run identity differs')
                stop = under(row['physics_output'])/'display_stop.json'
                guard(); same_owner(row,pinned)
                if not stop.exists(): write_new(stop,dict(run_id=latest['run_id'],reason='explicit_user_five_hour_deadline',request=request_ref))
                action.update(stop_file=reference(stop),actual_state=latest_ref)
            except Exception as exc: action['error']=repr(exc)
        # One shared, bounded normal-sealing interval for all registered tasks.
        end = time.monotonic()+60.
        remaining = active
        while remaining and time.monotonic()<end:
            pending=[]
            for index,(row,pinned,action) in enumerate(remaining):
                if time.monotonic()>=end:
                    pending.extend(remaining[index:]); break
                try:
                    guard(); info,still = same_owner(row,pinned,timeout=min(2.,max(.05,end-time.monotonic()))); action['after_normal_wait']=info
                    if still: pending.append((row,pinned,action))
                except subprocess.TimeoutExpired as exc:
                    action['wait_query_timeout']=repr(exc);pending.append((row,pinned,action))
                except Exception as exc: action['wait_error']=repr(exc)
            remaining=pending
            if remaining: time.sleep(min(.25,max(0.,end-time.monotonic())))
        for row,pinned,action in remaining:
            try:
                guard(); info,still=same_owner(row,pinned)
                if not still: continue
                action['forced_fallback_used']=True; action['not_a_successful_task_stop']=True
                command=['systemctl','--user','kill','--kill-who=main','--signal=SIGINT',row['unit']]
                action['sigint'] = dict(command=command,returncode=subprocess.run(command,capture_output=True,text=True,timeout=10).returncode)
                guard(); info,still=same_owner(row,pinned)
                if still:
                    command=['systemctl','--user','stop',row['unit']]
                    action['unit_stop']=dict(command=command,returncode=subprocess.run(command,capture_output=True,text=True,timeout=20).returncode)
            except Exception as exc: action['fallback_error']=repr(exc)
        render_helper = None
        for row in reg['owned_renders']:
            action=dict(unit=row['unit'],session=row['session'],output=row['output']); result['render_actions'].append(action)
            try:
                guard(); info=query(row['unit']); action['before']=info
                if inactive(info): action['already_stopped']=True; continue
                if render_helper is None:
                    need(reference(STOP)['sha256']==STOP_SHA,'reviewed render stop helper changed')
                    spec=importlib.util.spec_from_file_location('deadline_owned_render_stop',STOP)
                    render_helper=importlib.util.module_from_spec(spec);spec.loader.exec_module(render_helper)
                action['owned_stop']=render_helper.stop_render_owned(row['unit'],under(row['session']),under(row['output']),timeout_sec=8.)
            except Exception as exc: action['error']=repr(exc)
        seen=set()
        for row in reg['owned_cuda']:
            session=under(row['session'])
            for unit,module in ((DISPATCH,'simulation_validation.gpu_registration_dispatch'),(BROKER,'simulation_validation.gpu_broker')):
                action=dict(unit=unit,session=str(session)); result['cuda_actions'].append(action)
                try:
                    guard(); info=query(unit); action['before']=info
                    if inactive(info): action['already_stopped']=True; continue
                    argv=argv_of(info)
                    if not (flag(argv,'--session',session) and '-m' in argv and argv[argv.index('-m')+1]==module):
                        action['not_current_registered_session']=True; continue
                    need(unit not in seen,'duplicate active CUDA stop');seen.add(unit)
                    stop_owned(unit,session); action['stopped_by_original_owner_helper']=True
                except Exception as exc: action['error']=repr(exc)
        units = sorted({r['unit'] for r in reg['owned_tasks']+reg['owned_renders']}|{BROKER,DISPATCH})
        after={}
        for unit in units:
            try: after[unit]=query(unit)
            except Exception as exc: after[unit]=dict(query_error=repr(exc))
        result['units_after']=after
        result['after_snapshots']=snapshots(attempt,config,reg,'after')
        result['display_observation_only']=query(DISPLAY)
        still_current=current_request(request_ref)[0]
        result.update(status='paused' if still_current else 'superseded_during_shutdown',
            pause_lock_retained=still_current,all_registered_task_and_data_units_stopped=all(inactive(v) for v in after.values()),
            forced_task_stop_used=any(a.get('forced_fallback_used') for a in result['task_actions']),
            final_results_must_be_read_as_recorded=True,unknown_processes_controlled=False)
        write_new(result_path,result)
        (out/'PROGRESS.md').write_text('五小时定时暂停已触发。状态：'+result['status']+'。\n所有登记任务/数据服务已停止：'+str(result['all_registered_task_and_data_units_stopped'])+'。\n实际worker/review结果及未完成事项按results.json与快照保留；未将中断或未执行写为成功。常驻显示和Windows进程未控制。自动恢复关闭。\n',encoding='utf-8')
        if still_current:
            storage.validate(C,expected=binding)
            Path('/tmp/simulation_current_checkpoint_path').write_text(str(out)+'\n')
        print(json.dumps(dict(status=result['status'],all_stopped=result['all_registered_task_and_data_units_stopped'],progress=str(out/'PROGRESS.md')),ensure_ascii=False))


if __name__ == '__main__': main()
