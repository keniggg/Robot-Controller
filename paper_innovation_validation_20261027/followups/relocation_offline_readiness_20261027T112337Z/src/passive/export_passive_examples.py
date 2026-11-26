"""Persist clearly SIMULATED phase evidence under a new external directory."""
import argparse
import faulthandler
import hashlib
import json
import os
from pathlib import Path
import sys
import time

HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE),str(HERE/'tests')]
sys.dont_write_bytecode=True


def main():
    raise RuntimeError('historical entrypoint disabled; use guarded post-relocation regression only')
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    root=args.output.resolve()
    permitted=Path(json.loads((HERE/'context.json').read_text())['run_dir'])/'results'
    root.relative_to(permitted)
    if not os.path.ismount('/media/zhuyupei/SanStand'):raise SystemExit('SanStand absent; no fallback')
    root.mkdir()
    os.environ['RGBD_WORKER_ROOT']=str(root)
    from offline_guard import install
    blocked=install(root)
    from passive_common import PassiveCase, Filter, Message, regional
    from passive_sink import PassiveSink
    rows=[];started=time.monotonic()
    diagnostic=(root/'seal_wait_diagnostic.log').open('x',encoding='utf-8')
    for name in ('success','wait_error','partial_filter_error','cleanup_replaces_error','regional_partial_error'):
        case=PassiveCase();case.root=root/('SIMULATED_'+name);case.root.mkdir()
        rt,m,e=case.runtime_owner(sink_factory=PassiveSink,regional_mode=name.startswith('regional'))
        for kind in ('sdk_command','accepted_feedback','tf','tf_static'):rt.context(kind,Message(kind=kind))
        case.start(rt,m)
        if name=='wait_error':m.pipeline.fail=True
        if name=='partial_filter_error':m.depth_filters=[Filter(fail=True)]
        if name=='cleanup_replaces_error':
            m.pipeline.fail=True
            def fail():raise RuntimeError('SIMULATED cleanup replaces original wait error')
            m._visual_stationary.reset=fail
        if name=='regional_partial_error':
            r=regional.RegionalStationaryDepth(m._new_regional_temporal_filter);r._geometry((3,4))
            class Qualified:
                def __init__(self):self._anchor=object()
                def observe(self,*a):return dict(qualified=True,reason='SIMULATED_qualified')
                def reset(self):self._anchor=None
            for region in r._regions:region['visual']=Qualified()
            m._regional_stationary=r;m.rs.temporal_filter=lambda:Filter(fail=True)
        error=None
        try:
            color,depth=m.read()
            rt.complete_pair(m,color,depth,1792807897584093093,time.monotonic(),rt.camera_config)
            rt.publication('publish_complete',read_id=m._passive_read_id)
        except Exception as exc:error=type(exc).__name__+': '+str(exc)
        print('SIMULATED '+name+': draining and sealing',flush=True)
        rt.poll(m)
        if rt.finalizer:
            deadline=time.monotonic()+90
            while rt.finalizer.is_alive() and time.monotonic()<deadline:
                rt.finalizer.join(5)
                if rt.finalizer.is_alive():
                    faulthandler.dump_traceback(file=diagnostic);diagnostic.flush()
                    print('SIMULATED '+name+': writer still draining; no seal claim',flush=True)
            if rt.finalizer.is_alive():raise RuntimeError('SIMULATED writer unsealed after bounded offline wait')
        result=rt.final_result
        if result is None:raise RuntimeError('SIMULATED example did not seal: '+str(rt.errors))
        phase=next(iter(rt.completed.values()))
        (case.root/'phase_result.json').write_text(json.dumps(phase,ensure_ascii=False,indent=2)+'\n')
        manifest=json.loads((rt.sink.root/'manifest.json').read_text())
        for rel,value in manifest['files'].items():
            raw=(rt.sink.root/rel).read_bytes()
            if len(raw)!=value['bytes'] or hashlib.sha256(raw).hexdigest()!=value['sha256']:
                raise RuntimeError('example readback mismatch: '+rel)
        rows.append(dict(name=name,source_kind='synthetic_fixture',output=str(rt.sink.root),error=error,
            phase_file=str(case.root/'phase_result.json'),phase_at_failure=phase['phase_at_failure'],
            filter_entered=phase['filter_entered'],filter_completed=phase['filter_completed'],
            filter_processed=phase['filter_processed'],history_may_have_updated_before_error=phase['history_may_have_updated_before_error'],
            capture_accepted=result['capture_accepted'],source=result['source'],publication=result['publication'],
            observer=result['observer'],writer=result['writer'],all_files_readback_verified=True))
    result=dict(schema='SIMULATED_passive_examples_v2',source_kind='synthetic_fixture',
        actual_capture_performed=False,physical_accuracy_verified=False,rows=rows,
        guard_blocked_actions=blocked,prohibited_modules_loaded=[n for n in sys.modules if n.split('.')[0] in ('rospy','pyrealsense2','torch','tensorflow')],
        wall_elapsed_sec=time.monotonic()-started)
    diagnostic.close()
    (root/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    if result['prohibited_modules_loaded']:raise RuntimeError('prohibited import')
    print(json.dumps(dict(source_kind='synthetic_fixture',examples=len(rows),all_readback_verified=True,output=str(root))))


if __name__=='__main__':main()
