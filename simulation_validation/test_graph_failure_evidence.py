"""Real owned subprocess diagnostic checks; no physical state or task success."""
from pathlib import Path
import hashlib
import json
import subprocess
import sys
import time
from types import SimpleNamespace
import pytest

from simulation_validation.graph_failure_evidence import capture_timeout,sealed_graph_result
from simulation_validation.graph_process import GraphProcess
from simulation_validation.direct_graph_pipe import DirectWriter


CHILD='''
import sys,threading,time
from simulation_validation.graph_failure_evidence import install_stack_capture
capture=install_stack_capture(sys.argv[1])
def blocked_frame():
    threading.Event().wait()
for i in range(int(sys.argv[2])):threading.Thread(target=blocked_frame,daemon=True).start()
print('ready',flush=True)
while True:time.sleep(1)
'''


def child(tmp_path, workers=1):
    p=subprocess.Popen([sys.executable,'-B','-s','-c',CHILD,str(tmp_path),str(workers)],
        stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,bufsize=0)
    assert p.stdout.readline()==b'ready\n'
    return p


def stop(p):
    if p.poll() is None:p.kill()
    p.communicate(timeout=3.)


def test_original_three_second_timeout_captures_exact_request_and_real_child_stack(tmp_path):
    p=child(tmp_path)
    graph=GraphProcess.__new__(GraphProcess)
    graph.output=tmp_path;graph.process=p;graph.direct_pipe=True;graph.received=0
    graph.counter=0;graph.costs={};graph.failure=None;graph.snapshot={}
    graph.writer=DirectWriter(p.stdin)
    import os
    os.set_blocking(p.stdout.fileno(),False)
    fields=dict(sim_time=15.382,real_steps=7691,source_ns=1794430112980646175)
    raw=b'original-public-payload\x00\xff'
    try:
        began=time.perf_counter()
        with pytest.raises(TimeoutError,match='TASK_GRAPH_PIPE_TIMEOUT: update'):
            graph._call('update',fields,raw)
        assert 3.<=time.perf_counter()-began<4.
        assert graph.failure=='TASK_GRAPH_PIPE_TIMEOUT: update' and graph.writer.sent==1
        r=json.loads((tmp_path/'timeout_000001.request.json').read_bytes())
        assert r['fields']==fields and r['payload_sha256']==hashlib.sha256(raw).hexdigest()
        assert Path(r['raw_payload']['path']).read_bytes()==raw
        assert graph.timeout_evidence['signal_sent'] and graph.timeout_evidence['stack_captured']
        assert graph.timeout_evidence['signal_thread_captured']
        assert graph.timeout_evidence['stack_stable_before_teardown']
        # Diagnostic capture never revives the failed request or sends a hold.
        with pytest.raises(RuntimeError,match='TASK_GRAPH_PROCESS_FAILED'):
            graph._call('next_command')
        assert graph.writer.sent==1
    finally:stop(p)
    stack=(tmp_path/'timeout_threads.txt').read_text()
    assert 'blocked_frame' in stack and 'Current thread' in stack


def test_many_threads_keep_signal_receiving_thread_even_when_runtime_caps_bulk_dump(tmp_path):
    p=child(tmp_path,120)
    try:
        r=capture_timeout(tmp_path,p,operation='update',index=1,fields={'mock_threads':121},raw=b'',timeout_sec=3.)
        assert r['stack_stable_before_teardown'] and r['signal_thread_captured']
        assert not r['all_thread_coverage_complete_claimed']
    finally:stop(p)
    bulk=(tmp_path/'timeout_threads.txt').read_text()
    current=(tmp_path/'timeout_signal_thread.txt').read_text()
    assert bulk.count('blocked_frame')>=90
    assert '<module>' in current and 'Stack' in current


@pytest.mark.parametrize('fault',['exited','wrong_pid','wrong_path','not_registered'])
def test_signal_cannot_target_a_nonmatching_or_unregistered_child(tmp_path,fault):
    p=child(tmp_path);ready=tmp_path/'stack_capture_ready.json'
    if fault=='exited':stop(p)
    elif fault=='not_registered':ready.unlink()
    else:
        d=json.loads(ready.read_bytes())
        if fault=='wrong_pid':d['pid']+=1
        else:d['stack_path']=str(tmp_path/'other')
        ready.write_text(json.dumps(d))
    try:
        r=capture_timeout(tmp_path,p,operation='update',index=1,fields={},raw=b'',timeout_sec=3.)
        assert not r['signal_sent'] and not r['stack_captured']
        assert (tmp_path/'timeout_threads.txt').read_bytes()==b''
    finally:
        if p.poll() is None:stop(p)


def test_diagnostic_write_failure_does_not_replace_original_failure(tmp_path):
    p=child(tmp_path);bad=tmp_path/'not_a_directory';bad.write_text('x')
    try:
        r=capture_timeout(bad,p,operation='update',index=7,fields={},raw=b'data',timeout_sec=3.)
        assert r['failure']=='TASK_GRAPH_PIPE_TIMEOUT: update'
        assert r['diagnostic_errors'] and not r['signal_sent']
    finally:stop(p)


def test_missing_child_summary_has_nonzero_exit_and_preserves_recorded_parent_failure():
    root=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r977/experiments/gpu_render_task_r979/physics')
    parent=json.loads((root/'production_graph_process/parent_results.json').read_bytes())
    original=SimpleNamespace(failure=parent['failure'],start_response=None)
    fields,code=sealed_graph_result(original,root)
    assert code==2 and fields['production_graph'] is None
    assert fields['production_graph_failure']['child_summary_missing']
    assert fields['production_graph_failure']['first_failure']=='TASK_GRAPH_PIPE_TIMEOUT: update'
    assert fields['original_task_result'] is None
    assert fields['production_graph_failure']['parent_result']['path'].endswith('parent_results.json')


def test_existing_summary_does_not_erase_a_transport_failure(tmp_path):
    graph_dir=tmp_path/'production_graph';graph_dir.mkdir()
    (graph_dir/'results.json').write_text('{"mock_only":true}')
    fields,code=sealed_graph_result(SimpleNamespace(failure='first timeout',start_response=None),tmp_path)
    assert code==2 and fields['production_graph'] is not None
    assert not fields['production_graph_failure']['child_summary_missing']
    assert fields['production_graph_failure']['first_failure']=='first timeout'


def test_normal_sealing_preserves_original_result_without_new_success_claim(tmp_path):
    graph_dir=tmp_path/'production_graph';graph_dir.mkdir()
    (graph_dir/'results.json').write_text('{"mock_only":true,"success":null}')
    original={'success':False,'message':'original rejection'}
    fields,code=sealed_graph_result(SimpleNamespace(failure=None,start_response=original),tmp_path)
    assert code==0 and 'production_graph_failure' not in fields
    assert fields['original_task_result']==original and 'success' not in fields
