"""Finite constructed wire benchmark. No robot, source clock or mj_step."""
import hashlib
import json
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time

from .direct_graph_pipe import DirectWriter
from .evidence import write_new
from .graph_process import GraphProcess
from .node_pipe import OrderedWriter, read_frame


def wire_digest(row, raw):
    return hashlib.sha256(json.dumps(row, sort_keys=True, separators=(',', ':')).encode()+raw).hexdigest()


def child(mode, load):
    sys.setswitchinterval(.001)
    stop=threading.Event();busy=None
    if load:
        def contend():
            while not stop.is_set():
                value=0
                for i in range(16000):value=(value+i)%65521
                time.sleep(.001)
        busy=threading.Thread(target=contend);busy.start()
    writer=DirectWriter(sys.stdout.buffer) if mode=='direct' else OrderedWriter(sys.stdout.buffer)
    count=0
    try:
        while True:
            row,raw=read_frame(sys.stdin.buffer);count+=1
            assert row['index']==row['wire_sequence']==count
            writer.send(dict(operation=row['operation'],index=row['index'],value=wire_digest(row,raw),snapshot={}))
            if row['operation']=='close':break
    finally:
        writer.close();stop.set()
        if busy:busy.join()


def run(output,mode,load):
    output.mkdir();g=GraphProcess.__new__(GraphProcess)
    g.output=output;g.closed=False;g.failure=None;g.counter=g.received=0;g.costs={};g.snapshot={}
    g.responses=queue.Queue(maxsize=2);g.direct_pipe=mode=='direct'
    g.stderr=(output/'stderr.log').open('xb')
    g.process=subprocess.Popen([sys.executable,'-B','-s','-m','simulation_validation.graph_pipe_benchmark','child',mode,str(int(load))],
        stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=g.stderr,bufsize=0,close_fds=True)
    if g.direct_pipe:
        g.writer=DirectWriter(g.process.stdin);os.set_blocking(g.process.stdout.fileno(),False);g.reader=None
    else:
        g.writer=OrderedWriter(g.process.stdin)
        g.reader=threading.Thread(target=g._read,daemon=True);g.reader.start()
    full=hashlib.sha256();started=time.perf_counter();calls=0
    try:
        # Identical fixed workload: 600 three-operation cycles, including six
        # 1.6 MB constructed public-sized payloads. No physical step implied.
        for step in range(600):
            for operation in ('next_command','commit_written','update'):
                fields=dict(test_step=step,source_stamp_ns=1794360527127113481+step*2_000_000,
                            values=[-.5,.42,-.23,-.51,-.41,1.65,-.0225,.0225])
                raw=bytes(range(256))*6250 if operation=='update' and step%100==0 else b''
                expected=wire_digest(dict(operation=operation,index=g.counter+1,**fields,
                    payload_size=len(raw),wire_sequence=g.counter+1),raw)
                actual=g._call(operation,fields,raw)
                assert actual==expected
                full.update(actual.encode());calls+=1
        elapsed=time.perf_counter()-started
    finally:g.close()
    assert g.process.returncode==0 and g.failure is None
    result=dict(mode=mode,synthetic_python_contention=load,roundtrip_calls=calls,wall_sec=elapsed,
        transcript_sha256=full.hexdigest(),real_physics_steps=0,motion_authority=False,
        original_graph_call_costs=g.costs)
    write_new(output/'benchmark.json',result);return result


def main():
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    if sys.argv[1]=='child':child(sys.argv[2],bool(int(sys.argv[3])));return
    output=Path(sys.argv[1]);rows=[]
    for load in (False,True):
        for mode in ('queued','direct'):
            rows.append(run(output/(mode+('_contention' if load else '_idle')),mode,load))
    assert len({r['transcript_sha256'] for r in rows})==1
    write_new(output/'summary.json',dict(rows=rows,identical_transcripts=True,real_physics_steps=0,
        workload='constructed transport-only, not whole-task performance or grasp success'))


if __name__=='__main__':main()
