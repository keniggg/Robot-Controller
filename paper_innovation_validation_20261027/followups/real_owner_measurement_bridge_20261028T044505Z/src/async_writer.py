"""Nonblocking bounded producer queue and a separate file-writer process.

Only the I/O pump owns stdin/stdout pipes. There is no Queue.join(). The child
never writes a successful seal, so killing/timing out cannot create late success.
"""
from collections import deque
from pathlib import Path
import json,os,selectors,struct,subprocess,sys,threading,time
from bridge_contract import ROOT,path_without_alias
class AsyncWriter:
    def __init__(self,output,origin,limits,*,fault=None):
        self.root=path_without_alias(output);self.origin=origin;self.limits=limits.check()
        self.root.mkdir();(self.root/'payload').mkdir();(self.root/'control').mkdir()
        self.queue=deque();self.lock=threading.RLock();self.wake=threading.Event();self.abort=threading.Event()
        self.accepting=True;self.pending_bytes=0;self.next_seq=0;self.sent=0;self.acks=0;self.errors=[];self.closed_receipt=None
        self.counts=dict(observer_received=0,observer_enqueued=0,observer_dropped=0,writer_events_written=0,writer_event_errors=0,maximum_pending_bytes=0,maximum_pending_items=0)
        self.stderr=(self.root/'control/writer.stderr').open('xb')
        self.argv=[sys.executable,'-I','-B',str(ROOT/'src/writer_process.py'),'--output',str(self.root/'payload'),'--max-event',str(limits.event_bytes),'--origin',origin]
        if fault:
            if origin!='synthetic_fixture':raise ValueError('fault seam only for explicit offline fixtures')
            self.argv+=['--synthetic-fault',fault]
        self.process=subprocess.Popen(self.argv,cwd=str(self.root),stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.stderr,bufsize=0,close_fds=True)
        os.set_blocking(self.process.stdin.fileno(),False);os.set_blocking(self.process.stdout.fileno(),False)
        self.thread=threading.Thread(target=self._pump,name='research-writer-transport',daemon=True);self.thread.start()
    def submit(self,packet):
        with self.lock:
            self.counts['observer_received']+=1
            if (not self.accepting or self.abort.is_set() or len(packet)>self.limits.event_bytes or
                    self.next_seq-self.acks>=self.limits.queue_items or self.pending_bytes+len(packet)>self.limits.queue_bytes):
                self.counts['observer_dropped']+=1;return False
            seq=self.next_seq;self.next_seq+=1;self.pending_bytes+=len(packet)
            self.queue.append((seq,packet));self.counts['observer_enqueued']+=1
            self.counts['maximum_pending_bytes']=max(self.counts['maximum_pending_bytes'],self.pending_bytes)
            self.counts['maximum_pending_items']=max(self.counts['maximum_pending_items'],self.next_seq-self.acks)
            self.wake.set();return True
    def close_input(self):
        with self.lock:self.accepting=False
        self.wake.set()
    def cancel(self,reason):
        with self.lock:
            self.accepting=False;self.errors.append(reason);self.abort.set()
        # Signal only our dedicated writer child, never the owner/device/ROS.
        if self.process.poll() is None:
            try:self.process.kill()
            except ProcessLookupError:pass
        self.wake.set()
    def snapshot(self):
        with self.lock:
            r=dict(self.counts,writer_acknowledged=self.acks,pending_events=self.next_seq-self.acks,
                pending_bytes=self.pending_bytes,writer_errors=list(self.errors),child_returncode=self.process.poll(),
                transport_stopped=not self.thread.is_alive(),payload_closed_receipt=self.closed_receipt)
        r['observer_conserved']=r['observer_received']==r['observer_enqueued']+r['observer_dropped']
        r['writer_conserved']=r['observer_enqueued']==r['writer_events_written']+r['writer_event_errors']+r['pending_events']
        return r
    def _pump(self):
        current=b'';offset=0;ackbuf=b'';sizes={};stdin_closed=False
        sel=selectors.DefaultSelector();sel.register(self.process.stdout,selectors.EVENT_READ)
        try:
            while not self.abort.is_set():
                with self.lock:
                    if not current and self.queue:
                        seq,packet=self.queue.popleft();sizes[seq]=len(packet)
                        current=struct.pack('<QI',seq,len(packet))+packet;offset=0
                    done=not self.accepting and not self.queue and not current
                if done and not stdin_closed:self.process.stdin.close();stdin_closed=True
                if current:
                    try:n=os.write(self.process.stdin.fileno(),current[offset:]);offset+=n
                    except BlockingIOError:pass
                    if offset==len(current):current=b'';self.sent+=1
                for key,_ in sel.select(.01):
                    chunk=os.read(key.fd,65536)
                    if not chunk:
                        rc=self.process.poll()
                        if rc is not None:
                            if rc!=0 or self.acks!=self.next_seq or not self.closed_receipt:self.errors.append('writer_exit_incomplete')
                            return
                        continue
                    ackbuf+=chunk
                    if len(ackbuf)>1024*1024:raise ValueError('writer acknowledgement bound exceeded')
                    while b'\n' in ackbuf:
                        line,ackbuf=ackbuf.split(b'\n',1);ack=json.loads(line)
                        with self.lock:
                            if ack.get('kind')=='closed':self.closed_receipt=ack;continue
                            if ack.get('kind')!='event' or ack.get('seq')!=self.acks:raise ValueError('writer acknowledgement sequence differs')
                            self.pending_bytes-=sizes.pop(self.acks);self.acks+=1
                            self.counts['writer_events_written' if ack.get('ok') is True else 'writer_event_errors']+=1
                            if ack.get('ok') is not True:self.errors.append('writer_event_error:'+str(ack.get('error')))
                if not current and not self.queue:self.wake.wait(.005);self.wake.clear()
        except BaseException as exc:
            with self.lock:self.errors.append(type(exc).__name__+': '+str(exc))
        finally:
            sel.close()
            for stream in (self.process.stdin,self.process.stdout):
                try:stream.close()
                except OSError:pass
            self.stderr.close()
