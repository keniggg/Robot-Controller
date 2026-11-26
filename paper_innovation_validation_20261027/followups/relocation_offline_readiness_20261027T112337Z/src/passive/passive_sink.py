"""Bounded producer event writer, separate from published/observer frame counts."""
import json
from pathlib import Path
import queue
import threading
import time

import numpy as np
from frozen_helpers import legacy, upstream
from frames import digest
from recorder import RecordingSession, verify_session


class PassiveSink:
    def __init__(self, output, source_kind, capacity=128):
        from research_paths import checked_output
        self.root = checked_output(output)
        self.root.mkdir()
        (self.root/'source_tape').mkdir()
        self.frames = RecordingSession(self.root/'observations', source_kind)
        self.kind, self.lock = source_kind, threading.RLock()
        self.queue = queue.Queue(maxsize=capacity)
        self.accepting = True
        self.counts = dict(observer_received=0, observer_enqueued=0, observer_dropped=0,
            writer_events_written=0, writer_event_errors=0, observed_complete_frames=0,
            frame_validation_rejected=0, source_array_bytes=0)
        self.writer = legacy.Writer(self.root/'source_tape', self.frames.guard)
        self.events = (self.root/'source_tape/events.jsonl').open('x',encoding='utf-8')
        self.stop_reasons = []
        self.writer_wall_sec=0.;self.writer_thread_cpu_sec=0.
        self.worker = threading.Thread(target=self._run,name='passive-source-writer',daemon=True)
        self.worker.start()

    def emit(self, event):
        with self.lock:
            if not self.accepting:
                return False
            self.counts['observer_received'] += 1
            arrays = event.get('_arrays', {})
            envelope = event.get('_envelope')
            raw = {k:v for k,v in event.items() if k not in ('_arrays','_envelope','_blobs')}
            record = json.loads(json.dumps(raw,allow_nan=False,default=str))
            frozen = {}
            total = 0
            for name,a in arrays.items():
                a=np.asarray(a);total+=a.nbytes
                if total > 16*1024**2:
                    self.counts['observer_dropped']+=1;self.stop_reasons.append('source_snapshot_byte_bound');return False
                frozen[name]=np.frombuffer(a.tobytes(order='C'),dtype=a.dtype).reshape(a.shape)
            blobs={k:bytes(v) for k,v in event.get('_blobs',{}).items()}
            if sum(map(len,blobs.values()))>16*1024**2 or len(json.dumps(record,default=str))>1024**2:
                self.counts['observer_dropped']+=1;self.stop_reasons.append('event_byte_bound');return False
            if envelope is not None:
                if sum(np.asarray(v).nbytes for v in envelope['arrays'].values())>16*1024**2:
                    self.counts['observer_dropped']+=1;self.stop_reasons.append('complete_snapshot_byte_bound');return False
                envelope=dict(envelope,arrays={k:np.frombuffer(v.tobytes(order='C'),dtype=v.dtype).reshape(v.shape)
                                              for k,v in envelope['arrays'].items()})
            try:self.queue.put_nowait((record,frozen,blobs,envelope))
            except queue.Full:
                self.counts['observer_dropped']+=1;self.stop_reasons.append('observer_queue_overflow');return False
            self.counts['observer_enqueued']+=1
            return True

    def _run(self):
        while True:
            item=self.queue.get()
            wall_started=time.monotonic();cpu_started=time.thread_time()
            try:
                if item is None:return
                record,arrays,blobs,envelope=item
                seq=self.counts['writer_events_written']+self.counts['writer_event_errors']
                attachments={}
                for name,array in arrays.items():
                    filename='%06d_%s.npy'%(seq,name)
                    upstream.save_array(self.writer,filename,array)
                    attachments[name]=dict(file=filename,data_sha256=digest(array.tobytes()),shape=list(array.shape),dtype=array.dtype.str)
                    self.counts['source_array_bytes']+=array.nbytes
                for name,raw in blobs.items():
                    filename='%06d_%s'%(seq,name)
                    self.writer.write(filename,raw);attachments[name]=dict(file=filename,sha256=digest(raw))
                record['attachments']=attachments
                if envelope is not None:
                    self.counts['observed_complete_frames']+=1
                    if not self.frames.submit(envelope):self.counts['frame_validation_rejected']+=1
                self.events.write(json.dumps(record,ensure_ascii=False,allow_nan=False)+'\n');self.events.flush()
                self.counts['writer_events_written']+=1
            except BaseException as exc:
                self.counts['writer_event_errors']+=1
                self.stop_reasons.append('source_writer_error:'+type(exc).__name__+': '+str(exc))
            finally:
                self.writer_wall_sec+=time.monotonic()-wall_started
                self.writer_thread_cpu_sec+=time.thread_time()-cpu_started
                self.queue.task_done()

    def close(self, phase_counts, reason):
        with self.lock:self.accepting=False
        self.queue.join();self.queue.put(None);self.worker.join(30)
        if self.worker.is_alive():raise RuntimeError('source writer not closed; no seal')
        self.events.close()
        frame_summary=self.frames.close()
        frame_verification=verify_session(self.frames.root)
        result=dict(schema='passive_recording_result_v2',source_kind=self.kind,stop_reason=reason,
            source={k:v for k,v in phase_counts['counts'].items() if k.startswith(('source_','filter_','errors_'))},
            publication={k:v for k,v in phase_counts['counts'].items() if k.startswith('publication_')},
            context={k:v for k,v in phase_counts['counts'].items() if k.startswith('context_')},
            source_scope='all owner SDK read attempts admitted before the recorded cutoff; a read already in progress finishes its trace. Unadmitted reads during publication drain and sensor-internal acquisitions are outside this interval and remain unknown',
            observer={k:v for k,v in self.counts.items() if k.startswith(('observer_','observed_','frame_validation_'))},frame_writer=frame_summary['counts'],
            writer=dict(events_written=self.counts['writer_events_written'],event_errors=self.counts['writer_event_errors'],frames=frame_summary['counts']),
            timing=dict(owner_interval=phase_counts.get('timing',{'status':'unknown'}),
                source_writer_item_wall_sec=self.writer_wall_sec,source_writer_item_thread_cpu_sec=self.writer_thread_cpu_sec,
                frame_writer_summary=frame_summary,
                meaning='writer item wall includes filesystem I/O and scheduling; queue idle wait excluded; source and frame writers can overlap'),
            phase_event_transport={k:v for k,v in phase_counts['counts'].items() if k.startswith('observer_')},
            writer_stopped=True,stop_reasons=self.stop_reasons,
            all_observer_events_accounted=self.counts['observer_received']==self.counts['observer_enqueued']+self.counts['observer_dropped'],
            complete=self.counts['observer_dropped']==self.counts['writer_event_errors']==self.counts['frame_validation_rejected']==0,
            context_readiness=dict(status='unknown',reason='TF chain, full-window coverage, clocks and message freshness not validated by file/counter acceptance'),
            capture_accepted_scope='software recording budget/integrity only; not TF/feedback/physical-task acceptance',
            initial_filter_state='unknown',precise_filter_replay=False,physical_accuracy_verified=False,
            frame_seal=frame_verification)
        result['confirmed_request']=phase_counts.get('confirmed_request')
        result['outstanding_publication']=phase_counts.get('outstanding_publication',[])
        result['all_writer_events_accounted']=self.counts['observer_enqueued']==self.counts['writer_events_written']+self.counts['writer_event_errors']
        result['complete'] &= result['all_observer_events_accounted'] and result['all_writer_events_accounted']
        result['evidence_integrity_complete']=result['complete']
        result['capture_accepted']=(result['complete'] and reason=='confirmed_source_budget_reached'
            and phase_counts['counts']['source_errors']==phase_counts['counts']['source_rejected']==0
            and not phase_counts.get('outstanding_publication')
            and self.counts['observed_complete_frames']==phase_counts['counts']['source_complete']
            and frame_summary['counts']['written']==phase_counts['counts']['source_complete'])
        result['complete']=result['capture_accepted']
        top=legacy.Writer(self.root,self.frames.guard)
        top.write('result.json',legacy.json_bytes(result))
        files={}
        for p in sorted(self.root.rglob('*')):
            if p.is_file():
                b=p.read_bytes();files[str(p.relative_to(self.root))]=dict(bytes=len(b),sha256=digest(b))
        top.write('manifest.json',legacy.json_bytes(dict(schema='passive_source_manifest_v2',files=files)))
        top.write('SEALED.json',legacy.json_bytes(dict(manifest_sha256=top.files['manifest.json']['sha256'],writer_stopped=True,
            recording_complete=result['complete'],physical_accuracy_verified=False)))
        return result
