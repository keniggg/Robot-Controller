"""Bounded recording and exact accounting, independent of production control."""
from pathlib import Path
import json
import os
import queue
import threading
import time

from frames import ContractError, PLANES, SOURCE_KINDS, digest, prepare, unknown
from frozen_helpers import legacy, upstream

SANSTAND = Path('/media/zhuyupei/SanStand')
OFFLINE_ROOT = SANSTAND / '实验记录/Robot-Controller/maintenance'
LIVE_ROOT = Path('/home/zhuyupei/alicia_wa_full/picture/rgbd_upstream_sessions')


def beneath(path, parent):
    try:
        path.relative_to(parent)
        return True
    except ValueError:
        return False


class RecordingError(RuntimeError):
    pass


class RecordingSession:
    def __init__(self, output, source_kind, capacity=4, expected_condition=None,
                 confirmed_budget=None, start_worker=True, before_frame_write=None):
        if source_kind not in SOURCE_KINDS or type(capacity) is not int or not 1 <= capacity <= 16:
            raise ContractError('source kind or bounded queue capacity invalid')
        self.root = Path(output).absolute()
        allowed = LIVE_ROOT if source_kind == 'live_observer' else OFFLINE_ROOT
        if not beneath(self.root, allowed) or any(p.is_symlink() for p in [self.root] + list(self.root.parents)):
            raise ContractError('output must be a new directory under the explicit storage root, without symlinks')
        if source_kind != 'live_observer' and not os.path.ismount(SANSTAND):
            raise RecordingError('SanStand unavailable; no system disk fallback')
        if not self.root.parent.is_dir():
            raise ContractError('explicit output parent must already exist')
        self.root.mkdir()  # Exclusive. Never reuse/overwrite a prior session.
        (self.root / 'frames').mkdir()
        self.device = self.root.stat().st_dev
        self.kind, self.capacity = source_kind, capacity
        self.condition = expected_condition
        self.budget = confirmed_budget
        if confirmed_budget is not None:
            if confirmed_budget.get('confirmation') != 'confirmed':
                raise ContractError('30+150 is pending; a confirmed budget is required before selection')
            for key in ('warmup_pairs', 'analysis_pairs'):
                if type(confirmed_budget.get(key)) is not int or confirmed_budget[key] < 0:
                    raise ContractError('confirmed budget invalid')
            if not 1 <= confirmed_budget['warmup_pairs'] + confirmed_budget['analysis_pairs'] <= 2000:
                raise ContractError('confirmed total outside recorder bound')
        self.lock = threading.RLock()
        self.q = queue.Queue(maxsize=capacity)
        self.accepting, self.sealed = True, False
        self.seen, self.last_sources, self.written = set(), {}, []
        self.issues, self.frame_files = [], {}
        self.hook = before_frame_write
        self.counts = dict(observer_input_events=0, validation_rejected=0, duplicate_rejected=0,
            queue_overflow_dropped=0, enqueued=0, written=0, write_failed=0, condition_mismatches=0,
            transport_messages=0, transport_evictions=0, incomplete_joins=0, source_gap_events=0)
        self.transport_by_stream = {}
        self.started = time.monotonic()
        self.write_seconds = 0.
        self.max_queue = 0
        self.top = legacy.Writer(self.root, self.guard)
        self.top.write('STARTED.json', legacy.json_bytes(dict(schema='rgbd_session_start_v1', source_kind=self.kind,
            status='incomplete_until_verified_seal', confirmed_budget=confirmed_budget,
            default_30_150_proposal_status='pending_in_preparation',
            session_budget_provenance='explicitly_supplied_confirmation' if confirmed_budget is not None else 'no_sized_selection',
            exact_replay_claimed=False, physical_accuracy_verified=False)))
        self.ledger = (self.root / 'events.jsonl').open('x', encoding='utf-8')
        self.worker = threading.Thread(target=self._writer, name='isolated-rgbd-writer', daemon=True)
        self.worker_started = False
        if start_worker:
            self.worker.start()
            self.worker_started = True

    def guard(self):
        if (self.kind != 'live_observer' and not os.path.ismount(SANSTAND)) or self.root.stat().st_dev != self.device:
            raise RecordingError('output filesystem unavailable or changed; no fallback')

    def event(self, kind, **values):
        with self.lock:
            self.ledger.write(json.dumps(dict(event=kind, host_monotonic_sec=time.monotonic(), **values),
                                         ensure_ascii=False, allow_nan=False) + '\n')
            self.ledger.flush()

    def attach_document(self, name, data):
        with self.lock:
            reserved = {'STARTED.json','summary.json','frames_index.json','manifest.json','SEALED.json','FAILED.json','events.jsonl'}
            if not self.accepting or name in reserved or name in ('.','..') or Path(name).name != name or not isinstance(data, bytes):
                raise ContractError('only a new flat supplementary document may be attached before close')
            self.top.write(name, data)
            self.event('supplementary_document', filename=name, sha256=self.top.files[name]['sha256'])

    def note_transport(self, stream):
        with self.lock:
            if not self.accepting:
                raise RecordingError('session already closing; no mutation of sealed data')
            self.counts['transport_messages'] += 1
            self.transport_by_stream[stream] = self.transport_by_stream.get(stream, 0) + 1

    def transport_issue(self, reason, evicted=False, incomplete=False, **details):
        with self.lock:
            if not self.accepting:
                raise RecordingError('session already closing')
            self.counts['transport_evictions'] += int(evicted)
            self.counts['incomplete_joins'] += int(incomplete)
            self.issues.append(reason)
            self.event('transport_issue', reason=reason, **details)

    def submit(self, envelope):
        with self.lock:
            if not self.accepting:
                raise RecordingError('session closed; new input refused explicitly')
            index = self.counts['observer_input_events']
            self.counts['observer_input_events'] += 1
            meta = envelope.get('upstream_metadata') if isinstance(envelope, dict) else None
            capture = meta.get('capture_id') if isinstance(meta, dict) else None
            try:
                if envelope.get('source_kind') != self.kind:
                    raise ContractError('mixed provenance in one session')
                frame = prepare(envelope)
            except Exception as exc:
                self.counts['validation_rejected'] += 1
                self.issues.append('input_validation_failed')
                self.event('input_rejected', input_index=index, capture_id=capture,
                           reason=type(exc).__name__ + ': ' + str(exc))
                return False
            capture = frame['record']['capture_id']
            if capture in self.seen:
                self.counts['duplicate_rejected'] += 1
                self.issues.append('duplicate_capture_id')
                self.event('duplicate_rejected', input_index=index, capture_id=capture)
                return False
            self.seen.add(capture)
            for stream, source in frame['record']['device_frames'].items():
                identity = (frame['record']['geometry_activation_stamp_ns'], source.get('timestamp_domain'))
                now = source['frame_number']
                old = self.last_sources.get(stream)
                if old and old[0] == identity and now != old[1] + 1:
                    self.counts['source_gap_events'] += 1
                    self.event('source_sequence_gap', stream=stream, previous=old[1], current=now,
                        scope='observed saved/published inputs only; not evidence of SDK drop cause')
                self.last_sources[stream] = (identity, now)
            actual = frame['record']['actual_profile']['value'].get('mode_depth_preset', {})
            if self.condition and any(actual.get(k) != v for k, v in self.condition.items()):
                self.counts['condition_mismatches'] += 1
                self.issues.append('actual_condition_differs_from_requested')
                self.event('condition_mismatch', capture_id=capture, actual=actual, expected=self.condition)
            frame['record']['observer_input_index'] = index
            source_index = envelope.get('source_input_index', index)
            if type(source_index) is not int or source_index < 0:
                self.counts['validation_rejected'] += 1
                self.issues.append('invalid_source_input_index')
                self.event('input_rejected', input_index=index, capture_id=capture, reason='source input index invalid')
                return False
            frame['record']['source_input_index'] = source_index
            if self.budget:
                frame['record']['budget_phase_label'] = ('warmup' if source_index < self.budget['warmup_pairs'] else 'analysis')
                frame['record']['phase_label_is_not_quality_selection_or_independence'] = True
            try:
                self.q.put_nowait((index, frame))
            except queue.Full:
                self.counts['queue_overflow_dropped'] += 1
                self.issues.append('bounded_writer_queue_overflow')
                self.event('queue_overflow_dropped', input_index=index, capture_id=capture,
                           byte_count=frame['pair_bytes'], plane_hashes={n: p['data_sha256'] for n, p in frame['record']['planes'].items()})
                return False
            self.counts['enqueued'] += 1
            self.max_queue = max(self.max_queue, self.q.qsize())
            self.event('enqueued', input_index=index, capture_id=capture)
            return True

    def _writer(self):
        while True:
            work = self.q.get()
            try:
                if work is None:
                    return
                index, frame = work
                started = time.monotonic()
                if self.hook:
                    self.hook(index, frame)  # Explicit offline fault/latency fixture seam.
                relative = 'frames/%06d_%s' % (index, frame['record']['capture_id'][:12])
                folder = self.root / relative
                folder.mkdir()
                writer = legacy.Writer(folder, self.guard)
                for name in PLANES:
                    upstream.save_array(writer, name + '.npy', frame['arrays'][name])
                for name, mask in frame['masks'].items():
                    upstream.save_array(writer, name + '.npy', mask)
                for name, data in frame['source_documents'].items():
                    writer.write(name, data)
                writer.write('upstream_metadata.json', legacy.json_bytes(frame['upstream_metadata']))
                writer.write('record.json', legacy.json_bytes(frame['record']))
                writer.write('frame_manifest.json', legacy.json_bytes(dict(schema='rgbd_frame_file_manifest_v1',
                    capture_id=frame['record']['capture_id'], source_kind=self.kind, files=writer.files.copy())))
                elapsed = time.monotonic() - started
                with self.lock:
                    self.frame_files.update({relative + '/' + n: r for n, r in writer.files.items()})
                    missing = [k for k, v in frame['record']['filter_state'].items() if v.get('status') == 'unknown']
                    if frame['record']['advanced_parameters']['status'] == 'unknown':
                        missing.append('advanced_parameters')
                    if any(p['domain_status'] == 'unknown' for p in frame['record']['planes'].values()):
                        missing.append('plane_geometric_domain')
                    self.written.append(dict(input_index=index, capture_id=frame['record']['capture_id'], folder=relative,
                                             manifest_sha256=writer.files['frame_manifest.json']['sha256'], unresolved_fields=missing))
                    self.counts['written'] += 1
                    self.write_seconds += elapsed
                    self.event('written', input_index=index, capture_id=frame['record']['capture_id'], write_wall_sec=elapsed)
            except Exception as exc:
                with self.lock:
                    self.counts['write_failed'] += 1
                    self.issues.append('writer_failure')
                    self.event('writer_failure', reason=type(exc).__name__ + ': ' + str(exc))
            finally:
                self.q.task_done()

    def close(self, source_counts=None):
        with self.lock:
            if self.sealed:
                return self.summary
            if not self.accepting:
                raise RecordingError('a failed close cannot be retried as a successful seal')
            self.accepting = False
        if not self.worker_started:
            self.worker.start()
            self.worker_started = True
        self.q.join()
        self.q.put(None)
        self.worker.join(timeout=30)
        if self.worker.is_alive():
            raise RecordingError('writer did not stop; no verified seal')
        with self.lock:
            terminal = sum(self.counts[k] for k in ('validation_rejected', 'duplicate_rejected', 'queue_overflow_dropped', 'enqueued'))
            accounting = terminal == self.counts['observer_input_events'] and self.counts['enqueued'] == self.counts['written'] + self.counts['write_failed']
            if not accounting:
                self.issues.append('observer_counter_conservation_failed')
            upstream_counts = unknown('SDK acquisition/filter/publication counters not supplied; observer totals are not source totals')
            if source_counts is not None:
                valid = isinstance(source_counts, dict) and source_counts.get('source_kind') == self.kind
                fields = ('inputs', 'accepted', 'rejected', 'filter_processed', 'published', 'publication_dropped')
                valid = valid and all(type(source_counts.get(k)) is int and source_counts[k] >= 0 for k in fields)
                if valid:
                    valid = (source_counts['inputs'] == source_counts['accepted'] + source_counts['rejected']
                        and source_counts['accepted'] == source_counts['published'] + source_counts['publication_dropped']
                        and source_counts['published'] <= source_counts['filter_processed'] <= source_counts['accepted'])
                if not valid:
                    self.issues.append('source_counter_contract_invalid')
                    upstream_counts = dict(status='invalid', value=source_counts)
                else:
                    upstream_counts = dict(status='supplied_fixture_counts' if self.kind == 'synthetic_fixture' else 'supplied_producer_counts_not_independent_truth',
                                           value=source_counts, exact_filter_replay_claimed=False)
            if self.budget and self.counts['observer_input_events'] != self.budget['warmup_pairs'] + self.budget['analysis_pairs']:
                self.issues.append('confirmed_input_budget_not_met')
            self.summary = dict(schema='rgbd_recording_summary_v1', source_kind=self.kind,
                counts=self.counts.copy(), transport_by_stream=self.transport_by_stream.copy(),
                all_observed_inputs_accounted=accounting, upstream_counts=upstream_counts,
                issues=sorted(set(self.issues)),
                observer_capture_complete=accounting and not self.issues,
                source_sequence_complete=unknown('complete producer inputs and initial SDK state not proven'),
                file_seal_status='closed_payload_requires_valid_SEALED_json', writer_stopped=True,
                queue_capacity=self.capacity, maximum_queued_pairs=self.max_queue,
                actual_wall_sec=time.monotonic() - self.started, write_wall_sec=self.write_seconds,
                confirmed_budget=self.budget, pending_proposal_30_plus_150_not_applied=True,
                unresolved_record_fields=sorted({k for f in self.written for k in f['unresolved_fields']}),
                live_producer_integration_verified=False,
                physical_accuracy_verified=False, exact_filter_replay_claimed=False,
                ROI_quality_or_error_based_selection=False)
            self.event('close', counts=self.counts.copy(), writer_stopped=True)
            self.ledger.close()
        self.top.write('summary.json', legacy.json_bytes(self.summary))
        self.top.write('frames_index.json', legacy.json_bytes(self.written))
        if self.counts['write_failed']:
            self.top.write('FAILED.json', legacy.json_bytes(dict(status='writer_failed_no_verified_seal', counts=self.counts)))
            raise RecordingError('writer failed; retained evidence, no SEALED.json')
        ledger = (self.root / 'events.jsonl').read_bytes()
        files = dict(self.frame_files, **self.top.files)
        files['events.jsonl'] = dict(bytes=len(ledger), sha256=digest(ledger))
        self.top.write('manifest.json', legacy.json_bytes(dict(schema='rgbd_recording_manifest_v1', files=files)))
        self.top.write('SEALED.json', legacy.json_bytes(dict(schema='rgbd_recording_seal_v1',
            manifest_sha256=self.top.files['manifest.json']['sha256'], writer_stopped=True,
            source_kind=self.kind, physical_accuracy_verified=False, exact_filter_replay_claimed=False)))
        verify_session(self.root)
        self.summary = dict(self.summary, file_seal_status='verified_closed')
        self.sealed = True
        return self.summary


def verify_session(folder):
    root = Path(folder)
    seal = json.loads((root / 'SEALED.json').read_text())
    data = (root / 'manifest.json').read_bytes()
    if not seal.get('writer_stopped') or digest(data) != seal['manifest_sha256']:
        raise RecordingError('manifest seal differs or writer not stopped')
    files = json.loads(data)['files']
    for name, expected in files.items():
        p = root / name
        if (Path(name).is_absolute() or '..' in Path(name).parts or
                any(q.is_symlink() for q in [p] + list(p.parents))):
            raise RecordingError('unsafe sealed file path')
        raw = p.read_bytes()
        if len(raw) != expected['bytes'] or digest(raw) != expected['sha256']:
            raise RecordingError('sealed file size/hash differs: ' + name)
    actual = {str(p.relative_to(root)) for p in root.rglob('*') if p.is_file()}
    if actual != set(files) | {'manifest.json', 'SEALED.json'}:
        raise RecordingError('unlisted or missing file in closed recording')
    summary = json.loads((root / 'summary.json').read_text())
    if summary['counts']['write_failed'] or not summary['all_observed_inputs_accounted']:
        raise RecordingError('writer/accounting failure')
    return dict(passed=True, files_verified=len(files), source_kind=seal['source_kind'],
                writer_stopped=True, physical_accuracy_verified=False, exact_filter_replay_claimed=False)
