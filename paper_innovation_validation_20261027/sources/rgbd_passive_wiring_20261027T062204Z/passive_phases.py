"""Passive phase accounting. A read error does not imply unfiltered input."""
import copy
import hashlib
import json
import threading
import time


def detached(value):
    return json.loads(json.dumps(value, sort_keys=True, allow_nan=False, default=str))


class PhaseJournal:
    def __init__(self, source_kind, instance_id, emit):
        self.kind, self.instance, self.emit = source_kind, instance_id, emit
        self.lock = threading.RLock()
        self.reads, self.sequence = {}, 0
        self.counts = dict(source_started=0, source_complete=0, source_rejected=0, source_errors=0,
            filter_entered_reads=0, filter_completed_reads=0, errors_after_filter_entry=0,
            errors_history_possible=0, publication_attempts=0, publication_completed=0,
            publication_failed=0, publication_dropped=0, context_received=0,
            observer_emitted=0, observer_dropped=0)

    def event(self, event, read_id=None, **fields):
        with self.lock:
            record = dict(schema='passive_phase_event_v2', source_kind=self.kind, instance_id=self.instance,
                event=event, read_id=read_id, monotonic_sec=time.monotonic(), **detached(fields))
            accepted = self.emit(record)
            self.counts['observer_emitted' if accepted is not False else 'observer_dropped'] += 1
            if accepted is False and read_id in self.reads:
                self.reads[read_id]['trace_complete'] = False
            return accepted

    def begin(self, owner):
        with self.lock:
            read_id = '%s:%d' % (self.instance, self.sequence)
            self.sequence += 1
            state = dict(read_id=read_id, source_index=self.counts['source_started'], owner_before=detached(owner),
                stages=[], filter_entered=False, filter_completed=False, history_update_possible=False,
                phase_at_failure=None, history_possible_at_failure=None, cleanup_resets=[], trace_complete=True)
            self.reads[read_id] = state
            self.counts['source_started'] += 1
            self.event('source_begin', read_id, owner=owner, source_index=state['source_index'])
            return read_id

    def stage(self, read_id, name, action, error=None, error_identity=None):
        with self.lock:
            state = self.reads[read_id]
            sdk_filter = name.startswith('depth_filter_') or name == 'stationary_temporal_process' or name.startswith('regional_temporal_process:')
            history = sdk_filter or name in ('stationary_scope', 'regional_stationary_depth', 'stationary_evidence')
            if action == 'enter':
                state['filter_entered'] |= sdk_filter
                state['history_update_possible'] |= history
            elif action == 'complete':
                state['filter_completed'] |= sdk_filter
            elif action == 'error' and state['phase_at_failure'] is None:
                state['phase_at_failure'] = name
                state['history_possible_at_failure'] = state['history_update_possible']
                state['primary_error_identity'] = error_identity
            state['stages'].append(dict(name=name, action=action, error=error))
            self.event('source_stage', read_id, name=name, action=action, error=error,
                       filter_entered=state['filter_entered'], history_update_possible=state['history_update_possible'])

    def reset(self, read_id, before, after, reason):
        with self.lock:
            record = dict(epoch_before=before, epoch_after=after, reason=reason)
            if read_id in self.reads:
                self.reads[read_id]['cleanup_resets'].append(record)
            self.event('history_reset', read_id, **record)

    def finish(self, read_id, diagnostic, error, owner_after):
        with self.lock:
            state = self.reads[read_id]
            outcome = 'read_error' if error is not None else ('complete' if diagnostic.get('result') == 'complete' else 'rejected')
            self.counts[{'complete':'source_complete','rejected':'source_rejected','read_error':'source_errors'}[outcome]] += 1
            self.counts['filter_entered_reads'] += int(state['filter_entered'])
            self.counts['filter_completed_reads'] += int(state['filter_completed'])
            if error is not None:
                self.counts['errors_after_filter_entry'] += int(state['filter_entered'])
                if state['history_possible_at_failure'] is None:
                    state['history_possible_at_failure'] = state['history_update_possible'] if state['trace_complete'] else None
                self.counts['errors_history_possible'] += int(state['history_possible_at_failure'] is True)
            terminal_cleanup_error=(error is not None and state.get('primary_error_identity') is not None
                                    and id(error)!=state['primary_error_identity'])
            terminal_history=state['history_possible_at_failure']
            if terminal_cleanup_error:
                terminal_history=state['history_update_possible'] or any(r['epoch_before']!=r['epoch_after'] for r in state['cleanup_resets'])
            result = dict(state, outcome=outcome, owner_after=detached(owner_after),
                diagnostic=detached(diagnostic), error=None if error is None else type(error).__name__+': '+str(error),
                filter_processed=(True if state['filter_completed'] else None if state['filter_entered'] else False) if state['trace_complete'] else None,
                filter_processed_meaning='True: at least one SDK filter stage completed; False: complete trace with no filter entered; null: entered but incomplete or trace lost. Not a whole-pipeline claim',
                history_may_have_updated_before_primary_error=state['history_possible_at_failure'],
                history_may_have_updated_before_error=terminal_history,
                terminal_error_differs_from_primary=terminal_cleanup_error,
                cleanup_is_not_proof_of_unfiltered_read=True)
            self.event('source_end', read_id, result=result)
            return result

    def publication(self, event, read_id=None, **fields):
        with self.lock:
            if event == 'publish_begin': self.counts['publication_attempts'] += 1
            elif event == 'publish_complete': self.counts['publication_completed'] += 1
            elif event == 'publish_failed': self.counts['publication_failed'] += 1
            elif event in ('publication_not_due','replaced_pending','dropped_expired','dropped_future',
                           'dropped_invalid_clock','dropped_on_failure','dropped_on_close','dropped_discarded',
                           'rejected_after_failure','rejected_after_close','rejected_busy','rejected_generation_change'):
                self.counts['publication_dropped'] += 1
            self.event(event, read_id, scope='publication_not_source_or_writer', **fields)

    def snapshot(self):
        with self.lock:
            return detached(dict(counts=self.counts, initial_filter_state='unknown',
                exact_replay_verified=False, physical_accuracy_verified=False))
