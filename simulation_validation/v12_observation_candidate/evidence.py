"""Capture-only evidence and offline V1.2 accounting (integer nanoseconds)."""
import json
import os
from pathlib import Path

SECOND = 1_000_000_000
WARM = 2 * SECOND
WINDOW = 60 * SECOND
BIN = 10 * SECOND
READINESS = frozenset(('graph', 'recording', 'cuda', 'r5', 'release'))
FRAME = ('session_id', 'run_id', 'cycle', 'frame_index', 'sequence', 'stamp_ns', 'state_sha256')
FRAME_EVENTS = frozenset(('bind', 'state_ready', 'published', 'returned', 'validated', 'failed', 'ack'))
MAX_ROWS = 100_000


class EventBuffer:
    """One producing role; capacity fixed at creation. No IO in record()."""

    def __init__(self, capacity, *, clock=None):
        if type(capacity) is not int or not 0 <= capacity <= MAX_ROWS:
            raise ValueError('bounded evidence capacity required')
        self._rows = [None] * capacity
        self._used = 0
        self.overflow = 0
        self.invalid = 0
        self.clock = clock

    @property
    def records(self):
        return self._rows[:self._used]

    def record(self, kind, mono_ns, **fields):
        if self._used == len(self._rows):
            self.overflow += 1
            return False
        bounded = (isinstance(kind, str) and len(kind) <= 40
                   and type(mono_ns) is int and 0 <= mono_ns < 2**63
                   and len(fields) <= 24 and 'kind' not in fields and 'mono_ns' not in fields)
        if not bounded or any(
                len(k) > 48 or (v is not None and type(v) not in (int, str, bool))
                or (type(v) is str and len(v) > 2048) or (type(v) is int and abs(v) >= 2**63)
                for k, v in fields.items()):
            self.invalid += 1
            return False
        self._rows[self._used] = dict(kind=kind, mono_ns=mono_ns, **fields)
        self._used += 1
        return True


def seal(buffer, path, *, role=None):
    """Seal once off the hot path. Partial or missing seals cannot prove completeness."""
    path = Path(path)
    payload = dict(schema=1, role=role, count=buffer._used, capacity=len(buffer._rows),
                   overflow=buffer.overflow, invalid=buffer.invalid, clock=buffer.clock,
                   records=buffer.records)
    temporary = path.with_name('.' + path.name + '.partial')
    with temporary.open('x', encoding='utf-8') as stream:
        json.dump(payload, stream, ensure_ascii=False, separators=(',', ':'), allow_nan=False)
        stream.write('\n')
    # Never replace an earlier seal.
    os.link(temporary, path)
    temporary.unlink()


def load_seal(path, expected_role):
    with Path(path).open(encoding='utf-8') as stream:
        doc = json.load(stream)
    if (doc['schema'] != 1 or doc['role'] != expected_role or type(doc['count']) is not int
            or doc['count'] != len(doc['records']) or doc['count'] > doc['capacity']):
        raise ValueError('seal schema, role or count mismatch')
    result = EventBuffer(doc['capacity'], clock=doc.get('clock'))
    for row in doc['records']:
        row = dict(row)
        if not result.record(row.pop('kind'), row.pop('mono_ns'), **row):
            raise ValueError('malformed sealed record')
    for key in ('overflow', 'invalid'):
        if type(doc[key]) is not int or doc[key] < 0:
            raise ValueError('invalid diagnostics counter')
        setattr(result, key, doc[key])
    return result


def _frame_key(row):
    values = tuple(row.get(k) for k in FRAME)
    aid, run, cycle, index, sequence, stamp, digest = values
    if (not all(type(x) is str and x for x in (aid, run))
            or any(type(x) is not int or x < 0 for x in (cycle, index, sequence, stamp))
            or type(digest) is not str or len(digest) != 64
            or any(c not in '0123456789abcdef' for c in digest)):
        return None
    return values


def evaluate(*buffers):
    """Offline evidence classification, not a formal acceptance verdict."""
    gaps, failures = [], []
    records = sorted((r for b in buffers for r in b.records), key=lambda r: r['mono_ns'])
    issues = []
    if any(b.overflow for b in buffers):
        gaps.append('buffer_overflow')
    if any(b.invalid for b in buffers):
        gaps.append('invalid_event_record')
    traces = {(r.get('session_id'), r.get('run_id'), r.get('cycle', 0))
              for r in records if r['kind'] != 'broker_error'}
    single_round = len(traces) == 1 and all(s and r for s, r, _ in traces)
    if not single_round:
        gaps.append('round_identity_missing_or_mixed')
    checks, ready, ends, launches = {}, [], [], []
    slots, binds, unpublished, steps, frames, frame_keys = {}, {}, {}, {}, {}, {}
    original_failures, unbound_errors = [], []
    partial_failures = {}
    for row in records:
        kind = row['kind']
        if kind == 'ready_check':
            checks.setdefault(row.get('component'), []).append(row)
        elif kind == 'ready':
            ready.append(row)
        elif kind == 'launch':
            launches.append(row)
        elif kind == 'end':
            ends.append(row)
        elif kind in ('step', 'due', 'unpublished'):
            key = row.get('step' if kind == 'step' else 'slot_index')
            target = {'step': steps, 'due': slots, 'unpublished': unpublished}[kind]
            if type(key) is not int or key <= 0:
                gaps.append('invalid_' + kind)
            elif key in target:
                failures.append('duplicate_' + kind)
            else:
                target[key] = row
        elif kind in ('preflight_check', 'owner_capture_failed'):
            if kind == 'owner_capture_failed':
                original_failures.append(row)
                key = _frame_key(row)
                if key is None:
                    gaps.append('owner_failure_frame_identity_missing')
                else:
                    partial_failures[(key[0], key[1], key[2], key[3], key[4])] = row
        elif kind in FRAME_EVENTS:
            if kind == 'failed':
                original_failures.append(row)
            key = _frame_key(row)
            if key is None:
                if kind == 'failed' and all(row.get(k) is not None for k in FRAME[:5]):
                    partial_failures[tuple(row[k] for k in FRAME[:5])] = row
                elif kind != 'state_ready':
                    gaps.append('frame_identity_missing')
                continue
            if key[3] in frame_keys and frame_keys[key[3]] != key:
                failures.append('conflicting_frame_identity')
            frame_keys.setdefault(key[3], key)
            chain = frames.setdefault(key, {})
            if kind in chain:
                failures.append('duplicate_' + kind)
            else:
                chain[kind] = row
            if kind == 'bind':
                k = row.get('slot_index')
                if type(k) is not int or k <= 0:
                    gaps.append('bind_without_slot')
                elif k in binds:
                    failures.append('duplicate_slot_binding')
                else:
                    binds[k] = key
        elif kind == 'broker_error':
            unbound_errors.append(row)
        else:
            gaps.append('unknown_event_kind')
    if len(ready) != 1:
        gaps.append('ready_marker_missing_or_repeated')
    ready_ns = ready[0]['mono_ns'] if len(ready) == 1 else None
    ready_valid = ready_ns is not None
    if ready_ns is not None:
        for component in sorted(READINESS):
            prior = [r for r in checks.get(component, []) if r['mono_ns'] <= ready_ns]
            if not prior or not prior[-1].get('ok'):
                gaps.append('readiness_not_proven:' + component)
                ready_valid = False
    elif any(not r.get('ok') for c in checks.values() for r in c):
        failures.append('readiness_failed')
    if len(launches) > 1 or (launches and ready_ns is not None and launches[0]['mono_ns'] > ready_ns):
        gaps.append('launch_marker_invalid')
        ready_valid = False
    if len(ends) != 1:
        gaps.append('source_end_marker_missing_or_repeated')
    end = ends[0] if len(ends) == 1 else None
    if end:
        last = end.get('last_slot')
        if (type(last) is not int or last < 0 or len(slots) != last
                or (last and (min(slots) != 1 or max(slots) != last))
                or any(d['mono_ns'] > end['mono_ns'] for d in slots.values())):
            gaps.append('source_opportunity_gap')
    invalid_slots = set()
    for n, due in sorted(slots.items()):
        step = steps.get(due.get('step'))
        if (step is None or step.get('source_ns') != due.get('source_ns')
                or type(due.get('source_ns')) is not int or due['source_ns'] <= 0
                or step['mono_ns'] > due['mono_ns']):
            gaps.append('real_step_not_proven:' + str(n))
            invalid_slots.add(n)
        key = binds.get(n)
        if key:
            binding = frames[key]['bind']
            if (binding.get('step') != due.get('step') or binding['mono_ns'] < due['mono_ns']
                    or key[3] == 0 or key[2] != due.get('cycle', 0)):
                gaps.append('frame_slot_binding_invalid:' + str(n))
                invalid_slots.add(n)
    for n in set(binds) | set(unpublished):
        if n not in slots:
            gaps.append('slot_event_without_crossing:' + str(n))
    if any(key[3] and 'bind' not in ch for key, ch in frames.items()):
        gaps.append('unbound_live_frame')
    stamped = [binds[k][5] for k in sorted(binds)]
    if any(a >= b for a, b in zip(stamped, stamped[1:])):
        failures.append('out_of_order_source_stamp')

    def outcome(n):
        if n in unpublished:
            if n in binds and 'published' in frames[binds[n]]:
                return None, 'contradictory_publication', 'gap'
            return None, unpublished[n].get('reason') or 'not_published', 'fail'
        key = binds.get(n)
        if key is None:
            return None, 'opportunity_outcome_missing', 'gap'
        ch = frames[key]
        if 'failed' in ch:
            return None, ch['failed'].get('reason') or 'original_failure', 'fail'
        if key[:5] in partial_failures:
            return None, partial_failures[key[:5]].get('reason') or 'original_failure', 'fail'
        start, pub, ret, stop = (ch.get(k) for k in ('state_ready', 'published', 'returned', 'validated'))
        native_end = start.get('deadline_ns') if start else None
        original = start.get('capture_ns') if start else None
        if (not start or type(native_end) is not int or type(original) is not int
                or native_end - original != WARM or not original <= start['mono_ns'] < native_end):
            return None, 'original_2s_origin_or_state_bytes_missing', 'gap'
        if stop and stop['mono_ns'] >= native_end:
            return None, 'original_deadline_elapsed', 'fail'
        if not all((pub, ret, stop)):
            return None, 'publication_return_or_validation_missing', 'gap'
        if not (slots[n]['mono_ns'] <= original <= start['mono_ns'] <= pub['mono_ns']
                and start['mono_ns'] <= ret['mono_ns'] <= stop['mono_ns']
                and start['mono_ns'] <= stop['mono_ns']):
            return None, 'frame_event_causality', 'gap'
        for field in ('scene_sha256', 'model_sha256', 'pixels_sha256'):
            fingerprints = {r[field] for r in ch.values() if r.get(field) is not None}
            if len(fingerprints) > 1:
                return None, 'digest_mismatch:' + field, 'fail'
        epoch = start.get('epoch_ns')
        source = start.get('simulation_time_ns')
        if (epoch is not None or source is not None) and (
                type(epoch) is not int or source != slots[n]['source_ns'] or epoch + source != key[5]):
            return None, 'source_stamp_does_not_match_real_step', 'fail'
        if 'ack' in ch and ch['ack']['mono_ns'] < stop['mono_ns']:
            return None, 'ack_precedes_validation', 'gap'
        return (key[3], start['mono_ns'], stop['mono_ns']), None, None

    first = min(slots) if slots else None
    first_step = min(steps.values(), key=lambda r: r['step']) if steps else None
    t0 = None
    anchor_failure = None
    anchor_frame = None
    if first is None or first != 1:
        gaps.append('first_opportunity_missing')
    else:
        result, reason, cls = outcome(first)
        if cls == 'fail':
            anchor_failure = reason
            failures.append(reason)
        elif cls == 'gap':
            gaps.append('first_opportunity:' + reason)
        elif not first_step or first_step['step'] != 1:
            gaps.append('first_real_step_marker_missing')
        elif ready_ns is not None and first_step['mono_ns'] < ready_ns:
            anchor_failure = 'physics_before_readiness'
            failures.append(anchor_failure)
        elif not ready_valid or slots[first]['mono_ns'] < ready_ns:
            gaps.append('first_opportunity_not_after_readiness')
        elif single_round and first not in invalid_slots:
            anchor_frame, _, t0 = result

    expected, delivered, latency, ack = [], [], [], []
    window_end = t0 + WINDOW if t0 is not None else None
    if window_end is not None:
        if end is not None and end['mono_ns'] < window_end:
            failures.append(end.get('reason') or 'source_ended_before_window')
            if failures[-1] == 'completed':
                failures[-1] = 'source_ended_before_window'
        # A wire error within measurement cannot be treated as a successfully
        # drained frame; malformed events after the window are only provenance.
        failures.extend(r.get('reason') or 'broker_result_error'
                        for r in unbound_errors if ready_ns <= r['mono_ns'] <= window_end)
        for n in sorted(slots):
            if n == first or slots[n]['mono_ns'] >= window_end:
                continue
            result, reason, cls = outcome(n)
            k = binds.get(n)
            ch = frames[k] if k else {}
            expected.append(dict(slot_index=n, reason=reason, carry_in=slots[n]['mono_ns'] < t0,
                                 frame_index=k[3] if k else None, published='published' in ch,
                                 returned='returned' in ch, validated=result is not None))
            if cls == 'gap':
                gaps.append('slot_%d:%s' % (n, reason))
            elif cls == 'fail':
                failures.append('slot_%d:%s' % (n, reason))
        for n in sorted(binds):
            if n == first or n not in slots or slots[n]['mono_ns'] > window_end:
                continue
            result, _, _ = outcome(n)
            if result:
                f, a, z = result
                if t0 < z <= window_end:
                    delivered.append((f, z))
                if t0 <= a < window_end:
                    latency.append(dict(frame_index=f, latency_ns=z-a))
                if 'ack' in frames[binds[n]]:
                    ack.append(f)
    else:
        if end and end.get('reason') not in (None, 'completed'):
            failures.append(end['reason'])
        failures.extend(r.get('reason') or 'broker_result_error' for r in unbound_errors)
        # Preserve observed post-bootstrap obligations even if the window never opened.
        for n in sorted(slots):
            result, reason, _ = outcome(n)
            k = binds.get(n)
            ch = frames[k] if k else {}
            expected.append(dict(slot_index=n, reason=reason, carry_in=False,
                                 frame_index=k[3] if k else None, published='published' in ch,
                                 returned='returned' in ch, validated=result is not None))
    deliveries_in_order = sorted(delivered, key=lambda x: x[1])
    if [f for f, _ in delivered] != [f for f, _ in deliveries_in_order]:
        failures.append('out_of_order_validation')
    bins = [0] * 6
    for _, z in delivered:
        bins[(z - t0 - 1) // BIN] += 1
    issues.extend(dict.fromkeys(failures + gaps))
    status = 'failed' if failures else ('insufficient_evidence' if gaps or t0 is None else 'measured')
    return dict(status=status, t0_ns=t0, anchor_frame=anchor_frame, anchor_failure=anchor_failure,
                window_end_ns=window_end, issues=issues, evidence_gaps=list(dict.fromkeys(gaps)),
                original_failures=original_failures,
                source_termination=end.get('reason') if end else None,
                broker_errors=unbound_errors, expected_slots=expected,
                delivery_frames=[f for f, _ in delivered], delivery_bins=bins,
                latency_samples=latency, ack_frames=ack,
                ack_observations=[dict(frame_index=k[3], observed_ns=ch['ack']['mono_ns'])
                                  for k,ch in frames.items() if 'ack' in ch],
                maximum_delivery_gap_ns=max((b[1]-a[1] for a,b in zip(deliveries_in_order,
                                                              deliveries_in_order[1:])),default=None),
                launch_to_ready_ns=(ready_ns-launches[0]['mono_ns']
                                   if ready_ns is not None and len(launches)==1 else None),
                ready_to_anchor_ns=(t0-ready_ns if t0 is not None else None))
