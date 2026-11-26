"""Bounded exact-stamp ingress. All evictions, duplicates and joins counted."""
from collections import OrderedDict
import json
import threading
from types import SimpleNamespace

from frames import ContractError, PLANES, legacy, upstream, stamp as frozen_stamp


class RGBBudgetWindow:
    """Only a confirmed budget may bound the first received RGB events.

    Completeness/quality never chooses replacements. Duplicate RGB events are
    retained as faults, and source indices survive out-of-order assembly.
    """
    def __init__(self, confirmed_total):
        if type(confirmed_total) is not int or not 1 <= confirmed_total <= 2000:
            raise ContractError('confirmed total required')
        self.total = confirmed_total
        self.received = 0
        self.indices = {}
        self.duplicate_events = 0

    def receive_rgb(self, stamp):
        if self.received >= self.total:
            return False
        if stamp in self.indices:
            self.duplicate_events += 1
        else:
            self.indices[stamp] = self.received
        self.received += 1
        return True

    def finished(self, resolved):
        return self.received == self.total and set(self.indices) <= set(resolved)


class ExactJoiner:
    def __init__(self, session, capacity=4, source_kind='live_observer', on_envelope=None):
        if type(capacity) is not int or not 1 <= capacity <= 16:
            raise ContractError('join capacity invalid')
        self.session, self.capacity, self.kind = session, capacity, source_kind
        self.pending = OrderedDict()
        self.lock = threading.RLock()
        self.active = True
        self.on_envelope = on_envelope
        self.resolved_stamps = set()

    def push(self, name, message):
        with self.lock:
            if not self.active:
                raise ContractError('joiner closed')
            self.session.note_transport(name)
            try:
                if name == 'metadata':
                    raw = message.data if hasattr(message, 'data') else message
                    if not isinstance(raw, str) or len(raw.encode()) > 1024**2:
                        raise ContractError('metadata size/type invalid')
                    value = json.loads(raw)
                    stamp = value['source_stamp_ns']
                elif name in PLANES:
                    stamp = message.header.stamp.to_nsec()
                    if len(message.data) > 16 * 1024**2:
                        raise ContractError('transport image exceeds bound')
                    value = SimpleNamespace(data=bytes(message.data), width=message.width, height=message.height,
                        step=message.step, encoding=message.encoding, is_bigendian=message.is_bigendian,
                        header=SimpleNamespace(stamp=frozen_stamp(stamp), seq=getattr(message.header, 'seq', 0),
                                               frame_id=message.header.frame_id))
                else:
                    raise ContractError('unknown plane stream')
                if type(stamp) is not int or stamp <= 0:
                    raise ContractError('transport stamp invalid')
            except Exception as exc:
                self.session.transport_issue('invalid_transport_message', stream=name, detail=str(exc))
                return False
            if stamp not in self.pending and len(self.pending) == self.capacity:
                old_stamp, old = self.pending.popitem(last=False)
                self.session.transport_issue('bounded_joiner_eviction', evicted=True, incomplete=True,
                    source_stamp_ns=old_stamp, present_streams=sorted(old))
            row = self.pending.setdefault(stamp, {})
            if name in row:
                self.session.transport_issue('duplicate_exact_stamp_stream', stream=name, source_stamp_ns=stamp)
                return False
            row[name] = value
            pair_bytes = sum(len(v.data) for k, v in row.items() if k != 'metadata')
            if pair_bytes > 16 * 1024**2:
                self.pending.pop(stamp)
                self.session.transport_issue('join_pair_byte_budget_exceeded', evicted=True, incomplete=True,
                    source_stamp_ns=stamp, pair_bytes=pair_bytes)
                return False
            if set(row) != set(PLANES) | {'metadata'}:
                return None
            self.pending.pop(stamp)
            self.resolved_stamps.add(stamp)
            metadata = row['metadata']
            try:
                images = {n: row[n] for n in upstream.PLANES}
                processed = {n: row[n] for n in ('rgb', 'depth_processed')}
                upstream.validate(metadata, images, processed, metadata['geometry_activation_stamp_ns'], legacy.image_array, stamp)
                for n, encoding in (('rgb', 'bgr8'), ('depth_processed', '16UC1')):
                    if row[n].encoding != encoding or row[n].header.frame_id != 'camera_link':
                        raise ContractError('processed message encoding/frame differs')
                envelope = dict(source_kind=self.kind, upstream_metadata=metadata,
                    arrays={n: legacy.image_array(row[n]) for n in PLANES},
                    owner_evidence=metadata.get('recording_owner_evidence'),
                    source_provenance={'transport': 'seven exact-stamp streams; no nearest-frame substitution'})
                if self.on_envelope:
                    self.on_envelope(envelope)
            except Exception as exc:
                self.session.transport_issue('same_pair_transport_validation_failed', incomplete=True,
                                             source_stamp_ns=stamp, detail=str(exc))
                return False
            return self.session.submit(envelope)

    def close(self, selected_stamps=None):
        with self.lock:
            if not self.active:
                return
            for stamp, row in self.pending.items():
                if selected_stamps is not None and stamp not in selected_stamps:
                    with self.session.lock:
                        self.session.event('outside_confirmed_input_interval', source_stamp_ns=stamp,
                                           present_streams=sorted(row))
                    continue
                self.session.transport_issue('incomplete_join_at_stop', incomplete=True,
                    source_stamp_ns=stamp, present_streams=sorted(row),
                    missing_streams=sorted((set(PLANES) | {'metadata'}) - set(row)))
            self.pending.clear()
            self.active = False
