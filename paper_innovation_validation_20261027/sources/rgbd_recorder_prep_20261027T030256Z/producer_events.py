"""Record producer-supplied decisions; never decide validity or run filtering.

This is an offline-testable hook boundary. No production owner hook is installed.
It accepts rejected/error reads too, avoiding inference of inputs from outputs.
"""
import json
from frames import ContractError, SOURCE_KINDS, clone, digest


class ProducerJournal:
    def __init__(self, source_kind, owner_id, epoch, max_events=10000):
        if source_kind not in SOURCE_KINDS or not isinstance(owner_id, str) or not owner_id or type(epoch) is not int or epoch < 0:
            raise ContractError('explicit producer kind/owner/epoch required')
        if type(max_events) is not int or max_events <= 0:
            raise ContractError('producer journal bound invalid')
        self.kind, self.owner, self.epoch, self.maximum = source_kind, owner_id, epoch, max_events
        self.events, self.ids, self.sequence_gaps, self.capture_ids = [], set(), [], set()
        self.closed = False

    def observe(self, event):
        if self.closed:
            raise ContractError('producer journal closed')
        if len(self.events) >= self.maximum:
            raise ContractError('producer journal full; stop explicitly, never silently evict')
        e = clone(event)
        if e.get('source_kind') != self.kind or e.get('owner_id') != self.owner or e.get('epoch') != self.epoch:
            raise ContractError('producer event owner/epoch/provenance mismatch')
        seq, read_id = e.get('input_seq'), e.get('read_id')
        if type(seq) is not int or seq < 0 or not isinstance(read_id, str) or not read_id or read_id in self.ids:
            raise ContractError('producer read ID or sequence invalid/duplicate')
        if self.events and seq <= self.events[-1]['input_seq']:
            raise ContractError('producer read sequence not increasing')
        outcome, publication = e.get('outcome'), e.get('publication_outcome')
        if outcome not in ('accepted', 'rejected', 'read_error') or type(e.get('filter_processed')) is not bool:
            raise ContractError('producer decision fields invalid')
        if outcome == 'accepted':
            if (not isinstance(e.get('capture_id'), str) or len(e['capture_id']) != 64
                    or any(c not in '0123456789abcdef' for c in e['capture_id']) or publication not in ('published', 'dropped')):
                raise ContractError('accepted producer read missing capture/publication identity')
            if publication == 'published' and not e['filter_processed']:
                raise ContractError('published read cannot lack a completed processing stage')
            if e['capture_id'] in self.capture_ids:
                raise ContractError('accepted capture_id already recorded')
        elif publication != 'not_applicable' or e['filter_processed']:
            raise ContractError('rejected/error read cannot claim filtering/publication')
        if self.events and seq != self.events[-1]['input_seq']+1:
            self.sequence_gaps.append({'previous': self.events[-1]['input_seq'], 'current': seq})
        self.ids.add(read_id)
        if outcome == 'accepted': self.capture_ids.add(e['capture_id'])
        self.events.append(e)

    def finish(self):
        self.closed = True
        counts = dict(source_kind=self.kind, owner_id=self.owner, epoch=self.epoch,
            inputs=len(self.events), accepted=sum(e['outcome']=='accepted' for e in self.events),
            rejected=sum(e['outcome']!='accepted' for e in self.events),
            read_errors=sum(e['outcome']=='read_error' for e in self.events),
            filter_processed=sum(e['filter_processed'] for e in self.events),
            published=sum(e['publication_outcome']=='published' for e in self.events),
            publication_dropped=sum(e['publication_outcome']=='dropped' for e in self.events),
            sequence_gaps=clone(self.sequence_gaps),
            event_bytes_sha256=digest(json.dumps(self.events, sort_keys=True, separators=(',', ':')).encode()),
            first_input_seq=self.events[0]['input_seq'] if self.events else None,
            last_input_seq=self.events[-1]['input_seq'] if self.events else None,
            first_sequence_is_not_proof_of_initial_filter_state=True,
            complete_input_pixels_saved=None, precise_filter_replay_verified=False,
            physical_accuracy_verified=False, scope='caller-supplied producer decisions; no sensor or algorithm queries')
        return dict(events=clone(self.events), counts=counts)
