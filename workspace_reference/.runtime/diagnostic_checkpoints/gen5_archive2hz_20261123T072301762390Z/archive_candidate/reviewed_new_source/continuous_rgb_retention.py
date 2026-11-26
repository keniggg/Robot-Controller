"""Retention of the optional continuous RGB archive. No camera or control dependencies."""
import json
import struct

RGB = '/bounded_wrist/paired_rgb'
PROVENANCE = '/bounded_wrist/pair_provenance'
INTERVAL_NS = 500_000_000


class ContinuousRgbRetention:
    def __init__(self):
        self.seen = set()
        self.selected = set()
        self.last_source = self.last_admitted = None
        self.skipped_source = self.skipped_clock = 0
        self.written_rgb = self.written_provenance = 0
        self.pending_provenance = set()

    def choose(self, source_ns, monotonic_ns):
        # Caller holds the original short pair-cache lock; each exact source is
        # counted once whichever of RGB / TF / quality arrived last.
        if source_ns in self.seen:
            return False
        self.seen.add(source_ns)
        if self.last_source is not None and source_ns-self.last_source < INTERVAL_NS:
            self.skipped_source += 1
            return False
        if self.last_admitted is not None and monotonic_ns-self.last_admitted < INTERVAL_NS:
            self.skipped_clock += 1
            return False
        self.selected.add(source_ns)
        self.last_source, self.last_admitted = source_ns, monotonic_ns
        return True

    def write_pair_member(self, topic, payload, write):
        # Only the existing single async writer uses this method. Match the
        # source inside the actual serialized Image/Header and String/JSON.
        if topic == RGB:
            secs,nsecs = struct.unpack_from('<II',payload,4)
            ns = 1_000_000_000*secs+nsecs
            if ns in self.pending_provenance:
                raise RuntimeError('duplicate pending RGB source')
            write()
            self.pending_provenance.add(ns)
            self.written_rgb += 1
        elif topic == PROVENANCE:
            size, = struct.unpack_from('<I',payload)
            if size != len(payload)-4:
                raise ValueError('invalid serialized pair provenance length')
            ns = json.loads(payload[4:])['source_stamp_ns']
            if ns not in self.pending_provenance:
                raise RuntimeError('pair provenance lacks successfully written matching RGB')
            write()
            self.pending_provenance.remove(ns)
            self.written_provenance += 1
        else:
            raise ValueError('unexpected continuous archive topic')

    def summary(self, writer_complete):
        n = len(self.selected)
        return dict(policy='first unique pose_ok exact RGB/quality/TF tuple, then >=500000000 ns in both source and host monotonic admission; no backfill',
                    applies_to=[RGB,PROVENANCE],full_continuous_rgb_saved=False,
                    eligible_unique=len(self.seen),selected=n,
                    skipped_insufficient_source_spacing_or_late=self.skipped_source,
                    skipped_insufficient_monotonic_spacing=self.skipped_clock,
                    written_rgb=self.written_rgb,written_provenance=self.written_provenance,
                    rgb_without_successful_provenance=sorted(self.pending_provenance),
                    archive_writer_complete=writer_complete,
                    complete=bool(writer_complete and len(self.seen)==n+self.skipped_source+self.skipped_clock
                                  and self.written_rgb==self.written_provenance==n and not self.pending_provenance))
