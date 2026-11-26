"""Explicit delayed virtual RGB-D delivery, with unchanged capture timestamps.

Slow simulation cannot meet a real-wall trailing-feedback wait by assumption.
Queue actual rendered packets until actual accepted feedback brackets capture.
This is a disclosed communication model, not source-time refresh or feedback.
"""
from collections import deque


class BracketedSensorDelivery:
    def __init__(self, emit, capacity=64):
        self.pending=deque();self.feedback=deque(maxlen=64)
        self.last_source=None;self.emit=emit;self.capacity=capacity

    def accept_feedback(self, stamp):
        stamp=int(stamp)
        if self.feedback and stamp<=self.feedback[-1]:
            raise ValueError('accepted feedback timestamp must advance')
        self.feedback.append(stamp)

    def offer(self, packet):
        if packet is None:return
        stamp=int(packet[1]['stamp_ns'])
        if stamp==self.last_source:return
        if self.last_source is not None and stamp<self.last_source:
            raise ValueError('camera capture timestamp reversed')
        if len(self.pending)>=self.capacity:
            raise RuntimeError('VIRTUAL_SENSOR_DELIVERY_QUEUE_OVERFLOW')
        self.pending.append(packet);self.last_source=stamp
        self.emit(dict(event='captured',source_stamp_ns=stamp))

    def ready(self, now_ns):
        ready=[]
        while self.pending and self.feedback:
            packet=self.pending[0];stamp=int(packet[1]['stamp_ns'])
            if stamp<self.feedback[0]:
                self.pending.popleft()
                self.emit(dict(event='unbracketable_initial_capture',source_stamp_ns=stamp,
                    first_accepted_feedback_ns=self.feedback[0],delivered=False))
                continue
            if stamp>self.feedback[-1]:break
            lo=max(s for s in self.feedback if s<=stamp)
            hi=min(s for s in self.feedback if s>=stamp)
            if not lo<=stamp<=hi<=now_ns:raise ValueError('future feedback/delivery timestamp')
            self.pending.popleft();ready.append(packet)
            self.emit(dict(event='delivered',source_stamp_ns=stamp,delivery_stamp_ns=int(now_ns),
                accepted_feedback_before_ns=lo,accepted_feedback_after_ns=hi,
                simulation_delay_sec=(now_ns-stamp)/1e9,source_timestamp_refreshed=False))
        return ready
