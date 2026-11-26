"""Optional socket-free scheduling of independent original ROS connections.

Each original subscriber node/topic/publisher connection retains FIFO order.
Callbacks for another connection need not wait for a blocked callback. No
header, bytes, caller, source clock, gate or service result is manufactured.
"""
from collections import defaultdict
import queue
import time

from .async_transport import AsyncTransport


class ConnectionTransport(AsyncTransport):
    MAX_CONNECTIONS = 256
    MAX_IN_FLIGHT = 4096

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.connection_delivery = False
        self.subscriber_metadata = {}
        self.connections = {}
        self.in_flight = 0
        self.peak_in_flight = 0
        self.slow_callbacks = []

    def subscriber(self, topic, message_type, callback, *args, **kwargs):
        resolved = self.resolve(topic)
        owner = getattr(self.owner, 'name', '/simulation_validation')
        with self.lock:
            before = tuple(self.subscribers[resolved])
            result = super().subscriber(topic, message_type, callback, *args, **kwargs)
            added = [fn for fn in self.subscribers[resolved] if fn not in before]
            if len(added) != 1:
                raise RuntimeError('connection subscriber identity is ambiguous')
            self.subscriber_metadata[added[0]] = (owner, getattr(callback, '__qualname__', type(callback).__name__))
        return result

    def start_async(self):
        if self.connection_delivery:
            raise RuntimeError('connection scheduler already active')
        self.connection_delivery = True
        super().start_async()

    def _consume(self, key, channel, metrics):
        while not self.stop_requested:
            entry = channel.get()
            if entry is None:
                channel.task_done()
                return
            cls, raw, publisher, published, callbacks = entry
            try:
                for callback in callbacks:
                    message = cls().deserialize(raw)
                    message._connection_header = dict(callerid=publisher)
                    begin = time.perf_counter_ns()
                    cpu = time.thread_time_ns()
                    source_begin = self.now_ns
                    try:
                        callback(message)
                    except Exception as exc:
                        self.delivery_errors.append(dict(topic=key[0], source_delivery_ns=published, error=repr(exc)))
                        raise
                    finally:
                        elapsed = time.perf_counter_ns()-begin
                        measured_cpu = time.thread_time_ns()-cpu
                        with self.lock:
                            metrics['callbacks'] += 1
                            metrics['callback_wall_ns'] += elapsed
                            metrics['callback_cpu_ns'] += measured_cpu
                            metrics['max_callback_wall_ns'] = max(metrics['max_callback_wall_ns'], elapsed)
                            metrics['max_delivery_age_ns'] = max(metrics['max_delivery_age_ns'], source_begin-published)
                            if elapsed >= 5_000_000:
                                self.slow_callbacks.append(dict(topic=key[0],publisher=key[1],subscriber=key[2],
                                    callback=self.subscriber_metadata[callback][1],published_source_ns=published,
                                    callback_start_source_ns=source_begin,callback_end_source_ns=self.now_ns,
                                    wall_ns=elapsed,thread_cpu_ns=measured_cpu))
                                self.slow_callbacks.sort(key=lambda row:row['wall_ns'],reverse=True)
                                del self.slow_callbacks[64:]
                with self.lock:
                    metrics['messages_completed'] += 1
            finally:
                with self.lock:
                    self.in_flight -= 1
                channel.task_done()

    def drain(self, limit=4096):
        # Original constructor/latch delivery remains synchronous before start.
        if not self.connection_delivery:
            return super().drain(limit)
        delivered = 0
        while True:
            with self.lock:
                if self.stop_requested:
                    return delivered
                if not self.pending or self.now_ns < self.pending[0][4]+self.minimum_delivery_delay_ns:
                    return delivered
                if delivered >= limit:
                    raise RuntimeError('INPROCESS_DELIVERY_BUDGET')
                topic, cls, raw, publisher, published = self.pending[0]
                groups = defaultdict(list)
                for callback in list(self.subscribers.get(topic, [])):
                    if callback not in self.subscriber_metadata:
                        raise RuntimeError('unbound original subscriber identity')
                    groups[self.subscriber_metadata[callback][0]].append(callback)
                new = [(topic,publisher,owner) for owner in groups if (topic,publisher,owner) not in self.connections]
                if len(self.connections)+len(new)>self.MAX_CONNECTIONS or self.in_flight+len(groups)>self.MAX_IN_FLIGHT:
                    raise RuntimeError('INPROCESS_CONNECTION_QUEUE_OVERFLOW')
                self.pending.popleft()
                for owner, callbacks in groups.items():
                    key = (topic,publisher,owner)
                    if key not in self.connections:
                        channel = queue.Queue(maxsize=self.MAX_IN_FLIGHT)
                        metrics = dict(topic=topic,publisher=publisher,subscriber=owner,messages_queued=0,
                            messages_completed=0,callbacks=0,callback_wall_ns=0,callback_cpu_ns=0,
                            max_callback_wall_ns=0,max_delivery_age_ns=0)
                        self.connections[key] = (channel,metrics)
                        self.launch('connection-%03d'%len(self.connections),
                            lambda key=key,channel=channel,metrics=metrics:self._consume(key,channel,metrics))
                    channel,metrics = self.connections[key]
                    self.in_flight += 1
                    self.peak_in_flight = max(self.peak_in_flight,self.in_flight)
                    metrics['messages_queued'] += 1
                    channel.put_nowait((cls,raw,publisher,published,tuple(callbacks)))
            delivered += 1

    def close(self, *, restore=True):
        # Stop admission before waking empty connection queues. A full queue
        # already has a wakeup; its consumer exits at the next loop boundary.
        # The sentinel is local shutdown, never a fabricated ROS message.
        with self.lock:
            self.stop_requested = True
            for channel, _ in self.connections.values():
                try:
                    channel.put_nowait(None)
                except queue.Full:
                    pass
        super().close(restore=restore)

    def delivery_report(self):
        with self.lock:
            return dict(policy='original_node_topic_publisher_connections',fifo_within_connection=True,
                queue_or_callback_messages_at_stop=self.in_flight,peak_in_flight=self.peak_in_flight,
                connections=[dict(values) for _,values in self.connections.values()],
                slow_callbacks=[dict(row) for row in self.slow_callbacks],
                source_clock_changed=False,message_bytes_changed=False,feedback_gate_changed=False)
