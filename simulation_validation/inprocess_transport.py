"""Bounded process-local ROS message/service transport; no ROS master.

Registered production callbacks execute unchanged. Unknown services fail closed.
Source stamps and payloads are copied through ROS serialization, never refreshed.
This is transport infrastructure, not evidence that planning or execution passed.
"""
from collections import deque
from contextlib import contextmanager
import io
import hashlib
import sys
import threading
import time
from types import SimpleNamespace

from .transport import ReplayTransport, UnavailableBoundary, SimulationShutdown


class InProcessTransport(ReplayTransport):
    def __init__(self, parameters, now_ns):
        super().__init__(parameters, now_ns)
        self.pending = deque()
        self.minimum_delivery_delay_ns = 0
        self.latched = {}
        self.service_types = {}
        self.owner = threading.local()
        self.owner.name = '/simulation_validation'
        self.owner.remaps = {}
        self.shutdown_callbacks = []
        self.delivery_errors = []
        self.topic_classes = {}
        self.lock = threading.RLock()
        self.stop_requested = False
        self.publications = deque(maxlen=2048)
        self.publication_count = 0
        self.unavailable_services=[]

    def bind_module_clocks(self):
        # Physics/source time is explicit; computational measurements always
        # use the real performance clock. Include both original node loaders.
        proxy=SimpleNamespace(**{n:getattr(time,n) for n in dir(time) if not n.startswith('__')})
        proxy.time=lambda:self.now_ns/1e9
        proxy.time_ns=lambda:self.now_ns
        proxy.monotonic=lambda:self.now_ns/1e9
        proxy.monotonic_ns=lambda:self.now_ns
        proxy.sleep=self.denied
        for name,module in list(sys.modules.items()):
            if name.startswith(('alicia_grasp_modes.','alicia_flexible_grasp.',
                                '_alicia_original_','_simulation_original_')) and getattr(module,'time',None) is time:
                self._external_saved.append((module,'time',time));module.time=proxy

    @contextmanager
    def node(self, name, remaps=None):
        before = (getattr(self.owner, 'name', '/simulation_validation'),
                  getattr(self.owner, 'remaps', {}))
        self.owner.name, self.owner.remaps = name, dict(remaps or {})
        try:
            yield
        finally:
            self.owner.name, self.owner.remaps = before

    def resolve(self, name):
        if name.startswith('~'):
            name = getattr(self.owner, 'name', '/simulation_validation')+'/'+name[1:]
        if not name.startswith('/'):
            name = '/'+name
        return getattr(self.owner, 'remaps', {}).get(name, name)

    def get_param(self, name, *default):
        return super().get_param(self.resolve(name), *default)

    def install(self):
        super().install()
        import rosgraph.masterapi
        original_master=rosgraph.masterapi.Master
        def lookup(name):
            name=self.resolve(name)
            if name not in self.services:
                raise rosgraph.masterapi.Error('no registered process-local service: '+name)
            return 'inprocess://'+name
        rosgraph.masterapi.Master=lambda *a,**kw:SimpleNamespace(lookupService=lookup)
        self._external_saved.append((rosgraph.masterapi,'Master',original_master))
        def patch(name, fn):
            if name not in self._saved:
                self._saved[name] = getattr(self.rospy, name)
            setattr(self.rospy, name, fn)
        patch('get_name', lambda: getattr(self.owner, 'name', '/simulation_validation'))
        patch('is_shutdown', lambda: self.stop_requested)
        patch('on_shutdown', self.shutdown_callbacks.append)
        patch('ServiceProxy', self.service_proxy)
        patch('wait_for_service', self.wait_for_service)
        patch('set_param', self.set_parameter)
        # Real ROS node identity belongs to its process, including source-owned
        # worker threads. Here several original nodes share one isolated
        # process, so inherit their transport identity at Thread construction.
        original_thread_init=threading.Thread.__init__
        def scoped_thread_init(thread,*args,**kwargs):
            owner=getattr(self.owner,'name','/simulation_validation')
            remaps=dict(getattr(self.owner,'remaps',{}))
            target=kwargs.get('target',args[1] if len(args)>1 else None)
            if target is not None:
                def scoped_target(*a,**kw):
                    with self.node(owner,remaps):return target(*a,**kw)
                if 'target' in kwargs:kwargs=dict(kwargs,target=scoped_target)
                else:
                    args=list(args);args[1]=scoped_target
            original_thread_init(thread,*args,**kwargs)
        threading.Thread.__init__=scoped_thread_init
        self._external_saved.append((threading.Thread,'__init__',original_thread_init))
        return self

    def set_parameter(self, name, value):
        name = self.resolve(name)
        # Only runtime ownership/phase values written by the original nodes.
        allowed = ('/grasp_mode/', '/grasp/near_field_active', '/grasp/near_field_phase')
        endpoint_sample = name == '/grasp_6d/runtime_execution_error'
        parts = name.split('/')
        execution_ledger = (len(parts) == 4 and parts[:2] == ['', 'supervisor']
            and parts[2] in ('contact_pregrasp_executions', 'pregrasp_compensation_episodes',
                            'observation_compensation_episodes', 'observe_return_episodes')
            and len(parts[3]) == 64 and all(c in '0123456789abcdef' for c in parts[3]))
        if execution_ledger and (getattr(self.owner, 'name', None) != '/motion_gateway'
                or type(value) is not dict or value.get('state') != 'consumed_before_submission'):
            raise UnavailableBoundary('source gateway execution ledger write required: '+name)
        if not name.startswith(allowed) and not endpoint_sample and not execution_ledger:
            raise UnavailableBoundary('unimplemented process-local parameter write: '+name)
        self.set_recorded_parameter(name, value)
        if endpoint_sample or execution_ledger:
            # Original task measurement, consumed by the original near-field
            # uncertainty calculation, or original gateway consumption marker.
            # No prefill, replacement value, reset or fabricated action result.
            self.logs.append(dict(kind='runtime_parameter_write',name=name,
                value=self.get_param(name),now_ns=self.now_ns,
                writer=getattr(self.owner,'name','/simulation_validation')))

    def publisher(self, topic, message_type, *args, **kwargs):
        topic = self.resolve(topic)
        owner = getattr(self.owner, 'name', '/simulation_validation')
        latch = bool(kwargs.get('latch', False))
        self.topic_classes[topic] = message_type
        def publish(*values, **fields):
            message = values[0] if len(values)==1 and isinstance(values[0], message_type) else message_type(*values, **fields)
            stream = io.BytesIO(); message.serialize(stream); raw = stream.getvalue()
            with self.lock:
                if len(self.pending) >= 4096:
                    raise RuntimeError('INPROCESS_MESSAGE_QUEUE_OVERFLOW')
                entry = (topic, message_type, raw, owner, self.now_ns)
                self.pending.append(entry)
                if latch:
                    self.latched[topic] = entry
                self.publication_count += 1
                self.publications.append(dict(topic=topic, type=message._type,
                    bytes=raw.hex() if len(raw)<=32768 else None,
                    payload_sha256=hashlib.sha256(raw).hexdigest(),payload_bytes=len(raw),
                    delivery_ns=self.now_ns, publisher=owner))
        return SimpleNamespace(publish=publish, unregister=lambda: None,
            get_num_connections=lambda: len(self.subscribers.get(topic, [])))

    def subscriber(self, topic, message_type, callback, *args, **kwargs):
        topic = self.resolve(topic)
        owner = getattr(self.owner, 'name', '/simulation_validation')
        remaps = dict(getattr(self.owner, 'remaps', {}))
        callback_args = kwargs.get('callback_args')
        def invoke(message):
            with self.node(owner, remaps):
                return callback(message) if callback_args is None else callback(message, callback_args)
        self.subscribers[topic].append(invoke)
        if topic in self.latched:
            _, cls, raw, publisher, stamp = self.latched[topic]
            message = cls().deserialize(raw)
            message._connection_header = dict(callerid=publisher)
            invoke(message)
        def unregister():
            if invoke in self.subscribers[topic]:self.subscribers[topic].remove(invoke)
        return SimpleNamespace(unregister=unregister, get_num_connections=lambda: int(topic in self.topic_classes))

    def service(self, name, service_type, callback, *args, **kwargs):
        name = self.resolve(name)
        if name in self.services:
            raise ValueError('duplicate process-local service: '+name)
        owner = getattr(self.owner, 'name', '/simulation_validation')
        remaps = dict(getattr(self.owner, 'remaps', {}))
        def invoke(request):
            with self.node(owner, remaps):return callback(request)
        self.services[name] = invoke
        self.service_types[name] = service_type
        return SimpleNamespace(shutdown=lambda *a: self.services.pop(name, None))

    def wait_for_service(self, name, timeout=None):
        if self.stop_requested:
            raise SimulationShutdown('process-local service transport stopped')
        name = self.resolve(name)
        if name not in self.services:
            self.unavailable_services.append(dict(service=name,source_clock_ns=self.now_ns,
                requested_timeout_sec=timeout,scope='process-local registry; no ROS master'))
            # Production catches ROSException for optional discovery. A
            # BaseException instead kills its worker and changes that logic.
            # This reports genuine absence; it never fabricates a reply.
            raise self.rospy.ROSException('no implemented process-local service: '+name)

    def service_proxy(self, name, service_type, *args, **kwargs):
        name = self.resolve(name)
        def call(*values, **fields):
            caller=getattr(self.owner,'name','/simulation_validation')
            self.calls.append(dict(service=name, source_clock_ns=self.now_ns,
                registered=name in self.services,callerid=caller))
            self.wait_for_service(name)
            if self.service_types[name]._md5sum != service_type._md5sum:
                raise RuntimeError('process-local service MD5 mismatch: '+name)
            request_type = service_type._request_class
            request = values[0] if len(values)==1 and isinstance(values[0],request_type) else request_type(*values,**fields)
            # ROS serializes at the boundary. The caller cannot mutate in-flight input.
            stream=io.BytesIO();request.serialize(stream)
            delivered=request_type().deserialize(stream.getvalue())
            # Transport-owned caller provenance never comes from a request's
            # user-supplied attributes or a privileged hardcoded node name.
            delivered._connection_header=dict(callerid=caller)
            response=self.services[name](delivered)
            if not isinstance(response,service_type._response_class):
                raise TypeError('registered callback returned wrong response: '+name)
            stream=io.BytesIO();response.serialize(stream)
            return service_type._response_class().deserialize(stream.getvalue())
        call.wait_for_service=lambda timeout=None:self.wait_for_service(name,timeout)
        call.close=lambda:None
        return call

    def drain(self, limit=4096):
        delivered=0
        while True:
            with self.lock:
                if not self.pending:break
                if self.now_ns < self.pending[0][4]+self.minimum_delivery_delay_ns:break
                if delivered >= limit:raise RuntimeError('INPROCESS_DELIVERY_BUDGET')
                topic, cls, raw, owner, stamp = self.pending.popleft()
            for callback in list(self.subscribers.get(topic, [])):
                message=cls().deserialize(raw)
                message._connection_header=dict(callerid=owner)
                try:callback(message)
                except Exception as exc:
                    self.delivery_errors.append(dict(topic=topic,source_delivery_ns=stamp,error=repr(exc)))
                    raise
            delivered+=1
        return delivered

    def timer(self, duration, callback, *args, **kwargs):
        owner=getattr(self.owner,'name','/simulation_validation')
        remaps=dict(getattr(self.owner,'remaps',{}))
        def invoke(event):
            with self.node(owner,remaps):callback(event)
        return super().timer(duration,invoke,*args,**kwargs)

    def close(self, *, restore=True):
        self.stop_requested=True
        try:
            for callback in reversed(self.shutdown_callbacks):callback()
        finally:
            super().close(restore=restore)
