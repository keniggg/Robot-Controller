"""In-memory ROS transport and recorded reception clock, for isolated replay only.

This is a transport test double, not a physics simulator. It never manufactures
MoveIt, driver or predictor success. Production task methods remain unmodified.
"""
import copy
import io
import os
from collections import defaultdict
from types import SimpleNamespace


class UnavailableBoundary(BaseException):
    pass


class SimulationShutdown(BaseException):
    """Explicit process-local cancellation, never a planning rejection/success."""


def parameter_tree(flat):
    root = {}
    for path, value in sorted(flat.items(), key=lambda item: item[0].count('/')):
        pieces = [p for p in path.split('/') if p]
        branch = root
        for part in pieces[:-1]:
            branch = branch.setdefault(part, {})
        if pieces:
            branch[pieces[-1]] = copy.deepcopy(value)
    return root


class ReplayTransport:
    def __init__(self, flat_parameters, now_ns):
        if os.environ.get('INTEGRATED_SANDBOX') != '1' or os.readlink('/proc/self/ns/net') == os.environ.get('INTEGRATED_HOST_NET_NS'):
            raise RuntimeError('replay transport requires kernel isolation')
        self.parameters = parameter_tree(flat_parameters)
        self.now_ns = int(now_ns)
        self.subscribers = defaultdict(list)
        self.services = {}
        self.publications = []
        self.logs = []
        self.timers = []
        self.calls = []
        self._saved = {}
        self._external_saved = []

    def get_param(self, name, *default):
        value = self.parameters
        try:
            for piece in name.strip('/').split('/'):
                if piece:
                    value = value[piece]
            return copy.deepcopy(value)
        except (KeyError, TypeError):
            if default:
                return copy.deepcopy(default[0])
            raise KeyError(name)

    def set_recorded_parameter(self, name, value):
        branch = self.parameters
        pieces = name.strip('/').split('/')
        for piece in pieces[:-1]:
            branch = branch.setdefault(piece, {})
        branch[pieces[-1]] = copy.deepcopy(value)

    def denied(self, *args, **kwargs):
        self.calls.append(dict(args=str(args), kwargs=str(kwargs), now_ns=self.now_ns))
        raise UnavailableBoundary('unrecorded service/action/timing boundary; no fabricated response')

    def install(self):
        import rospy
        self.rospy = rospy
        def patch(name, fn):
            self._saved[name] = getattr(rospy, name)
            setattr(rospy, name, fn)
        patch('get_param', self.get_param)
        patch('get_param_cached', self.get_param)
        patch('has_param', lambda name: self.get_param(name, None) is not None)
        patch('get_master', lambda: SimpleNamespace(getParam=lambda name: (1, 'recorded parameter snapshot', self.get_param(name))))
        import rosgraph.masterapi
        original_master = rosgraph.masterapi.Master
        def absent_service(name):
            raise rosgraph.masterapi.Error('no live master; transport service registry is process-local')
        rosgraph.masterapi.Master = lambda *a, **kw: SimpleNamespace(lookupService=absent_service)
        self._external_saved.append((rosgraph.masterapi, 'Master', original_master))
        patch('get_name', lambda: '/simulation_validation_task')
        patch('get_namespace', lambda: '/')
        patch('is_shutdown', lambda: False)
        patch('get_time', lambda: self.now_ns * 1e-9)
        patch('get_rostime', lambda: rospy.Time(self.now_ns // 10**9, self.now_ns % 10**9))
        patch('Publisher', self.publisher)
        patch('Subscriber', self.subscriber)
        patch('Service', self.service)
        patch('ServiceProxy', lambda *a, **kw: self.denied)
        patch('Timer', self.timer)
        for name in ('init_node', 'wait_for_service', 'wait_for_message', 'spin', 'sleep', 'set_param', 'delete_param'):
            patch(name, self.denied)
        for name in ('logdebug', 'loginfo', 'logwarn', 'logerr', 'logfatal', 'logdebug_throttle',
                     'loginfo_throttle', 'logwarn_throttle', 'logerr_throttle', 'logfatal_throttle'):
            patch(name, lambda *a, _level=name, **kw: self.logs.append(dict(level=_level, args=[str(x) for x in a], now_ns=self.now_ns)))
        rospy.rostime.set_rostime_initialized(True)
        self.advance(self.now_ns, run_timers=False)
        return self

    def close(self, *, restore=True):
        # A disposable physics process must retain its local adapters until
        # exit, even if a source-owned daemon outlives its bounded join.
        if not restore:
            return
        for name, original in self._saved.items():
            setattr(self.rospy, name, original)
        for owner, name, original in reversed(self._external_saved):
            setattr(owner, name, original)

    def bind_module_clocks(self):
        import sys
        import time
        proxy = SimpleNamespace(**{name: getattr(time, name) for name in dir(time) if not name.startswith('__')})
        proxy.time = lambda: self.now_ns * 1e-9
        proxy.time_ns = lambda: self.now_ns
        proxy.monotonic = lambda: self.now_ns * 1e-9
        proxy.monotonic_ns = lambda: self.now_ns
        proxy.perf_counter = proxy.monotonic
        proxy.perf_counter_ns = proxy.monotonic_ns
        proxy.sleep = self.denied
        for name, module in list(sys.modules.items()):
            if name.startswith(('alicia_grasp_modes.', 'alicia_flexible_grasp.', '_alicia_original_grasp_task', '_simulation_original_')):
                if getattr(module, 'time', None) is time:
                    self._external_saved.append((module, 'time', time))
                    module.time = proxy

    def advance(self, value, run_timers=True):
        value = int(value)
        if value < self.now_ns:
            raise ValueError('delivery clock cannot run backwards')
        # Timers execute at their scheduled transport ticks, never host wall time.
        while run_timers and self.timers and min(t['next_ns'] for t in self.timers) <= value:
            timer = min(self.timers, key=lambda t: t['next_ns'])
            self.now_ns = timer['next_ns']
            stamp = self.rospy.Time(self.now_ns // 10**9, self.now_ns % 10**9)
            self.rospy.rostime._set_rostime(stamp)
            timer['next_ns'] += timer['period_ns']
            timer['callback'](SimpleNamespace(current_real=stamp, current_expected=stamp,
                last_real=None, last_expected=None, last_duration=None))
        self.now_ns = value
        self.rospy.rostime._set_rostime(self.rospy.Time(value // 10**9, value % 10**9))

    def publisher(self, topic, message_type, *args, **kwargs):
        def publish(*values, **fields):
            message = values[0] if len(values) == 1 and isinstance(values[0], message_type) else message_type(*values, **fields)
            stream = io.BytesIO(); message.serialize(stream)
            self.publications.append(dict(topic=topic, type=message._type, bytes=stream.getvalue().hex(),
                                          delivery_ns=self.now_ns))
        return SimpleNamespace(publish=publish, unregister=lambda: None, get_num_connections=lambda: 0)

    def subscriber(self, topic, message_type, callback, *args, **kwargs):
        self.subscribers[topic].append(callback)
        return SimpleNamespace(unregister=lambda: None)

    def service(self, name, message_type, callback, *args, **kwargs):
        self.services[name] = callback
        return SimpleNamespace(shutdown=lambda *a: None)

    def timer(self, duration, callback, *args, **kwargs):
        row = dict(period_ns=duration.to_nsec(), next_ns=self.now_ns + duration.to_nsec(), callback=callback)
        if row['period_ns'] <= 0:
            raise ValueError('timer period invalid')
        self.timers.append(row)
        return SimpleNamespace(shutdown=lambda: self.timers.remove(row) if row in self.timers else None)

    def deliver(self, topic, message, delivery_ns):
        self.advance(delivery_ns)
        for callback in self.subscribers.get(topic, []):
            callback(message)
