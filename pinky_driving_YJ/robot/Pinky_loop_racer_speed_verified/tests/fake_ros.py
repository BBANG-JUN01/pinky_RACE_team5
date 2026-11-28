"""Minimal stand-in for rclpy and the message packages, for node-level tests on
machines without ROS 2 (CI, a PC without Jazzy). install() only registers the
fakes when the real rclpy cannot be imported, so on the robot the real one is
untouched. It records topic names, published messages and parameter values.
"""
import sys
import time
import types


class _Msg:
    _fields = {}

    def __init__(self, **kw):
        for k, v in self._fields.items():
            setattr(self, k, v() if callable(v) else v)
        for k, v in kw.items():
            setattr(self, k, v)


class Time(_Msg):
    _fields = {'sec': 0, 'nanosec': 0}


class Header(_Msg):
    _fields = {'stamp': Time, 'frame_id': ''}


class Vector3(_Msg):
    _fields = {'x': 0., 'y': 0., 'z': 0.}


class TwistMsg(_Msg):
    _fields = {'linear': Vector3, 'angular': Vector3}


class TwistStampedMsg(_Msg):
    _fields = {'header': Header, 'twist': TwistMsg}


def _simple(name, fields):
    return type(name, (_Msg,), {'_fields': fields})


class _Param:
    def __init__(self, value):
        self.value = value


class _Logger:
    def __init__(self):
        self.lines = []

    def _log(self, level, msg, **_kw):
        self.lines.append((level, msg))

    def info(self, msg, **kw): self._log('info', msg, **kw)
    def warn(self, msg, **kw): self._log('warn', msg, **kw)
    warning = warn
    def error(self, msg, **kw): self._log('error', msg, **kw)


class _Now:
    def __init__(self, t):
        self.nanoseconds = int(t * 1e9)

    def to_msg(self):
        return Time(sec=int(self.nanoseconds // 10**9), nanosec=int(self.nanoseconds % 10**9))


class _Clock:
    def now(self):
        return _Now(time.time())


class _Pub:
    def __init__(self, topic):
        self.topic = topic
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class Node:
    overrides = {}      # parameter overrides for the next nodes: {name: value}

    def __init__(self, name, context=None, **_kw):
        self._name = name
        self._ns = '/'
        self.publishers, self.subscriptions, self.services, self.timers = {}, {}, {}, []
        self._logger = _Logger()
        self._clock = _Clock()
        self.publisher_count = {}
        self.subscriber_count = {}

    def declare_parameter(self, name, value=None):
        return _Param(self.overrides.get(name, value))

    def get_parameter(self, name):
        return _Param(self.overrides.get(name))

    def create_publisher(self, kind, topic, qos):
        p = _Pub(topic)
        self.publishers[topic] = p
        return p

    def create_subscription(self, kind, topic, cb, qos):
        self.subscriptions[topic] = cb
        return cb

    def create_service(self, kind, name, cb):
        self.services[name] = cb

    def create_timer(self, period, cb, clock=None):
        self.timers.append((period, cb))

    def get_logger(self): return self._logger
    def get_clock(self): return self._clock
    def get_name(self): return self._name
    def get_namespace(self): return self._ns
    def resolve_topic_name(self, t): return t if t.startswith('/') else '/' + t
    def count_publishers(self, t): return self.publisher_count.get(t, 1)
    def count_subscribers(self, t): return self.subscriber_count.get(t, 1)
    def get_publishers_info_by_topic(self, t): return []
    def get_topic_names_and_types(self): return []
    def destroy_node(self): pass


INSTALLED = False


def install():
    """Register fake rclpy/msgs unless the real ones import. Returns True if fakes are used."""
    global INSTALLED
    if INSTALLED:
        return True                       # already installed by another test module
    try:
        import rclpy  # noqa: F401
        return False
    except ImportError:
        pass
    INSTALLED = True
    mods = {}

    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        mods[name] = m
        return m

    class SignalHandlerOptions:
        NO = 0

    class Policy:
        BEST_EFFORT = RELIABLE = TRANSIENT_LOCAL = VOLATILE = 0

    class QoSProfile:
        def __init__(self, **kw): self.__dict__.update(kw)

    mod('rclpy', init=lambda **k: None, spin=lambda n: None, try_shutdown=lambda **k: None, ok=lambda **k: True,
        create_node=lambda n: Node(n))
    mod('rclpy.node', Node=Node)
    mod('rclpy.signals', SignalHandlerOptions=SignalHandlerOptions)
    mod('rclpy.qos', QoSProfile=QoSProfile, ReliabilityPolicy=Policy, DurabilityPolicy=Policy,
        qos_profile_sensor_data=QoSProfile())
    mods['rclpy'].node = mods['rclpy.node']
    mods['rclpy'].qos = mods['rclpy.qos']
    mods['rclpy'].signals = mods['rclpy.signals']
    mod('sensor_msgs')
    mod('sensor_msgs.msg', LaserScan=_simple('LaserScan', {'header': Header, 'ranges': list, 'angle_min': 0.,
                                                           'angle_increment': 0., 'range_min': 0., 'range_max': 0.,
                                                           'time_increment': 0.}),
        Image=_simple('Image', {'header': Header, 'data': b'', 'encoding': '', 'height': 0, 'width': 0, 'step': 0}),
        CompressedImage=_simple('CompressedImage', {'header': Header, 'data': b'', 'format': ''}),
        CameraInfo=_simple('CameraInfo', {'k': list}))
    mod('nav_msgs')
    mod('nav_msgs.msg', Odometry=_simple('Odometry', {'header': Header}))
    mod('geometry_msgs')
    mod('geometry_msgs.msg', Twist=TwistMsg, TwistStamped=TwistStampedMsg,
        PoseStamped=_simple('PoseStamped', {'header': Header}))
    mod('std_msgs')
    mod('std_msgs.msg', String=_simple('String', {'data': ''}), Bool=_simple('Bool', {'data': False}),
        Empty=_simple('Empty', {}))
    mod('std_srvs')
    mod('std_srvs.srv', SetBool=_simple('SetBool', {}))
    sys.modules.update(mods)
    return True
