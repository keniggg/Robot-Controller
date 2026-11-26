"""Offline-only pytest transport guard; fixtures may replace APIs with inert fakes."""
import socket


def forbidden(*args, **kwargs):
    raise AssertionError('offline handoff validation forbids ROS transport and socket connections')


def pytest_configure(config):
    socket.socket.connect = forbidden
    socket.socket.connect_ex = forbidden
    socket.create_connection = forbidden
    import rospy
    for name in ('init_node', 'Publisher', 'Subscriber', 'Service', 'ServiceProxy', 'Timer'):
        setattr(rospy, name, forbidden)
