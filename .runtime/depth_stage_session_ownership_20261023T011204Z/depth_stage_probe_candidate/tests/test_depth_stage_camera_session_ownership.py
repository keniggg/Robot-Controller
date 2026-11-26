"""Offline process-ownership checks; all process and ROS operations are fakes."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest
from unittest.mock import Mock, patch


SESSION = Path(__file__).resolve().parents[2] / 'depth_stage_camera_session_20261022.py'
spec = importlib.util.spec_from_file_location('_depth_stage_session_ownership_test', SESSION)
session = importlib.util.module_from_spec(spec)
spec.loader.exec_module(session)


class OwnerChecks(unittest.TestCase):
    def setUp(self):
        self.owner = dict(pid=12345, start_ticks='67890', parent_pid=2468)

    def test_reparenting_keeps_the_same_owner_alive(self):
        current = dict(self.owner, parent_pid=1)
        with patch.object(session, 'identity', return_value=current):
            self.assertTrue(session.alive(self.owner))

    def test_pid_reuse_is_not_the_original_owner(self):
        current = dict(self.owner, start_ticks='67891')
        with patch.object(session, 'identity', return_value=current):
            self.assertFalse(session.alive(self.owner))

    def test_exited_or_zombie_owner_is_not_alive(self):
        for error in (FileNotFoundError('exited'), RuntimeError('process is zombie')):
            with self.subTest(error=type(error).__name__):
                with patch.object(session, 'identity', side_effect=error):
                    self.assertFalse(session.alive(self.owner))

    def test_stop_refuses_to_signal_reused_or_exited_pid(self):
        outcomes = (dict(self.owner, start_ticks='67891'), FileNotFoundError('exited'))
        for outcome in outcomes:
            with self.subTest(outcome=str(outcome)):
                values = {'side_effect': outcome} if isinstance(outcome, Exception) else {'return_value': outcome}
                with patch.object(session, 'identity', **values), patch.object(session.os, 'kill') as kill:
                    with self.assertRaisesRegex(RuntimeError, 'identity changed before stop'):
                        session.stop_camera(self.owner)
                    kill.assert_not_called()

    def test_stop_waits_for_reparented_owner_to_really_exit(self):
        calls = []
        exited = [False]
        def identity(pid):
            self.assertEqual(pid, self.owner['pid'])
            if exited[0]:
                raise FileNotFoundError('exited')
            return dict(self.owner, parent_pid=1)
        def sleep(seconds):
            calls.append(seconds)
            exited[0] = True
        with patch.object(session, 'identity', side_effect=identity), \
                patch.object(session.os, 'kill') as kill, \
                patch.object(session.time, 'monotonic', return_value=100.), \
                patch.object(session.time, 'sleep', side_effect=sleep):
            session.stop_camera(self.owner)
        kill.assert_called_once_with(self.owner['pid'], session.signal.SIGINT)
        self.assertEqual(calls, [.05])


class RegistrationChecks(unittest.TestCase):
    def setUp(self):
        class MasterError(Exception):
            pass
        self.master_error = MasterError
        self.rosgraph = patch.dict(sys.modules, {'rosgraph': SimpleNamespace(MasterError=MasterError)})
        self.rosgraph.start()
        self.addCleanup(self.rosgraph.stop)
        self.monitor = SimpleNamespace(master=SimpleNamespace(lookupNode=Mock(return_value='known-uri')),
            rospy=SimpleNamespace(get_name=lambda:'/offline-test'))

    def test_new_registration_is_rejected_without_contacting_it(self):
        self.monitor.master.lookupNode.return_value = 'new-owner-uri'
        with patch.object(session.xmlrpc.client, 'ServerProxy') as connect:
            with self.assertRaisesRegex(RuntimeError, 'unexpected camera registration'):
                session.require_camera_absent(self.monitor, {'known-uri'})
            connect.assert_not_called()

    def test_responding_known_registration_blocks_launch(self):
        proxy = SimpleNamespace(getPid=Mock(return_value=[1, 'alive', 12345]))
        with patch.object(session.xmlrpc.client, 'ServerProxy', return_value=proxy):
            with self.assertRaisesRegex(RuntimeError, 'registration still responds'):
                session.require_camera_absent(self.monitor, {'known-uri'})

    def test_absent_or_unresponsive_owned_registration_allows_launch(self):
        self.monitor.master.lookupNode.side_effect = self.master_error('absent')
        with patch.object(session.xmlrpc.client, 'ServerProxy') as connect:
            session.require_camera_absent(self.monitor, {'known-uri'})
            connect.assert_not_called()
        self.monitor.master.lookupNode.side_effect = None
        proxy = SimpleNamespace(getPid=Mock(side_effect=ConnectionRefusedError('exited')))
        with patch.object(session.xmlrpc.client, 'ServerProxy', return_value=proxy):
            session.require_camera_absent(self.monitor, {'known-uri'})

    def test_new_owner_blocks_the_first_launch_and_restoration(self):
        owner = dict(pid=12345, start_ticks='67890', parent_pid=2468)
        plan = dict(interpreter='/fake/python', old_camera=owner,
                    old_camera_uri='known-uri', configuration_contract='same')
        self.monitor.master.getParam = Mock(return_value={})
        events = []
        def absence_gate(monitor, known_uris):
            self.assertIs(monitor, self.monitor)
            self.assertEqual(known_uris, {'known-uri'})
            events.append('absence_gate')
            raise RuntimeError('unexpected camera registration appeared')
        with patch.object(session.subprocess, 'run', return_value=SimpleNamespace(returncode=0, stdout='', stderr='')), \
                patch.object(session, 'digest', return_value='fake-sha'), \
                patch.object(session, 'save'), \
                patch.object(session, 'validate_control', return_value={}), \
                patch.object(session, 'configuration_contract', return_value='same'), \
                patch.object(session, 'current_camera', return_value=owner), \
                patch.object(session, 'stop_camera', side_effect=lambda row:events.append('stop_old')), \
                patch.object(session, 'owned_unit_camera', return_value=None), \
                patch.object(session, 'stop_probe_unit'), \
                patch.object(session, 'alive', return_value=False), \
                patch.object(session, 'require_camera_absent', side_effect=absence_gate), \
                patch.object(session, 'launch') as launch:
            with self.assertRaisesRegex(RuntimeError, 'unexpected camera registration'):
                session.run_session(plan, self.monitor)
            launch.assert_not_called()
        self.assertEqual(events, ['stop_old', 'absence_gate', 'absence_gate'])


if __name__ == '__main__':
    unittest.main()
