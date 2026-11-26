import os
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import cv2
import numpy as np
from PyQt5 import QtCore, QtTest, QtWidgets
from sensor_msgs.msg import Image

from gui.widgets.image_capture_widget import ImageCaptureWidget


class InertSubscriber:
    def __init__(self):
        self.unregistered = False

    def unregister(self):
        self.unregistered = True


class ImageCaptureWidgetTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(['image-capture-test'])

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='image-capture-widget-')
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name) / 'captures'
        self.subscribers = []

        def subscribe(*_args, **_kwargs):
            endpoint = InertSubscriber()
            self.subscribers.append(endpoint)
            return endpoint

        self.param_patch = mock.patch('rospy.get_param', side_effect=lambda _key, default=None: default)
        self.sub_patch = mock.patch('rospy.Subscriber', side_effect=subscribe)
        self.param_patch.start()
        self.sub_mock = self.sub_patch.start()
        self.addCleanup(self.param_patch.stop)
        self.addCleanup(self.sub_patch.stop)
        self.widget = ImageCaptureWidget('/fixture/rgb', self.root)
        self.widget.resize(1000, 680)
        self.widget.show()
        self.app.processEvents()
        self.widget._timer.stop()

    def tearDown(self):
        self.widget.close()
        self.widget._executor.shutdown(wait=True)
        self.widget.deleteLater()
        QtCore.QCoreApplication.sendPostedEvents(None, QtCore.QEvent.DeferredDelete)
        self.app.processEvents()

    def feed_frame(self, red=219):
        msg = Image()
        msg.height, msg.width, msg.encoding = 37, 61, 'rgb8'
        msg.step = msg.width * 3
        rgb = np.full((msg.height, msg.width, 3), (red, 79, 17), np.uint8)
        msg.data = rgb.tobytes()
        self.widget._image_callback(msg)
        self.widget._refresh_frame()
        return rgb

    def wait_for_save(self):
        deadline = time.monotonic() + 5.0
        while self.widget._saving and time.monotonic() < deadline:
            self.app.processEvents()
            QtTest.QTest.qWait(5)
        self.assertFalse(self.widget._saving, 'background save did not finish')

    def test_real_ros_rgb_message_previews_and_button_saves_original_pixels(self):
        self.widget.object_name.setText('红色杯子')
        self.assertFalse(self.widget.capture_button.isEnabled())
        rgb = self.feed_frame()
        self.assertFalse(self.widget.preview.pixmap().isNull())
        self.assertTrue(self.widget.capture_button.isEnabled())
        QtTest.QTest.mouseClick(self.widget.capture_button, QtCore.Qt.LeftButton)
        self.wait_for_save()
        path = self.root / '红色杯子' / '001.png'
        recovered = cv2.cvtColor(cv2.imread(str(path)), cv2.COLOR_BGR2RGB)
        np.testing.assert_array_equal(recovered, rgb)
        self.assertEqual(self.widget.count_label.text(), '当前采集数量：1 张')
        self.assertEqual(self.widget.next_label.text(), '下一张：002.png')
        self.assertIn(str(path), self.widget.save_status.text())

    def test_object_switch_resets_new_folder_and_resumes_existing_folder(self):
        self.feed_frame()
        for name in ('物体 A', '物体 B', '物体 A'):
            self.widget.object_name.setText(name)
            self.widget.capture_image()
            self.wait_for_save()
        self.assertEqual(self.widget.count_label.text(), '当前采集数量：2 张')
        self.assertEqual(self.widget.next_label.text(), '下一张：003.png')
        self.assertTrue((self.root / '物体 B' / '001.png').is_file())

    def test_changing_name_during_save_keeps_the_clicked_target_and_current_count(self):
        self.feed_frame()
        self.widget.object_name.setText('A')
        entered, release = threading.Event(), threading.Event()
        original_save = self.widget.store.save_rgb

        def delayed_save(*args):
            entered.set()
            if not release.wait(5.0):
                raise RuntimeError('test did not release writer')
            return original_save(*args)

        with mock.patch.object(self.widget.store, 'save_rgb', side_effect=delayed_save):
            self.widget.capture_image()
            self.assertTrue(entered.wait(2.0))
            self.assertFalse(self.widget.capture_button.isEnabled())
            self.widget.object_name.setText('B')
            self.assertEqual(self.widget.count_label.text(), '当前采集数量：0 张')
            self.widget.capture_image()  # A pending save must not queue another.
            release.set()
            self.wait_for_save()
        self.assertTrue((self.root / 'A' / '001.png').is_file())
        self.assertFalse((self.root / 'B').exists())
        self.assertEqual(self.widget.count_label.text(), '当前采集数量：0 张')
        self.assertEqual(self.widget.next_label.text(), '下一张：001.png')

    def test_empty_invalid_missing_stale_and_hidden_frames_cannot_be_saved(self):
        self.widget.object_name.setText('A')
        self.widget.capture_image()
        self.assertFalse(self.root.exists())
        self.feed_frame()
        for name in ('', '../outside'):
            self.widget.object_name.setText(name)
            self.widget.capture_image()
            self.assertFalse(self.widget.capture_button.isEnabled())
        self.widget.object_name.setText('A')
        self.widget._frame_time -= self.widget.max_frame_age + 1.0
        self.widget._refresh_frame()
        self.widget.capture_image()
        self.assertFalse(self.widget.capture_button.isEnabled())
        self.assertIn('超时', self.widget.stream_status.text())
        self.feed_frame()
        self.widget.hide()
        self.widget.capture_image()
        self.assertFalse(self.root.exists())

    def test_single_rgb_subscription_stops_when_hidden_and_needs_new_frame_when_shown(self):
        self.assertEqual(self.sub_mock.call_count, 1)
        self.assertEqual(self.sub_mock.call_args[0][0], '/fixture/rgb')
        self.widget.object_name.setText('A')
        self.feed_frame()
        self.widget.hide()
        self.assertTrue(self.subscribers[0].unregistered)
        self.feed_frame()  # Simulates an old subscriber callback after hide.
        self.assertIsNone(self.widget._rgb)
        self.widget.show()
        self.app.processEvents()
        self.widget._timer.stop()
        self.assertEqual(self.sub_mock.call_count, 2)
        self.assertFalse(self.widget.capture_button.isEnabled())
        self.feed_frame()
        self.assertTrue(self.widget.capture_button.isEnabled())

    def test_frame_mailbox_keeps_only_latest_message(self):
        first, latest = Image(), Image()
        self.widget._image_callback(first)
        self.widget._image_callback(latest)
        self.assertIs(self.widget._mailbox[0], latest)

    def test_save_failure_does_not_increase_count_and_can_retry(self):
        self.widget.object_name.setText('A')
        self.feed_frame()
        with mock.patch.object(self.widget.store, 'save_rgb', side_effect=OSError('disk full')):
            self.widget.capture_image()
            self.wait_for_save()
        self.assertIn('保存失败', self.widget.save_status.text())
        self.assertEqual(self.widget.count_label.text(), '当前采集数量：0 张')
        self.assertTrue(self.widget.capture_button.isEnabled())
        self.widget.capture_image()
        self.wait_for_save()
        self.assertTrue((self.root / 'A' / '001.png').is_file())


if __name__ == '__main__':
    unittest.main()
