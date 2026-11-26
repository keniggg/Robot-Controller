"""RGB capture page. Subscribes to the existing camera; owns no hardware."""
from concurrent.futures import ThreadPoolExecutor
import threading
import time

import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from gui.image_capture_store import DEFAULT_CAPTURE_ROOT, ImageCaptureStore
from gui.theme import metric_chip, panel


class ImageCaptureWidget(QtWidgets.QWidget):
    save_finished = QtCore.pyqtSignal(object, str)

    def __init__(self, color_topic, output_root=None, parent=None):
        super().__init__(parent)
        self.setObjectName('ImageCapturePage')
        self.topic = color_topic
        self.store = ImageCaptureStore(output_root if output_root is not None else rospy.get_param(
            '/gui/image_capture_root', DEFAULT_CAPTURE_ROOT))
        self.max_frame_age = max(0.1, float(rospy.get_param(
            '/gui/image_capture_max_frame_age_sec', 2.0)))
        self.bridge = CvBridge()
        self._lock = threading.Lock()
        self._subscriber = None
        self._subscription_active = False
        self._closed = False
        self._mailbox = None
        self._rgb = None
        self._frame_time = 0.0
        self._pixmap = None
        self._folder = None
        self._saving = False
        self._executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='rgb-capture-save')
        self._build_ui()
        self.save_finished.connect(self._on_save_finished)
        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._refresh_frame)
        hz = min(30.0, max(1.0, float(rospy.get_param('/gui/camera_display_hz', 20.0))))
        self._timer.setInterval(round(1000.0 / hz))
        self.destroyed.connect(lambda *_: self._shutdown())
        app = QtWidgets.QApplication.instance()
        if app is not None:
            app.aboutToQuit.connect(self._shutdown)
        self._refresh_folder()

    def _build_ui(self):
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(14, 14, 14, 14)
        layout.setSpacing(12)
        frame, body = panel('图像采集', '输入物体名称，点击按钮保存当前 RGB 原图。')
        layout.addWidget(frame, 1)

        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel('物体名称'))
        self.object_name = QtWidgets.QLineEdit()
        self.object_name.setObjectName('CaptureObjectName')
        self.object_name.setPlaceholderText('例如：纸盒、杯子、苹果')
        self.object_name.setClearButtonEnabled(True)
        self.object_name.textChanged.connect(self._refresh_folder)
        row.addWidget(self.object_name, 1)
        self.count_label = metric_chip('当前采集数量：0 张', accent=True)
        row.addWidget(self.count_label)
        self.capture_button = QtWidgets.QPushButton('采集图像')
        self.capture_button.setObjectName('PrimaryButton')
        self.capture_button.setMinimumSize(140, 40)
        self.capture_button.clicked.connect(self.capture_image)
        row.addWidget(self.capture_button)
        body.addLayout(row)

        self.path_label = QtWidgets.QLabel()
        self.path_label.setTextFormat(QtCore.Qt.PlainText)
        self.path_label.setWordWrap(True)
        self.path_label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        body.addWidget(self.path_label)
        self.next_label = QtWidgets.QLabel('下一张：001.png')
        body.addWidget(self.next_label)

        self.preview = QtWidgets.QLabel('等待实时 RGB 彩色图像…')
        self.preview.setObjectName('CameraFrame')
        self.preview.setAlignment(QtCore.Qt.AlignCenter)
        self.preview.setMinimumSize(320, 240)
        self.preview.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Ignored)
        body.addWidget(self.preview, 1)
        self.stream_status = QtWidgets.QLabel('RGB 图像流：%s' % self.topic)
        self.stream_status.setWordWrap(True)
        self.stream_status.setTextFormat(QtCore.Qt.PlainText)
        body.addWidget(self.stream_status)
        self.save_status = QtWidgets.QLabel('请输入物体名称；新目录从 001 开始，已有目录继续编号。')
        self.save_status.setWordWrap(True)
        self.save_status.setTextFormat(QtCore.Qt.PlainText)
        self.save_status.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        body.addWidget(self.save_status)

    def _refresh_folder(self, *_args):
        self._folder = None
        try:
            self._folder = self.store.folder(self.object_name.text())
        except (ValueError, OSError) as exc:
            self.path_label.setText('保存根目录：%s' % self.store.root)
            self.count_label.setText('当前采集数量：0 张')
            self.next_label.setText('下一张：001.png')
            self.save_status.setText(str(exc))
        else:
            self.path_label.setText('保存目录：%s' % self._folder.directory)
            self.count_label.setText('当前采集数量：%d 张' % self._folder.count)
            self.next_label.setText('下一张：%s' % self._folder.next_filename)
            if not self._saving:
                self.save_status.setText('点击“采集图像”保存原始分辨率 PNG。')
        self._update_capture_enabled()

    def _image_callback(self, msg):
        with self._lock:
            if self._subscription_active and not self._closed:
                # Keep only the newest message; no queued per-frame Qt signals.
                self._mailbox = (msg, time.monotonic())

    def _refresh_frame(self):
        with self._lock:
            pending, self._mailbox = self._mailbox, None
        if pending is not None and not self._closed:
            msg, received = pending
            try:
                rgb = np.ascontiguousarray(self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8'))
                height, width, _ = rgb.shape
                qimage = QtGui.QImage(rgb.data, width, height, rgb.strides[0], QtGui.QImage.Format_RGB888)
                self._pixmap = QtGui.QPixmap.fromImage(qimage.copy())
                self._rgb = rgb.copy()
                self._frame_time = received
                self.stream_status.setText('RGB %d × %d | %s' % (width, height, self.topic))
                self._render_preview()
            except Exception as exc:
                self._rgb = None
                self.stream_status.setText('RGB 图像转换失败：%s' % exc)
        if self._rgb is not None and not self._frame_is_fresh():
            self.stream_status.setText('RGB 图像流已超时，等待新画面…')
        self._update_capture_enabled()

    def _frame_is_fresh(self):
        return self._rgb is not None and time.monotonic() - self._frame_time <= self.max_frame_age

    def _update_capture_enabled(self):
        self.capture_button.setEnabled(bool(
            self._folder is not None and self._frame_is_fresh()
            and not self._saving and not self._closed and self.isVisible()))

    def capture_image(self):
        if self._saving or self._closed:
            return
        if not self.isVisible() or not self._frame_is_fresh():
            self.save_status.setText('尚未收到有效的实时 RGB 图像，请等待画面更新。')
            self._update_capture_enabled()
            return
        self._refresh_folder()
        if self._folder is None:
            return
        name, rgb = self._folder.name, self._rgb.copy()
        self._saving = True
        self.capture_button.setText('正在保存…')
        self.save_status.setText('正在保存到：%s' % self._folder.directory)
        self._update_capture_enabled()
        future = self._executor.submit(self.store.save_rgb, name, rgb)
        future.add_done_callback(self._save_done)

    def _save_done(self, future):
        try:
            result, error = future.result(), ''
        except Exception as exc:
            result, error = None, str(exc)
        try:
            if not self._closed:
                self.save_finished.emit(result, error)
        except RuntimeError:
            pass  # The window may have been destroyed while the write finished.

    def _on_save_finished(self, result, error):
        if self._closed:
            return
        self._saving = False
        self.capture_button.setText('采集图像')
        # The user may have selected a different object while saving.
        self._refresh_folder()
        if error:
            self.save_status.setText('保存失败：%s' % error)
        else:
            self.save_status.setText('已保存：%s' % result.path)

    def _render_preview(self):
        if self._pixmap is not None:
            self.preview.setPixmap(self._pixmap.scaled(
                self.preview.size(), QtCore.Qt.KeepAspectRatio, QtCore.Qt.FastTransformation))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._render_preview()

    def showEvent(self, event):
        super().showEvent(event)
        if self._closed:
            return
        self._refresh_folder()
        with self._lock:
            self._subscription_active = True
        try:
            self._subscriber = rospy.Subscriber(
                self.topic, Image, self._image_callback,
                queue_size=1, buff_size=2**24, tcp_nodelay=True)
        except Exception as exc:
            with self._lock:
                self._subscription_active = False
            self.stream_status.setText('RGB 订阅失败：%s' % exc)
        self._timer.start()

    def _stop_stream(self, update_ui=True):
        try:
            self._timer.stop()
        except RuntimeError:
            pass
        with self._lock:
            self._subscription_active = False
            self._mailbox = None
        subscriber, self._subscriber = self._subscriber, None
        if subscriber is not None:
            try:
                subscriber.unregister()
            except Exception:
                pass
        self._rgb = None
        self._pixmap = None
        if update_ui:
            self.preview.clear()
            self.preview.setText('等待实时 RGB 彩色图像…')
            self.stream_status.setText('RGB 图像流：%s' % self.topic)
            self._update_capture_enabled()

    def hideEvent(self, event):
        self._stop_stream()
        super().hideEvent(event)

    def _shutdown(self):
        if self._closed:
            return
        self._closed = True
        self._stop_stream(update_ui=False)
        self._executor.shutdown(wait=False)

    def closeEvent(self, event):
        self._shutdown()
        super().closeEvent(event)
