import threading
import time

from PyQt5 import QtWidgets, QtCore
import rospy
from alicia_flexible_grasp_supervisor.msg import TactileState
from gui.theme import metric_chip, panel
from gui.widgets.tactile_array_view import TactileArrayView


class TactileWidget(QtWidgets.QWidget):
    def __init__(self, topic='/tactile/state', *, show_arrays=True):
        super().__init__()
        self._alive = True
        self._subscriber = None
        self._lock = threading.Lock()
        self._pending = None
        self._received = None
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        frame, body = panel('电子皮肤力反馈')
        layout.addWidget(frame)

        metrics = QtWidgets.QGridLayout()
        metrics.setSpacing(8)
        self.total_chip = metric_chip('总量 --', accent=True)
        self.left_chip = metric_chip('左侧 --')
        self.right_chip = metric_chip('右侧 --')
        self.diff_chip = metric_chip('差值 --')
        self.contact_chip = metric_chip('接触 --')
        self.slip_chip = metric_chip('滑移 --')
        chips = [
            self.total_chip, self.left_chip, self.right_chip,
            self.diff_chip, self.contact_chip, self.slip_chip,
        ]
        for index, chip in enumerate(chips):
            metrics.addWidget(chip, index // 3, index % 3)
        body.addLayout(metrics)

        self.status = QtWidgets.QLabel('等待触觉数据 · SDK 标称 mN，比例待实测')
        self.status.setWordWrap(True)
        body.addWidget(self.status)
        self.arrays = {}
        if show_arrays:
            row = QtWidgets.QHBoxLayout()
            for side, label in (('left', '左侧'), ('right', '右侧')):
                column = QtWidgets.QVBoxLayout()
                column.addWidget(QtWidgets.QLabel(label))
                self.arrays[side] = TactileArrayView()
                column.addWidget(self.arrays[side])
                row.addLayout(column)
            body.addLayout(row)
            hint = QtWidgets.QLabel('厂家蓝图 · 显示点号对应 SDK 顺序，实物位置待核对。颜色按各侧峰值缩放。')
            hint.setWordWrap(True)
            body.addWidget(hint)

        self._subscriber = rospy.Subscriber(topic, TactileState, self._receive, queue_size=1)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(150)
        self.destroyed.connect(lambda *_: self._shutdown_ros())

    def _receive(self, msg):
        with self._lock:
            if self._alive:
                self._pending = msg
                self._received = time.monotonic()

    def refresh(self):
        with self._lock:
            if self._received is None:
                return
            msg, self._pending = self._pending, None
            expired = time.monotonic() - self._received > 1.0
            if expired:
                self._received = None
        if expired or msg is not None:
            self.update_state(None if expired else msg)

    def _shutdown_ros(self):
        with self._lock:
            if not self._alive:
                return
            self._alive = False
            self._pending = self._received = None
        try:
            self.timer.stop()
        except RuntimeError:
            pass
        if self._subscriber is not None:
            try:
                self._subscriber.unregister()
            except Exception:
                pass

    def closeEvent(self, event):
        self._shutdown_ros()
        super().closeEvent(event)

    def update_state(self, msg):
        valid = msg is not None and msg.valid
        self.total_chip.setText('总量 %.1f' % msg.total_grip_force_mn if valid else '总量 --')
        self.diff_chip.setText('差值 %.1f' % msg.force_diff_mn if valid else '差值 --')
        if valid:
            self.contact_chip.setText('接触 是' if msg.object_grasped else '接触 否')
            self.slip_chip.setText('滑移 是' if msg.slip_detected else '滑移 否')
        else:
            self.contact_chip.setText('接触 --')
            self.slip_chip.setText('滑移 --')
        rendered = 0
        for side, label, chip in (('left', '左侧', self.left_chip), ('right', '右侧', self.right_chip)):
            frame = getattr(msg, side) if valid else None
            frame_valid = frame is not None and frame.valid
            chip.setText(label + (' %.1f' % frame.total_force_mn if frame_valid else ' --'))
            if side in self.arrays:
                view = self.arrays[side]
                if frame_valid:
                    rendered += view.set_values(frame.values, 'SDK 标称 mN（比例待实测）')
                else:
                    view.clear()
        status = 'SDK 标称 mN，比例待实测'
        if not valid:
            status = '无有效触觉数据 · ' + status
        elif self.arrays and rendered < len(self.arrays):
            status = '仅完整有效的 60 点帧显示阵列 · ' + status
        self.status.setText(status)
