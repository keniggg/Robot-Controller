"""Supervised tactile acquisition page; hardware belongs to the ROS worker."""
import json
import threading
import time
import uuid

from PyQt5 import QtCore, QtWidgets
import rospy
from std_msgs.msg import String
from gui.theme import panel, metric_chip
from gui.widgets.tactile_array_view import TactileArrayView


class TactileCalibrationWidget(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self._alive = True
        self._lock = threading.Lock()
        self._latest = None
        self._received = 0.0
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(14, 14, 14, 14)
        frame, body = panel('电子皮肤标定 · 实时监测')
        layout.addWidget(frame)
        self.status = QtWidgets.QLabel('等待标定采集进程；未收到实时数据')
        self.status.setWordWrap(True)
        body.addWidget(self.status)
        self.path_label = QtWidgets.QLabel('记录目录：--')
        self.path_label.setWordWrap(True)
        self.path_label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        body.addWidget(self.path_label)
        self.mask_label = QtWidgets.QLabel('设备屏蔽：等待采集设置')
        self.mask_label.setWordWrap(True)
        body.addWidget(self.mask_label)
        arrays = QtWidgets.QHBoxLayout()
        self.chips, self.arrays = {}, {}
        for side, label in [('left', '左侧 · 地址 2'), ('right', '右侧 · 地址 1')]:
            column = QtWidgets.QVBoxLayout()
            self.chips[side] = metric_chip(label + ' · 等待数据')
            column.addWidget(self.chips[side])
            view = TactileArrayView()
            self.arrays[side] = view
            column.addWidget(view)
            arrays.addLayout(column)
        body.addLayout(arrays)
        hint = QtWidgets.QLabel('双侧使用厂家蓝图。上方为显示点号，下方为读数。'
                               '实物安装方向与逐通道位置待核对，颜色按各侧峰值缩放。')
        hint.setWordWrap(True)
        body.addWidget(hint)

        frame, controls = panel('分步采样与标定候选')
        layout.addWidget(frame)
        row = QtWidgets.QHBoxLayout()
        self.side = QtWidgets.QComboBox()
        self.side.addItem('左侧（地址 2）', 'left')
        self.side.addItem('右侧（地址 1）', 'right')
        row.addWidget(self.side)
        self.mode = QtWidgets.QComboBox()
        self.mode.addItem('设备标定输出（SDK 标称 mN）', 1)
        self.mode.addItem('设备 ADC（受屏蔽设置影响）', 0)
        row.addWidget(self.mode)
        self.mode_button = QtWidgets.QPushButton('切换所选侧输出模式')
        self.mode_button.clicked.connect(lambda: self.send('mode', mode=self.mode.currentData()))
        row.addWidget(self.mode_button)
        controls.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        self.role = QtWidgets.QComboBox()
        for label, value in [('空载 / 仅转接头基线', 'baseline'), ('已知载荷 · 训练', 'train'),
                             ('独立载荷 · 验证', 'validation'), ('卸载回零检查', 'unload')]:
            self.role.addItem(label, value)
        row.addWidget(self.role)
        row.addWidget(QtWidgets.QLabel('新增砝码质量 g'))
        self.mass = QtWidgets.QDoubleSpinBox()
        self.mass.setRange(0, 10000)
        self.mass.setDecimals(3)
        row.addWidget(self.mass)
        self.capture_button = QtWidgets.QPushButton('采集之后 5 秒')
        self.capture_button.clicked.connect(self.capture)
        row.addWidget(self.capture_button)
        self.fit_button = QtWidgets.QPushButton('拟合并导出候选')
        self.fit_button.clicked.connect(lambda: self.send('fit'))
        row.addWidget(self.fit_button)
        self.unit_button = QtWidgets.QPushButton('核对 SDK 力值单位')
        self.unit_button.setToolTip('设备标定输出模式下，用同侧同夹具基线和至少 2 级独立验证载荷比较整面净和。')
        self.unit_button.clicked.connect(lambda: self.send('compare_units'))
        row.addWidget(self.unit_button)
        controls.addLayout(row)
        self.fixture = QtWidgets.QLineEdit()
        self.fixture.setPlaceholderText('已知载荷时填写：转接头、接触位置、姿态和加载方式；基线应含同一转接头自重')
        controls.addWidget(self.fixture)
        self.confirm = QtWidgets.QCheckBox('已确认砝码全部载荷经转接头作用于有效皮肤，未碰硬边或由手扶承重')
        controls.addWidget(self.confirm)
        self.result = QtWidgets.QLabel('第一步：保持皮肤无接触，观察左右实时读数，再分别采集基线。')
        self.result.setWordWrap(True)
        controls.addWidget(self.result)
        note = QtWidgets.QLabel('候选使用同侧、同单位、同基线及同夹具数据；至少 3 级训练载荷。'
                                '独立验证误差另列，不自动判定通过。候选不写入固件，也不自动接入抓取控制。')
        note.setWordWrap(True)
        controls.addWidget(note)
        layout.addStretch(1)
        self._publisher = rospy.Publisher('/tactile/calibration/command', String, queue_size=4)
        self._subscriber = rospy.Subscriber('/tactile/calibration/status', String, self._receive, queue_size=1)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(150)
        self.destroyed.connect(lambda *_: self._shutdown_ros())
        self.set_enabled(False)

    def _receive(self, message):
        if not self._alive:
            return
        try:
            value = json.loads(message.data)
            with self._lock:
                self._latest, self._received = value, time.monotonic()
        except (ValueError, TypeError):
            return

    def set_enabled(self, value):
        for button in (self.mode_button, self.capture_button, self.fit_button, self.unit_button):
            button.setEnabled(value)

    def refresh(self):
        with self._lock:
            data, received = self._latest, self._received
        age = max(0.0, time.time() - data.get('time', 0)) if data else float('inf')
        if not data or time.monotonic() - received > 1.0 or age > 1.0:
            self.status.setText('实时数据已过期 / 尚未到达，请勿加载采样')
            self.mask_label.setText('设备屏蔽：等待新鲜采集设置')
            self.set_enabled(False)
            for side, chip in self.chips.items():
                chip.setText(('左侧' if side == 'left' else '右侧') + ' · 无新鲜数据')
            for view in self.arrays.values():
                view.clear()
            return
        good = all(data['sides'][side]['valid'] for side in ('left', 'right'))
        self.status.setText('%s | 实测 %.1f Hz | 数据年龄 %.0f ms | 累计读取异常 %d | 采样 %d 份' % (
            '双侧在线' if good else '存在无效侧别', data['hz'], age*1000, data['errors'], data['sample_count']))
        self.path_label.setText('记录目录：' + data['session'])
        mask = data.get('calibration_mask')
        if mask:
            self.mask_label.setText('左侧 AD 屏蔽：%s；本次采集原值：%s；%s' % (
                mask['current'], mask['original'],
                '退出采集时恢复原值' if mask['restore_pending'] else '设置与原值一致'))
        else:
            self.mask_label.setText('设备屏蔽：保留设备原值（未启用临时覆盖）')
        busy = bool(data.get('capture'))
        for side in ('left', 'right'):
            frame = data['sides'][side]
            view = self.arrays[side]
            if not frame['valid']:
                view.clear()
                self.chips[side].setText('读取无效：' + frame.get('error', '未知错误'))
                continue
            unit = 'ADC 计数' if frame['mode'] == 0 else 'SDK 标称 mN（比例待实测）'
            if not view.set_values(frame.get('values'), unit):
                good = False
                self.chips[side].setText('阵列无效：需要完整、有限的 60 点数据')
                continue
            point_label = '—' if view.peak_index is None else str(view.peak_index + 1)
            self.chips[side].setText('%s 总量 %.1f %s | 峰值 %.1f | 点位 %s' % (
                '左' if side == 'left' else '右', frame['total'], unit, frame['peak'], point_label))
        self.set_enabled(good and not busy and self._publisher.get_num_connections() > 0)
        if busy:
            c = data['capture']
            self.result.setText('正在采集 %s：%.1f / %d 秒，请保持当前状态' % (c['side'], c['elapsed_sec'], c['duration_sec']))
        elif data.get('last_result'):
            r = data['last_result']
            self.result.setText(('完成：' if r['ok'] else '未完成：') + r['message'])

    def send(self, action, **kwargs):
        with self._lock:
            data, received = self._latest, self._received
        if not data or time.monotonic()-received > 1.0 or time.time()-data.get('time', 0) > 1.0 or data.get('capture'):
            self.result.setText('当前数据无效或采样忙，请等待新鲜数据')
            return
        if not all(data['sides'][s]['valid'] for s in ('left', 'right')) or not self._publisher.get_num_connections():
            self.result.setText('采集连接无效，未发送命令')
            return
        request = dict(id=uuid.uuid4().hex, action=action, side=self.side.currentData(), **kwargs)
        self._publisher.publish(String(data=json.dumps(request, ensure_ascii=False)))
        self.result.setText('命令已发送，等待采集进程回执')

    def capture(self):
        role = self.role.currentData()
        if role in ('train', 'validation') and (not self.confirm.isChecked() or not self.fixture.text().strip() or self.mass.value() <= 0):
            self.result.setText('请填写已知砝码质量与夹具说明，并确认完整加载路径')
            return
        self.send('capture', role=role, mass_g=self.mass.value() if role in ('train', 'validation') else 0,
                  fixture=self.fixture.text(), load_path_confirmed=self.confirm.isChecked())

    def _shutdown_ros(self):
        if not self._alive:
            return
        self._alive = False
        try:
            self.timer.stop()
        except RuntimeError:
            pass
        self._subscriber.unregister()
        self._publisher.unregister()

    def closeEvent(self, event):
        self._shutdown_ros()
        super().closeEvent(event)
