import json
import os
from pathlib import Path
import sys
import time
from unittest import mock

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PyQt5 import QtWidgets
import rospy
from gui.widgets.tactile_calibration_widget import TactileCalibrationWidget


def test_stale_stream_and_missing_fixture_cannot_send_capture():
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    endpoint = mock.Mock()
    endpoint.get_num_connections.return_value = 1
    with mock.patch.object(rospy, 'Publisher', return_value=endpoint), mock.patch.object(rospy, 'Subscriber', return_value=endpoint):
        widget = TactileCalibrationWidget()
        widget.send('capture', role='baseline')
        endpoint.publish.assert_not_called()
        frame = dict(valid=True, mode=0, total=60, peak=1, max_index=0, values=[1]*60)
        data = dict(time=time.time()-10, hz=20, errors=0, sample_count=0, session='/record', sides={'left': frame, 'right': frame})
        widget._receive(mock.Mock(data=json.dumps(data)))
        widget.refresh()
        assert not widget.capture_button.isEnabled()
        widget.send('capture', role='baseline')
        endpoint.publish.assert_not_called()
        data['time'] = time.time()
        widget._receive(mock.Mock(data=json.dumps(data)))
        widget.refresh()
        assert widget.capture_button.isEnabled()
        assert widget.arrays['right'].values[59] == 1
        assert widget.arrays['right'].positions[59] == (12, 7)
        widget.role.setCurrentIndex(1)
        widget.mass.setValue(10)
        widget.capture()
        endpoint.publish.assert_not_called()
        widget.role.setCurrentIndex(0)
        widget.capture()
        endpoint.publish.assert_called_once()
        request = json.loads(endpoint.publish.call_args[0][0].data)
        assert request['action'] == 'capture' and request['role'] == 'baseline'
        widget.close()
        app.processEvents()


def test_blue_layout_keeps_both_channel_orders_and_stale_stream_clears_heatmap():
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    endpoint = mock.Mock()
    endpoint.get_num_connections.return_value = 1
    with mock.patch.object(rospy, 'Publisher', return_value=endpoint), mock.patch.object(rospy, 'Subscriber', return_value=endpoint):
        widget = TactileCalibrationWidget()
        values = list(range(60))
        values[22] = 2000
        frame = dict(valid=True, mode=0, total=sum(values), peak=2000, max_index=22, values=values)
        data = dict(time=time.time(), hz=20, errors=0, sample_count=0, session='/record',
                    sides={'left': frame, 'right': frame})
        widget._receive(mock.Mock(data=json.dumps(data)))
        widget.refresh()
        assert widget.arrays['left'].peak_index == 22
        assert '点位 23' in widget.chips['left'].text()
        for view in widget.arrays.values():
            assert view.positions[56:] == ((12, 0), (12, 1), (12, 6), (12, 7))
            assert view.values == tuple(map(float, values))
        widget.unit_button.click()
        request = json.loads(endpoint.publish.call_args[0][0].data)
        assert request['action'] == 'compare_units'
        data['time'] = time.time() - 10
        widget._receive(mock.Mock(data=json.dumps(data)))
        widget.refresh()
        assert widget.arrays['left'].values is None
        assert widget.arrays['right'].values is None
        assert not widget.capture_button.isEnabled()
        widget.close()
        app.processEvents()


def test_temporary_mask_status_is_visible_and_stale_status_not_presented_as_current():
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    endpoint = mock.Mock()
    endpoint.get_num_connections.return_value = 1
    with mock.patch.object(rospy, 'Publisher', return_value=endpoint), mock.patch.object(rospy, 'Subscriber', return_value=endpoint):
        widget = TactileCalibrationWidget()
        frame = dict(valid=True, mode=0, total=60, peak=1, max_index=0, values=[1]*60)
        data = dict(time=time.time(), hz=20, errors=0, sample_count=0, session='/record',
                    sides={'left': frame, 'right': frame},
                    calibration_mask=dict(current=0, original=100, restore_pending=True))
        widget._receive(mock.Mock(data=json.dumps(data)))
        widget.refresh()
        assert '左侧 AD 屏蔽：0' in widget.mask_label.text()
        assert '100' in widget.mask_label.text() and '退出采集时恢复' in widget.mask_label.text()
        data['time'] = time.time()-10
        widget._receive(mock.Mock(data=json.dumps(data)))
        widget.refresh()
        assert '等待新鲜' in widget.mask_label.text()
        endpoint.publish.assert_not_called()
        widget.close()
        app.processEvents()
