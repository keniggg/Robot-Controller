"""Verify manufacturer point IDs, gaps, and channel placement without ROS."""
import os
from pathlib import Path
import sys

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import pytest
from PyQt5 import QtCore, QtWidgets
from gui.widgets.tactile_array_view import TactileArrayView, point_positions


@pytest.fixture(scope='module')
def app():
    application = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    yield application


def test_schematic_has_every_point_once_at_manufacturer_anchors():
    points = point_positions()
    assert len(points) == len(set(points)) == 60
    assert points[:4] == ((0, 3), (0, 4), (1, 3), (1, 4))
    assert points[4] == (2, 2) and points[27] == (7, 5)
    assert points[28] == (8, 1) and points[39] == (9, 6)
    assert points[40] == (10, 0) and points[55] == (11, 7)
    assert points[56:] == ((12, 0), (12, 1), (12, 6), (12, 7))
    assert (0, 0) not in points and (12, 3) not in points


def test_each_cell_hit_tests_to_its_sdk_index_and_gaps_stay_empty(app):
    view = TactileArrayView()
    view.resize(400, 420)
    for index in range(60):
        assert view.point_at(view.point_rect(index).center()) == index
    cell, left, top = view._geometry()
    assert view.point_at(QtCore.QPointF(left + cell / 2, top + cell / 2)) is None
    view.close()


def test_values_are_copied_peak_uses_display_point_number_and_units(app):
    view = TactileArrayView()
    values = [0] * 60
    values[22] = 1234
    assert view.set_values(values, 'ADC')
    values[22] = 0
    assert view.values[22] == 1234 and view.peak_index == 22
    assert view.tooltip_text(22) == '显示点号 23（SDK 索引 22）\n1234 ADC'
    view.close()


@pytest.mark.parametrize('values', [[0]*59, [0]*61, [float('nan')]*60,
                                   [float('inf')]*60, [-1]*60])
def test_invalid_array_clears_last_valid_values(app, values):
    view = TactileArrayView()
    assert view.set_values([1]*60, 'ADC')
    assert not view.set_values(values, 'ADC')
    assert view.values is None and view.peak_index is None
    view.close()


def test_zero_stream_has_no_false_peak_and_sides_are_independent(app):
    left, right = TactileArrayView(), TactileArrayView()
    assert right.set_values([0]*60, 'ADC')
    assert left.set_values([100] + [0]*59, 'ADC')
    assert right.peak_index is None and right.values[0] == 0
    assert left.peak_index == 0 and left.values[0] == 100
    assert left.positions == right.positions == point_positions()
    left.close()
    right.close()
