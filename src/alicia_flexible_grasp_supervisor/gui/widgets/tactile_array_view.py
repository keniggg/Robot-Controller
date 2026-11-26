"""Manufacturer-relative 60-point tactile display, with no hardware interfaces."""
import math

from PyQt5 import QtCore, QtGui, QtWidgets


# Manufacturer's blue 13 × 8 schematic, used for both display panels.
# Its occupied cells define display slots, not surveyed channel coordinates.
BLUE_LAYOUT_ROWS = (
    (3, 4), (3, 4),
    (2, 3, 4, 5), (2, 3, 4, 5), (2, 3, 4, 5),
    (2, 3, 4, 5), (2, 3, 4, 5), (2, 3, 4, 5),
    (1, 2, 3, 4, 5, 6), (1, 2, 3, 4, 5, 6),
    tuple(range(8)), tuple(range(8)), (0, 1, 6, 7),
)
DISPLAY_COLS = 8


def point_positions():
    """Assign SDK indices in order to the occupied blue display slots."""
    return tuple((row, col) for row, cols in enumerate(BLUE_LAYOUT_ROWS) for col in cols)


class TactileArrayView(QtWidgets.QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.positions = point_positions()
        self.values = None
        self.unit = ''
        self.peak_index = None
        self.setMinimumSize(230, 370)
        self.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Preferred)
        self.setMouseTracking(True)

    def sizeHint(self):
        return QtCore.QSize(360, 400)

    def clear(self):
        if self.values is None:
            return
        self.values = None
        self.peak_index = None
        self.update()

    def set_values(self, values, unit):
        try:
            copied = tuple(float(v) for v in values)
            if len(copied) != 60 or not all(math.isfinite(v) and v >= 0 for v in copied):
                raise ValueError('Need 60 finite nonnegative values')
        except (TypeError, ValueError):
            self.clear()
            return False
        if self.values == copied and self.unit == unit:
            return True
        self.values, self.unit = copied, unit
        peak = max(copied)
        self.peak_index = copied.index(peak) if peak > 0 else None
        self.update()
        return True

    def _geometry(self):
        rows = len(BLUE_LAYOUT_ROWS)
        cell = max(1.0, min((self.width() - 16.0) / DISPLAY_COLS, (self.height() - 50.0) / rows))
        return cell, (self.width() - DISPLAY_COLS * cell) / 2, 26.0

    def point_rect(self, index):
        if not 0 <= index < 60:
            raise IndexError(index)
        cell, left, top = self._geometry()
        row, col = self.positions[index]
        return QtCore.QRectF(left + col * cell, top + row * cell, cell, cell)

    def point_at(self, position):
        point = QtCore.QPointF(position)
        for index in range(60):
            if self.point_rect(index).adjusted(1, 1, -1, -1).contains(point):
                return index
        return None

    def tooltip_text(self, index):
        value = '等待新鲜数据' if self.values is None else '%g %s' % (self.values[index], self.unit)
        return '显示点号 %d（SDK 索引 %d）\n%s' % (index + 1, index, value)

    def event(self, event):
        if event.type() == QtCore.QEvent.ToolTip:
            index = self.point_at(event.pos())
            if index is not None:
                QtWidgets.QToolTip.showText(event.globalPos(), self.tooltip_text(index), self)
            else:
                QtWidgets.QToolTip.hideText()
            return True
        return super().event(event)

    @staticmethod
    def _color(value, peak):
        t = min(1.0, max(0.0, value / max(1.0, peak)))
        low, middle, high = (13, 42, 68), (8, 143, 166), (232, 77, 61)
        a, b, fraction = (low, middle, t * 2) if t <= .5 else (middle, high, (t - .5) * 2)
        return QtGui.QColor(*(int(x + fraction * (y - x)) for x, y in zip(a, b)))

    def paintEvent(self, event):
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing, True)
        painter.fillRect(self.rect(), QtGui.QColor('#071020'))
        font = QtGui.QFont(self.font())
        font.setPixelSize(11)
        painter.setFont(font)
        painter.setPen(QtGui.QColor('#8eafc9'))
        painter.drawText(QtCore.QRectF(0, 0, self.width(), 23), QtCore.Qt.AlignCenter,
                         '指尖方向（厂家示意）')
        painter.drawText(QtCore.QRectF(0, self.height() - 21, self.width(), 20),
                         QtCore.Qt.AlignCenter, '根部方向（厂家示意）')
        cell, left, top = self._geometry()
        painter.setPen(QtGui.QPen(QtGui.QColor('#142337'), .7))
        painter.setBrush(QtCore.Qt.NoBrush)
        for row in range(len(BLUE_LAYOUT_ROWS)):
            for col in range(DISPLAY_COLS):
                painter.drawRect(QtCore.QRectF(left + col * cell, top + row * cell,
                                              cell, cell).adjusted(1, 1, -1, -1))
        peak = max(self.values) if self.values is not None else 1.0
        for index in range(60):
            rect = self.point_rect(index).adjusted(1, 1, -1, -1)
            color = self._color(self.values[index], peak) if self.values is not None else QtGui.QColor('#182b3d')
            painter.setBrush(color)
            painter.setPen(QtGui.QPen(QtGui.QColor('#ffd15c') if index == self.peak_index
                                     else QtGui.QColor('#3587ac'),
                                     1.8 if index == self.peak_index else .8))
            painter.drawRoundedRect(rect, 1.5, 1.5)
            id_rect = QtCore.QRectF(rect.left(), rect.top(), rect.width(), rect.height() * .40)
            value_rect = QtCore.QRectF(rect.left(), id_rect.bottom(), rect.width(), rect.height() * .60)
            id_font = QtGui.QFont(self.font())
            id_font.setPixelSize(max(7, min(10, int(cell * .30))))
            painter.setFont(id_font)
            painter.setPen(QtGui.QColor('#f9d77b'))
            painter.drawText(id_rect, QtCore.Qt.AlignCenter, str(index + 1))
            value_text = '—' if self.values is None else '%.0f' % self.values[index]
            value_font = QtGui.QFont(self.font())
            value_font.setBold(True)
            pixels = max(8, min(13, int(cell * .39)))
            value_font.setPixelSize(pixels)
            while QtGui.QFontMetricsF(value_font).horizontalAdvance(value_text) > rect.width() - 3 and pixels > 6:
                pixels -= 1
                value_font.setPixelSize(pixels)
            painter.setFont(value_font)
            painter.setPen(QtGui.QColor('#f3fbff') if self.values is not None else QtGui.QColor('#7591a8'))
            painter.drawText(value_rect, QtCore.Qt.AlignCenter, value_text)
