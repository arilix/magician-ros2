"""Panels of the monitor window."""
import math
import time

from PyQt5 import QtCore, QtGui, QtWidgets

from . import theme
from .formulas import formulas_html
from .kinematics import ArmParams, J3_ABSOLUTE, J3_RELATIVE
from .model import LIMIT_PRESETS
from .numfmt import fmt

JOINT_TEXT = (('J1', 'Base'), ('J2', 'Rear arm'), ('J3', 'Forearm'), ('J4', 'Servo tool'))
TCP_TEXT = (('X', 'mm'), ('Y', 'mm'), ('Z', 'mm'), ('r', '°'))
J3_MODES = {
    J3_RELATIVE: 'Relative — J3 = θ3 − J2 (URDF, /joint_states)',
    J3_ABSOLUTE: 'Absolute — from horizontal (Dobot API, /dobot_joint_states)',
}
LEFT_CENTER = QtCore.Qt.AlignLeft | QtCore.Qt.AlignVCenter
RIGHT_CENTER = QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter


def mono_font(size):
    font = QtGui.QFont('DejaVu Sans Mono')
    font.setStyleHint(QtGui.QFont.Monospace)
    font.setPointSizeF(size)
    return font


def _label(text='', align=LEFT_CENTER, colour=None, mono=None, size=None):
    """Rich-text label. The application style sheet overrides QFont, so the font is set through a style sheet too."""
    label = QtWidgets.QLabel(text)
    label.setTextFormat(QtCore.Qt.RichText)
    label.setAlignment(align)
    style = []
    if mono is not None:
        style.append(f'font-family: {theme.MONO}; font-size: {mono}pt;')
    elif size is not None:
        style.append(f'font-size: {size}pt;')
    if colour:
        style.append(f'color: {colour};')
    if style:
        label.setStyleSheet(' '.join(style))
    return label


class Card(QtWidgets.QFrame):
    def __init__(self, title, subtitle=''):
        super().__init__()
        self.setObjectName('card')
        self.root = QtWidgets.QVBoxLayout(self)
        self.root.setContentsMargins(14, 10, 14, 12)
        self.root.setSpacing(6)
        text = f'<span style="font-weight:600; color:{theme.TEXT};">{title}</span>'
        if subtitle:
            text += f'&nbsp;&nbsp;<span style="font-weight:400;">{subtitle}</span>'
        self.root.addWidget(_label(text, colour=theme.MUTED, size=9.5))


class LimitBar(QtWidgets.QWidget):
    """Track from the lower to the upper limit with the zero mark, the current value and the limits as text."""

    dragged = QtCore.pyqtSignal(float)          # target in degrees while the bar is dragged (only when interactive)
    DRAG_ROW = 26                               # only the track row reacts, not the limit labels below it

    def __init__(self, colour):
        super().__init__()
        self.colour = colour
        self.value = self.lo = self.hi = None
        self.interactive = False                # set by the window: the robot may be commanded from this bar
        self._drag = None                       # value under the mouse while dragging
        self._last_emit = 0.0
        self.setMinimumSize(140, 42)

    def set_interactive(self, on):
        on = bool(on)
        if on != self.interactive:
            self.interactive = on
            self._drag = None if not on else self._drag
            self.setCursor(QtCore.Qt.PointingHandCursor if on else QtCore.Qt.ArrowCursor)
            self.setToolTip('Drag to move this joint (the robot follows slowly, inside the safe range)' if on else '')
            self.update()

    def _value_at(self, x):
        x0, x1 = 8.0, self.width() - 8.0
        t = min(1.0, max(0.0, (x - x0) / ((x1 - x0) or 1.0)))
        return self.lo + t * (self.hi - self.lo)

    def mousePressEvent(self, event):
        if self.interactive and self.value is not None and event.button() == QtCore.Qt.LeftButton \
                and event.pos().y() <= self.DRAG_ROW:
            self._drag = self._value_at(event.pos().x())
            self._emit(True)
            self.update()

    def mouseMoveEvent(self, event):
        if self._drag is not None:
            self._drag = self._value_at(event.pos().x())
            self._emit(False)
            self.update()

    def mouseReleaseEvent(self, event):
        if self._drag is not None:
            self._drag = self._value_at(event.pos().x())
            self._emit(True)
            self._drag = None
            self.update()

    def _emit(self, force):
        now = time.monotonic()
        if force or now - self._last_emit > 0.06:      # at most ~16 commands per second while dragging
            self._last_emit = now
            self.dragged.emit(float(self._drag))

    def set_value(self, value, lo, hi):
        if (value, lo, hi) != (self.value, self.lo, self.hi):
            self.value, self.lo, self.hi = value, lo, hi
            self.update()

    def paintEvent(self, _event):
        if self.value is None:
            return
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        x0, x1, y = 8.0, self.width() - 8.0, 12.0
        span = (self.hi - self.lo) or 1.0

        def at(v):
            return x0 + (x1 - x0) * min(1.0, max(0.0, (v - self.lo) / span))

        painter.setPen(QtCore.Qt.NoPen)
        painter.setBrush(QtGui.QColor(theme.GRID_STRONG))
        painter.drawRoundedRect(QtCore.QRectF(x0, y - 3, x1 - x0, 6), 3, 3)
        shown = self.value if self._drag is None else self._drag
        outside = not (self.lo <= shown <= self.hi)
        colour = QtGui.QColor(theme.RED if outside else self.colour)
        origin = at(0.0) if self.lo < 0 < self.hi else x0
        painter.setBrush(colour)
        a, b = sorted((origin, at(shown)))
        painter.drawRoundedRect(QtCore.QRectF(a, y - 3, max(b - a, 1.0), 6), 3, 3)
        if self.lo < 0 < self.hi:
            painter.setBrush(QtGui.QColor(theme.MUTED))
            painter.drawRect(QtCore.QRectF(origin - 0.5, y - 6, 1.5, 12))
        painter.setBrush(colour)
        painter.setPen(QtGui.QPen(QtGui.QColor(theme.CARD), 2))
        painter.drawEllipse(QtCore.QPointF(at(shown), y), 7 if self.interactive else 6, 7 if self.interactive else 6)
        if self._drag is not None:                      # while dragging, the real position stays visible as a ring
            painter.setBrush(QtCore.Qt.NoBrush)
            painter.setPen(QtGui.QPen(QtGui.QColor(theme.MUTED), 1.5))
            painter.drawEllipse(QtCore.QPointF(at(self.value), y), 5, 5)

        painter.setPen(QtGui.QColor(theme.MUTED))
        painter.setFont(mono_font(8))
        painter.drawText(QtCore.QRectF(0, 24, self.width() / 2, 16), QtCore.Qt.AlignLeft, f'{self.lo:g}°')
        painter.drawText(QtCore.QRectF(self.width() / 2, 24, self.width() / 2, 16), QtCore.Qt.AlignRight,
                         f'{self.hi:g}°')


class _RowsCard(Card):
    """Shared layout of the joint and TCP cards: name | value | arrow | delta + speed | (bar)."""

    def __init__(self, key, title, subtitle, rows, colours, with_bars):
        super().__init__(title, subtitle)
        self.key = key
        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(14)
        grid.setVerticalSpacing(8)
        headers = [(1, 'Value', QtCore.Qt.AlignRight), (3, 'Δ from reference · speed', QtCore.Qt.AlignRight)]
        if with_bars:
            headers.append((4, 'Position within limits', QtCore.Qt.AlignLeft))
        for column, text, align in headers:
            grid.addWidget(_label(text, align=align | QtCore.Qt.AlignVCenter, colour=theme.MUTED, size=8.5),
                           0, column)
        self.values, self.arrows, self.deltas, self.bars = [], [], [], []
        for i, (name, sub) in enumerate(rows):
            grid.addWidget(_label(self._name_html(name, sub, colours[i], with_bars)), i + 1, 0)
            self.values.append(_label(align=RIGHT_CENTER, mono=12))
            self.arrows.append(_label(align=QtCore.Qt.AlignCenter, colour=colours[i]))
            self.deltas.append(_label(align=RIGHT_CENTER, mono=10))
            grid.addWidget(self.values[i], i + 1, 1)
            grid.addWidget(self.arrows[i], i + 1, 2)
            grid.addWidget(self.deltas[i], i + 1, 3)
            if with_bars:
                self.bars.append(LimitBar(colours[i]))
                grid.addWidget(self.bars[i], i + 1, 4)
        grid.setColumnStretch(4, 1)
        for row in range(1, len(rows) + 1):         # the rows share the height of the card
            grid.setRowStretch(row, 1)
        self.grid = grid
        self.root.addLayout(grid)

    @staticmethod
    def _name_html(name, sub, colour, stacked):
        return (f'<span style="color:{colour}; font-size:12pt; font-weight:600;">{name}</span>'
                f'{"<br>" if stacked else "&nbsp;"}'
                f'<span style="color:{theme.MUTED}; font-size:8.5pt;">{sub}</span>')

    def _set_row(self, i, big, small, delta, speed, flash, now, unit):
        colour = flash.colour(f'{self.key}{i}', big, now)
        self.values[i].setText(
            f'<div style="color:{colour}; font-size:18pt; font-weight:500;">{big}</div>'
            f'<div style="color:{theme.MUTED}; font-size:9pt;">{small}</div>')
        self.arrows[i].setText('▲' if delta >= 0 else '▼')
        gap = '' if unit == '°' else ' '
        self.deltas[i].setText(f'<div style="color:{theme.BLUE};">{fmt(delta, 2, True)}{gap}{unit}</div>'
                               f'<div style="color:{theme.MUTED};">{fmt(speed, 1, True)} {unit}/s</div>')


class SwitchBar(QtWidgets.QWidget):
    """Slider for a device without a position sensor (gripper, suction cup). The knob shows the last command.

    Two-position (suction: off / on): drag to the other end and let go -> `toggled(bool)`.
    Continuous (gripper: closed .. open): let go anywhere -> `released(0..1)`; the position is an estimate.
    Grey knob in the middle = nothing sent yet."""
    toggled = QtCore.pyqtSignal(bool)
    released = QtCore.pyqtSignal(float)

    def __init__(self, off_text, on_text, continuous=False):
        super().__init__()
        self.off_text, self.on_text, self.continuous = off_text, on_text, continuous
        self.value = None                       # 0 .. 1, None = no command yet
        self.interactive = False
        self._drag = None                       # 0..1 position under the mouse while dragging
        self.setMinimumSize(140, 34)

    def set_state(self, state):
        """Two-position: True / False / None. Continuous: a float 0..1 or None."""
        value = None if state is None else float(state)
        if value != self.value:
            self.value = value
            self.update()

    def set_interactive(self, on):
        on = bool(on)
        if on != self.interactive:
            self.interactive = on
            self.setCursor(QtCore.Qt.PointingHandCursor if on else QtCore.Qt.ArrowCursor)
            self.update()

    def _at(self, x):
        return min(1.0, max(0.0, (x - 8.0) / ((self.width() - 16.0) or 1.0)))

    def mousePressEvent(self, event):
        if self.interactive and event.button() == QtCore.Qt.LeftButton and event.pos().y() <= 22:
            self._drag = self._at(event.pos().x())
            self.update()

    def mouseMoveEvent(self, event):
        if self._drag is not None:
            self._drag = self._at(event.pos().x())
            self.update()

    def mouseReleaseEvent(self, event):
        if self._drag is None:
            return
        target = self._at(event.pos().x())
        self._drag = None
        self.update()
        if self.continuous:
            self.released.emit(target)
        elif (target >= 0.5) != (self.value is not None and self.value >= 0.5) or self.value is None:
            self.toggled.emit(target >= 0.5)

    def paintEvent(self, _event):
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        x0, x1, y = 8.0, self.width() - 8.0, 12.0
        painter.setPen(QtCore.Qt.NoPen)
        painter.setBrush(QtGui.QColor(theme.GRID_STRONG))
        painter.drawRoundedRect(QtCore.QRectF(x0, y - 3, x1 - x0, 6), 3, 3)
        if self._drag is not None:
            t = self._drag
        else:
            t = 0.5 if self.value is None else self.value
        x = x0 + (x1 - x0) * t
        unknown = self.value is None and self._drag is None
        colour = QtGui.QColor(theme.MUTED if unknown else theme.ACCENT)
        if t > 0.0:
            painter.setBrush(colour)
            painter.drawRoundedRect(QtCore.QRectF(x0, y - 3, x - x0, 6), 3, 3)
        painter.setBrush(colour)
        painter.setPen(QtGui.QPen(QtGui.QColor(theme.CARD), 2))
        painter.drawEllipse(QtCore.QPointF(x, y), 7 if self.interactive else 6, 7 if self.interactive else 6)
        if self._drag is not None and self.value is not None:      # the last command stays visible as a ring
            painter.setBrush(QtCore.Qt.NoBrush)
            painter.setPen(QtGui.QPen(QtGui.QColor(theme.MUTED), 1.5))
            painter.drawEllipse(QtCore.QPointF(x0 + (x1 - x0) * self.value, y), 5, 5)
        painter.setPen(QtGui.QColor(theme.MUTED))
        painter.setFont(mono_font(8))
        painter.drawText(QtCore.QRectF(0, 24, self.width() / 2, 16), QtCore.Qt.AlignLeft, self.off_text)
        painter.drawText(QtCore.QRectF(self.width() / 2, 24, self.width() / 2, 16), QtCore.Qt.AlignRight,
                         self.on_text)


class ToggleSwitch(QtWidgets.QWidget):
    """On / off switch for a device without a sensor (suction cup), also used for the theme and for the motion switch.
    Click to flip; it shows the last command. A grey knob = nothing sent yet (drawn like Off)."""
    toggled = QtCore.pyqtSignal(bool)

    KNOB = 22                                    # diameter of the knob (the track is 28 px high)

    def __init__(self, off_text='Off', on_text='On', width=None):
        super().__init__()
        self.off_text, self.on_text = off_text, on_text
        self.value = None                        # None = no command yet
        self.interactive = False
        if width is None:                        # just as wide as the longer word needs (+ the knob and some padding)
            metrics = QtGui.QFontMetrics(mono_font(9))
            text = max(metrics.horizontalAdvance(off_text), metrics.horizontalAdvance(on_text))
            width = text + self.KNOB + 30
        self.setFixedSize(width, 34)

    def set_state(self, state):
        value = None if state is None else bool(state)
        if value != self.value:
            self.value = value
            self.update()

    def set_interactive(self, on):
        on = bool(on)
        if on != self.interactive:
            self.interactive = on
            self.setCursor(QtCore.Qt.PointingHandCursor if on else QtCore.Qt.ArrowCursor)
            self.update()

    def mousePressEvent(self, event):
        if self.interactive and event.button() == QtCore.Qt.LeftButton:
            self.toggled.emit(not bool(self.value))

    def paintEvent(self, _event):
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        rect = QtCore.QRectF(1, 3, self.width() - 2, self.height() - 6)
        on = bool(self.value)
        track = QtGui.QColor(theme.ACCENT if on else theme.GRID_STRONG)
        painter.setPen(QtCore.Qt.NoPen)
        painter.setBrush(track)
        painter.drawRoundedRect(rect, rect.height() / 2, rect.height() / 2)
        d = rect.height() - 6
        x = rect.right() - d - 3 if on else rect.left() + 3      # no command yet: drawn like Off, with a grey knob
        painter.setBrush(QtGui.QColor(theme.CARD if self.value is not None else theme.MUTED))
        painter.drawEllipse(QtCore.QRectF(x, rect.top() + 3, d, d))
        painter.setFont(mono_font(9))
        side = QtCore.Qt.AlignVCenter
        free = rect.width() - d - 12                 # room for the text next to the knob
        if on:
            painter.setPen(QtGui.QColor('#ffffff'))
            painter.drawText(QtCore.QRectF(rect.left() + 10, rect.top(), free, rect.height()),
                             QtCore.Qt.AlignLeft | side, self.on_text)
        else:
            painter.setPen(QtGui.QColor(theme.MUTED))
            painter.drawText(QtCore.QRectF(rect.right() - 10 - free, rect.top(), free, rect.height()),
                             QtCore.Qt.AlignRight | side, self.off_text)


class JointsCard(_RowsCard):
    def __init__(self):
        super().__init__('joint', 'Joints', 'angles in degrees', JOINT_TEXT, theme.JOINT_COLORS, True)
        self.gripper_bar = self.suction_bar = None
        self.gripper_text = self.suction_text = None

    def add_pneumatics(self):
        """Two more rows (real robot only): the gripper and the suction cup as two-position sliders."""
        rows = (('Gripper', 'pneumatic', 'Closed', 'Open', True), ('Suction', 'cup', 'Off', 'On', False))
        bars, texts = [], []
        for k, (name, sub, off, on, continuous) in enumerate(rows):
            row = 5 + k
            self.grid.setRowStretch(row, 1)
            self.grid.addWidget(_label(self._name_html(name, sub, theme.JOINT_COLORS[0], True)), row, 0)
            text = _label('', align=RIGHT_CENTER, colour=theme.MUTED, size=9)
            self.grid.addWidget(text, row, 1, 1, 3)
            bar = SwitchBar(off, on, True) if continuous else ToggleSwitch(off, on)
            self.grid.addWidget(bar, row, 4, QtCore.Qt.AlignLeft | QtCore.Qt.AlignVCenter if not continuous else QtCore.Qt.Alignment())
            bars.append(bar)
            texts.append(text)
        self.gripper_bar, self.suction_bar = bars
        self.gripper_text, self.suction_text = texts

    def refresh(self, snap, flash, now, limits):
        """limits: four (lower, upper, value) in degrees, already in the convention of the selected preset."""
        for i in range(4):
            deg = snap.vec[i]
            self._set_row(i, fmt(deg, 2, True) + '°', fmt(math.radians(deg), 4, True) + ' rad',
                          snap.delta[i], snap.speed[i], flash, now, '°')
            lo, hi, value = limits[i]
            self.bars[i].set_value(value, lo, hi)


class TcpCard(_RowsCard):
    def __init__(self, subtitle=None):
        super().__init__('tcp', 'TCP position', subtitle or 'forward-kinematics result (base frame)', TCP_TEXT,
                         (theme.BLUE,) * 4, False)
        self.footer = _label(colour=theme.MUTED, mono=9)
        self.root.addWidget(self.footer)
        self.pneumatic_values = None

    def add_pneumatics(self):
        """Two more rows (real robot): the value of the gripper opening and of the suction cup, like X, Y, Z."""
        self.pneumatic_values = []
        for k, (name, unit) in enumerate((('Gripper', '%'), ('Suction', ''))):
            row = 5 + k
            self.grid.setRowStretch(row, 1)
            self.grid.addWidget(_label(self._name_html(name, unit, theme.BLUE, False)), row, 0)
            value = _label(align=RIGHT_CENTER, mono=12)
            note = _label(align=RIGHT_CENTER, colour=theme.MUTED, mono=9)
            self.grid.addWidget(value, row, 1)
            self.grid.addWidget(note, row, 3)
            self.pneumatic_values.append((value, note))

    def set_pneumatics(self, gripper_pos, gripper_note, suction_on, suction_note, flash, now):
        if self.pneumatic_values is None:
            return
        grip = '—' if gripper_pos is None else f'{gripper_pos * 100:.0f}'
        suction = '—' if suction_on is None else ('ON' if suction_on else 'OFF')
        for (value, note), key, text, small in ((self.pneumatic_values[0], 'gripper', grip, gripper_note),
                                               (self.pneumatic_values[1], 'suction', suction, suction_note)):
            colour = flash.colour(f'pneu{key}', text, now)
            value.setText(f'<div style="color:{colour}; font-size:18pt; font-weight:500;">{text}</div>')
            note.setText(small)

    def refresh(self, snap, flash, now):
        for i, index in enumerate((4, 5, 6, 7)):
            self._set_row(i, fmt(snap.vec[index], 2, True), '', snap.delta[index], snap.speed[index], flash, now,
                          'mm' if i < 3 else '°')
        speed = math.sqrt(sum(snap.speed[k] ** 2 for k in (4, 5, 6)))
        self.footer.setText(f'ρ = {fmt(snap.pose.rho)} mm   ·   |v| TCP = {fmt(speed, 1)} mm/s')


class MatrixCard(Card):
    def __init__(self):
        super().__init__('Homogeneous transformation matrix', 'T (base → TCP)')
        row = QtWidgets.QHBoxLayout()
        row.addStretch(1)
        row.addWidget(_label('T =', colour=theme.MUTED, size=20))
        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(24)
        grid.setVerticalSpacing(2)
        self.cells = [[_label('—', align=RIGHT_CENTER, mono=13) for _ in range(4)] for _ in range(4)]
        for r in range(4):
            for c in range(4):
                grid.addWidget(self.cells[r][c], r, c)
        brackets = QtWidgets.QFrame()
        brackets.setObjectName('brackets')
        brackets.setStyleSheet(f'QFrame#brackets {{ border-style: solid; border-color: {theme.MUTED}; '
                               'border-width: 0px 3px 0px 3px; background: transparent; }')
        brackets.setLayout(grid)
        grid.setContentsMargins(14, 4, 14, 4)
        row.addWidget(brackets)
        row.addStretch(1)
        self.root.addLayout(row)
        note = _label('R = Rz(r) because the end-effector always stays upright (parallelogram)  ·  '
                      '4th column = position in mm', colour=theme.MUTED, size=8.5)
        note.setWordWrap(True)
        self.root.addWidget(note)

    def refresh(self, snap, flash, now):
        for r in range(4):
            for c in range(4):
                if r == 3:
                    text, colour = ('1' if c == 3 else '0'), theme.MUTED
                else:
                    text = fmt(snap.matrix[r, c], 2 if c == 3 else 4)
                    colour = flash.colour(f'T{r}{c}', text, now)
                self.cells[r][c].setText(f'<span style="color:{colour}">{text}</span>')


class FormulasCard(Card):
    def __init__(self):
        super().__init__('Forward-kinematics formulas', 'live values substituted')
        self.body = _label(align=QtCore.Qt.AlignLeft | QtCore.Qt.AlignTop, mono=9.5)
        self.body.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.root.addWidget(self.body, 1)
        note = _label('Blue = value that just changed (fades after ≈1 s)  ·  J2 is measured from the vertical, '
                      'θ3 from the horizontal (+ downward)', colour=theme.MUTED, size=8.5)
        note.setWordWrap(True)
        self.root.addWidget(note)
        self._last = None

    def refresh(self, snap, params, j3_mode, flash, now, pneumatics=None):
        # fewer lines (no pneumatics section) -> more space between the lines, so that the card is always filled
        html = formulas_html(snap, params, j3_mode, flash, now, pneumatics, 128 if pneumatics is not None else 150)
        if html != self._last:
            self._last = html
            self.body.setText(html)


class CrossCheckCard(Card):
    align_requested = QtCore.pyqtSignal()

    def __init__(self):
        super().__init__('Cross-check', 'FK vs driver topic and vs URDF chain')
        self.lines = _label(mono=10)
        self.lines.setWordWrap(True)
        self.lines.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.root.addWidget(self.lines)
        self.button = QtWidgets.QPushButton('Align TCP offset to driver')
        self.button.setToolTip('Fits dx and dz so that the model reproduces the TCP reported by the driver '
                               'at the current posture')
        self.button.clicked.connect(self.align_requested)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.button)
        row.addStretch(1)
        self.root.addLayout(row)

    @staticmethod
    def _delta_html(fk, other):
        d = [a - b for a, b in zip(fk, other)]
        err = math.sqrt(sum(v * v for v in d))
        colour = theme.GREEN if err < 1.0 else theme.ORANGE if err < 5.0 else theme.RED
        return (f'<span style="color:{colour}">Δx {fmt(d[0], 2, True)}&nbsp; Δy {fmt(d[1], 2, True)}&nbsp; '
                f'Δz {fmt(d[2], 2, True)}&nbsp;&nbsp; |Δ|&nbsp;<b>{fmt(err)}&nbsp;mm</b></span>')

    def refresh(self, snap, urdf_tcp, urdf_frame, driver_topic):
        fk = tuple(snap.vec[4:7])
        rows = []
        if snap.driver is not None:
            x, y, z = snap.driver
            rows.append(f'Driver&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; x {fmt(x, 1)}&nbsp; y {fmt(y, 1)}&nbsp; '
                        f'z {fmt(z, 1)} mm')
            rows.append(f'FK − driver&nbsp; {self._delta_html(fk, snap.driver)}')
        else:
            rows.append(f'<span style="color:{theme.MUTED}">Driver ({driver_topic}): no data — only the real robot '
                        f'driver publishes it</span>')
        rows.append('')
        if urdf_tcp is not None:
            x, y, z = urdf_tcp
            rows.append(f'URDF chain&nbsp; x {fmt(x, 1)}&nbsp; y {fmt(y, 1)}&nbsp; z {fmt(z, 1)} mm '
                        f'<span style="color:{theme.MUTED}">({urdf_frame})</span>')
            rows.append(f'FK − URDF&nbsp;&nbsp; {self._delta_html(fk, urdf_tcp)}')
        else:
            rows.append(f'<span style="color:{theme.MUTED}">URDF chain: waiting for /robot_description '
                        f'(frame {urdf_frame})</span>')
        self.lines.setText('<br>'.join(rows))
        self.button.setEnabled(snap.driver is not None)


class ParamsPanel(QtWidgets.QFrame):
    """Parameters and connection settings, laid out as a narrow vertical form for the sidebar of the window."""
    params_changed = QtCore.pyqtSignal(object)
    j3_mode_changed = QtCore.pyqtSignal(str)
    units_changed = QtCore.pyqtSignal(str)
    limits_changed = QtCore.pyqtSignal(str)
    topics_applied = QtCore.pyqtSignal(str, str, str)
    trail_toggled = QtCore.pyqtSignal(bool)
    trail_cleared = QtCore.pyqtSignal()
    region_toggled = QtCore.pyqtSignal(bool)

    def __init__(self, params, j3_mode, units, joint_topic, tcp_topic, joint_names, region_option=False):
        super().__init__()
        self.setObjectName('card')
        root = QtWidgets.QVBoxLayout(self)
        root.setContentsMargins(14, 12, 14, 12)
        root.setSpacing(8)
        root.addWidget(_label('<span style="font-weight:600;">Parameters &amp; connection</span>', size=10))

        def section(text):
            root.addSpacing(4)
            root.addWidget(_label(text, colour=theme.MUTED, size=8.5))

        def field(caption, widget):
            row = QtWidgets.QVBoxLayout()
            row.setSpacing(2)
            row.addWidget(_label(caption, colour=theme.MUTED, size=9))
            row.addWidget(widget)
            root.addLayout(row)

        section('ARM GEOMETRY')
        self.spins = {}
        fields = (('l1', 'L<sub>1</sub>  rear arm'), ('l2', 'L<sub>2</sub>  forearm'), ('h', 'H  height of J2'),
                  ('dx', 'd<sub>x</sub>  TCP offset'), ('dz', 'd<sub>z</sub>  TCP offset'))
        for name, text in fields:
            spin = QtWidgets.QDoubleSpinBox()
            spin.setRange(-1000.0, 1000.0)
            spin.setDecimals(2)
            spin.setSingleStep(0.1)
            spin.setSuffix(' mm')
            spin.setKeyboardTracking(False)
            spin.setValue(getattr(params, name))
            spin.valueChanged.connect(self._emit_params)
            self.spins[name] = spin
            field(text, spin)

        section('JOINTS')
        self.mode = QtWidgets.QComboBox()
        for key, text in J3_MODES.items():
            self.mode.addItem(text, key)
        self.mode.setCurrentIndex(self.mode.findData(j3_mode))
        self.mode.currentIndexChanged.connect(lambda _: self.j3_mode_changed.emit(self.mode.currentData()))
        self.units = QtWidgets.QComboBox()
        self.units.addItems(['rad', 'deg'])
        self.units.setCurrentText(units)
        self.units.currentTextChanged.connect(self.units_changed)
        self.limits = QtWidgets.QComboBox()
        for key, (text, _) in LIMIT_PRESETS.items():
            self.limits.addItem(text, key)
        self.limits.currentIndexChanged.connect(lambda _: self.limits_changed.emit(self.limits.currentData()))
        for widget in (self.mode, self.limits):
            widget.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
            widget.setMinimumContentsLength(10)
        field('J3 mode', self.mode)
        field('Joint units', self.units)
        field('Joint limits', self.limits)

        section('CONNECTION')
        self.joint_topic = QtWidgets.QLineEdit(joint_topic)
        self.tcp_topic = QtWidgets.QLineEdit(tcp_topic)
        self.joint_names = QtWidgets.QLineEdit(joint_names)
        self.joint_names.setPlaceholderText('empty = automatic')
        self.joint_names.setToolTip('empty = automatic; or 4 names separated by commas (J1, J2, J3, J4)')
        field('Joint topic', self.joint_topic)
        field('TCP topic', self.tcp_topic)
        field('Joint names', self.joint_names)
        apply_button = QtWidgets.QPushButton('Apply topics')
        apply_button.clicked.connect(lambda: self.topics_applied.emit(
            self.joint_topic.text().strip(), self.tcp_topic.text().strip(), self.joint_names.text()))
        root.addWidget(apply_button)

        section('DISPLAY')
        trail = QtWidgets.QCheckBox('Show TCP trail')
        trail.setChecked(True)
        trail.toggled.connect(self.trail_toggled)
        clear = QtWidgets.QPushButton('Clear trail')
        clear.clicked.connect(self.trail_cleared)
        root.addWidget(trail)
        root.addWidget(clear)
        if region_option:
            region = QtWidgets.QCheckBox('Show reachable region')
            region.setChecked(True)
            region.toggled.connect(self.region_toggled)
            root.addWidget(region)
        root.addStretch(1)

    def _emit_params(self):
        self.params_changed.emit(ArmParams(**{k: s.value() for k, s in self.spins.items()}))

    def set_params(self, params):
        for name, spin in self.spins.items():
            spin.blockSignals(True)
            spin.setValue(getattr(params, name))
            spin.blockSignals(False)
