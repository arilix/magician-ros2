"""Compact control strip of the monitor (only with control:=true, i.e. for the REAL robot).

The joints are moved by dragging the bars of the Joints card. This card only holds what has no bar: the motion switch,
STOP, and the two pneumatic devices (gripper, suction cup). Every command goes through `arm_bridge`, so the safe ranges,
the table clearance and the speed limit still apply.
"""
from PyQt5 import QtCore, QtWidgets

from . import theme
from .widgets import Card, ToggleSwitch, _label


class ControlCard(Card):
    motion_requested = QtCore.pyqtSignal(bool)  # switch the bridge motion on / off
    stop_requested = QtCore.pyqtSignal()

    def __init__(self):
        super().__init__('Control', 'drag the bars above: joints, gripper and suction')
        self.motion_on = False

        top = QtWidgets.QHBoxLayout()
        self.status = _label('', size=9.5)
        self.status.setWordWrap(True)
        # off / on switch; enabling asks for a confirmation (see the window), so the switch only follows the real state
        self.motion_switch = ToggleSwitch('Disable', 'Enable')
        self.motion_switch.set_interactive(True)
        self.motion_switch.setToolTip('Allow the robot to move (asks for a confirmation when switching on)')
        self.motion_switch.toggled.connect(lambda _on: self.motion_requested.emit(not self.motion_on))
        self.stop_button = QtWidgets.QPushButton('STOP')
        self.stop_button.setStyleSheet(f'QPushButton {{ background:{theme.STOP_BG}; border:1px solid {theme.RED}; '
                                       f'color:{theme.RED}; font-weight:600; }} '
                                       f'QPushButton:hover {{ background:{theme.STOP_HOVER}; }}')
        self.stop_button.clicked.connect(self.stop_requested.emit)
        top.addWidget(self.status, 1)
        top.addWidget(_label('Motion', colour=theme.MUTED, size=9))
        top.addWidget(self.motion_switch)
        top.addWidget(self.stop_button)
        self.root.addLayout(top)


    def refresh(self, status_text, status_colour, motion_on, known=True):
        self.motion_on = motion_on
        self.status.setText(f'<span style="color:{status_colour}">●</span>&nbsp; {status_text}')
        self.motion_switch.set_state(motion_on if known else None)
