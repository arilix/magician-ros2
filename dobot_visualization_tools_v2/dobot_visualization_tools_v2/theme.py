"""Colours, fonts and the Qt style sheet of the monitor window (dark and light).

Plain neutral surfaces, one accent colour, and colour only where it means something (limits, alarms, live / no data).
`set_mode('dark' | 'light')` rewrites the module attributes below; a window built afterwards uses the new palette.
"""
PALETTES = {
    'dark': dict(
        BG='#17181a', CARD='#202124', CARD_BORDER='#34363b', PLOT='#1a1b1e', GRID='#2a2c30', GRID_STRONG='#43464d',
        TEXT='#e8e8e6', MUTED='#9a9da3', ACCENT='#6fa3d8', WARN='#d9a441', GREEN='#6fb283', RED='#e0705f',
        SLATE='#9aa3b5', CLAY='#c98f7a', FIELD='#18191b', BUTTON='#2a2c30', BUTTON_HOVER='#34373c',
        BUTTON_PRESSED='#3d4047', SELECTION='#2f4a68', STOP_BG='#3a1f1c', STOP_HOVER='#4a2623'),
    'light': dict(
        BG='#f3f3f0', CARD='#ffffff', CARD_BORDER='#d8d8d3', PLOT='#fbfbf9', GRID='#e6e6e1', GRID_STRONG='#c4c4bc',
        TEXT='#1d1e20', MUTED='#686b72', ACCENT='#1f5fa8', WARN='#9a6200', GREEN='#2f7d4a', RED='#b3392f',
        SLATE='#5d667a', CLAY='#9a5a43', FIELD='#ffffff', BUTTON='#ececE8', BUTTON_HOVER='#e0e0da',
        BUTTON_PRESSED='#d3d3cc', SELECTION='#c9dcf2', STOP_BG='#fbe9e6', STOP_HOVER='#f6d6d1'),
}

SANS = '"Inter", "Noto Sans", "DejaVu Sans", sans-serif'
MONO = '"JetBrains Mono", "DejaVu Sans Mono", "Liberation Mono", monospace'

MODE = 'dark'
STYLE = ''


def set_mode(mode):
    """Switch the palette. Names kept from the first version (ORANGE = warning, BLUE = accent, ...)."""
    global MODE, STYLE
    MODE = mode if mode in PALETTES else 'dark'
    p = PALETTES[MODE]
    g = globals()
    g.update(p)
    g['ORANGE'] = p['WARN']
    g['BLUE'] = p['ACCENT']
    g['VIOLET'] = p['SLATE']
    g['PINK'] = p['CLAY']
    g['JOINT_COLORS'] = (p['ACCENT'],) * 4          # the joints are told apart by their names, not by colours
    STYLE = _style(p)


def _style(p):
    return f"""
QWidget {{ background: {p['BG']}; color: {p['TEXT']}; font-family: {SANS}; font-size: 10pt; }}
QFrame#card {{ background: {p['CARD']}; border: 1px solid {p['CARD_BORDER']}; border-radius: 4px; }}
QFrame#card QLabel {{ background: transparent; }}
QLabel[muted="true"] {{ color: {p['MUTED']}; }}
QPushButton {{ background: {p['BUTTON']}; border: 1px solid {p['CARD_BORDER']}; border-radius: 3px; padding: 5px 12px; }}
QPushButton:hover {{ background: {p['BUTTON_HOVER']}; }}
QPushButton:pressed {{ background: {p['BUTTON_PRESSED']}; }}
QPushButton:disabled {{ color: {p['MUTED']}; background: {p['BG']}; }}
QPushButton:checked {{ background: {p['SELECTION']}; border-color: {p['ACCENT']}; }}
QLineEdit, QDoubleSpinBox, QComboBox {{
    background: {p['FIELD']}; border: 1px solid {p['CARD_BORDER']}; border-radius: 3px; padding: 4px 6px;
    selection-background-color: {p['SELECTION']}; }}
QComboBox QAbstractItemView {{ background: {p['FIELD']}; selection-background-color: {p['SELECTION']}; }}
QGroupBox {{ border: 1px solid {p['CARD_BORDER']}; border-radius: 4px; margin-top: 12px; padding: 12px 10px 8px 10px;
    font-size: 10pt; font-weight: 600; }}
QGroupBox::title {{ subcontrol-origin: margin; left: 12px; padding: 0 6px; }}
QCheckBox {{ background: transparent; spacing: 6px; }}
QToolTip {{ background: {p['CARD']}; color: {p['TEXT']}; border: 1px solid {p['CARD_BORDER']}; }}
"""


set_mode('dark')


def blend(a, b, t):
    """Mix two '#rrggbb' colours: t=0 -> a, t=1 -> b."""
    ca = [int(a[i:i + 2], 16) for i in (1, 3, 5)]
    cb = [int(b[i:i + 2], 16) for i in (1, 3, 5)]
    return '#' + ''.join(f'{round(x + (y - x) * t):02x}' for x, y in zip(ca, cb))


def with_alpha(colour, alpha):
    """'#rrggbb' -> QColor with an alpha (0..255)."""
    from PyQt5 import QtGui
    c = QtGui.QColor(colour)
    c.setAlpha(alpha)
    return c


class Flash:
    """Tints a value with the accent colour for about a second after its displayed text changed, then fades it back."""
    DURATION = 1.0

    def __init__(self, base=None):
        self.base = base
        self.last = {}
        self.changed = {}

    def colour(self, key, text, now):
        base = self.base or TEXT
        if key in self.last and self.last[key] != text:
            self.changed[key] = now
        self.last[key] = text
        age = now - self.changed.get(key, -1e9)
        return blend(ACCENT, base, min(1.0, max(0.0, age / self.DURATION)))
