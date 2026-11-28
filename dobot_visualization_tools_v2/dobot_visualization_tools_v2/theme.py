"""Colours, fonts and the Qt style sheet of the monitor window."""
BG = '#0b0f17'
CARD = '#121926'
CARD_BORDER = '#1d2738'
PLOT = '#0e1420'
GRID = '#1b2536'
GRID_STRONG = '#2a3a52'
TEXT = '#e6edf3'
MUTED = '#8693a8'
ORANGE = '#ffb454'
BLUE = '#6cb6ff'
GREEN = '#8be28b'
VIOLET = '#b79cff'
PINK = '#f59ac8'
RED = '#ff6b6b'
JOINT_COLORS = (VIOLET, BLUE, GREEN, PINK)

SANS = '"Inter", "Noto Sans", "DejaVu Sans", sans-serif'
MONO = '"JetBrains Mono", "DejaVu Sans Mono", "Liberation Mono", monospace'

STYLE = f"""
QWidget {{ background: {BG}; color: {TEXT}; font-family: {SANS}; font-size: 10pt; }}
QFrame#card {{ background: {CARD}; border: 1px solid {CARD_BORDER}; border-radius: 10px; }}
QFrame#card QLabel {{ background: transparent; }}
QLabel[muted="true"] {{ color: {MUTED}; }}
QPushButton {{ background: #1a2333; border: 1px solid {CARD_BORDER}; border-radius: 6px; padding: 6px 12px; }}
QPushButton:hover {{ background: #223048; }}
QPushButton:pressed {{ background: #2a3a52; }}
QPushButton:disabled {{ color: #566073; }}
QPushButton:checked {{ background: #3a2f12; border-color: {ORANGE}; color: {ORANGE}; }}
QLineEdit, QDoubleSpinBox, QComboBox {{
    background: #0f1623; border: 1px solid {CARD_BORDER}; border-radius: 5px; padding: 4px 6px;
    selection-background-color: #2b4a77; }}
QComboBox QAbstractItemView {{ background: #0f1623; selection-background-color: #2b4a77; }}
QGroupBox {{ border: 1px solid {CARD_BORDER}; border-radius: 10px; margin-top: 14px; padding: 14px 10px 8px 10px;
    font-size: 11pt; font-weight: 600; }}
QGroupBox::title {{ subcontrol-origin: margin; left: 14px; padding: 0 6px; }}
QCheckBox {{ background: transparent; spacing: 6px; }}
"""


def blend(a, b, t):
    """Mix two '#rrggbb' colours: t=0 -> a, t=1 -> b."""
    ca = [int(a[i:i + 2], 16) for i in (1, 3, 5)]
    cb = [int(b[i:i + 2], 16) for i in (1, 3, 5)]
    return '#' + ''.join(f'{round(x + (y - x) * t):02x}' for x, y in zip(ca, cb))


class Flash:
    """Colours a value orange for about a second after its displayed text changed, then fades it back."""
    DURATION = 1.0

    def __init__(self, base=TEXT):
        self.base = base
        self.last = {}
        self.changed = {}

    def colour(self, key, text, now):
        if key in self.last and self.last[key] != text:
            self.changed[key] = now
        self.last[key] = text
        age = now - self.changed.get(key, -1e9)
        return blend(ORANGE, self.base, min(1.0, max(0.0, age / self.DURATION)))
