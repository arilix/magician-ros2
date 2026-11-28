"""Number formatting for the displays."""


def fmt(value, decimals=2, sign=False):
    """Fixed-point text that never shows a negative zero ('-0.00')."""
    rounded = round(value, decimals) + 0.0
    return f'{rounded:+.{decimals}f}' if sign else f'{rounded:.{decimals}f}'
