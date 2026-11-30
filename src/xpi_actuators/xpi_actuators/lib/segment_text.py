"""Text for segment displays (TM1637, HT16K33): characters, decimal points, colons, numbers,
clock, scrolling. No hardware here: the drivers turn the cells into their own bits.

A text becomes a list of cells, one per digit: ``Cell(char, dp, colon)``. A ``.`` or ``,`` lights
the decimal point of the digit before it; a ``:`` lights the colon after the digit before it
(``12:34`` -> colon after the 2nd digit). So ``"98.7"`` is three digits, not four.

7-segment bits: a=0x01 b=0x02 c=0x04 d=0x08 e=0x10 f=0x20 g=0x40, dp=0x80.
"""
from collections import namedtuple

Cell = namedtuple('Cell', 'char dp colon')
BLANK = Cell(' ', False, False)

SEG7 = {
    '0': 0x3F, '1': 0x06, '2': 0x5B, '3': 0x4F, '4': 0x66, '5': 0x6D, '6': 0x7D, '7': 0x07,
    '8': 0x7F, '9': 0x6F,
    'A': 0x77, 'B': 0x7C, 'C': 0x39, 'D': 0x5E, 'E': 0x79, 'F': 0x71, 'G': 0x3D, 'H': 0x76,
    'I': 0x06, 'J': 0x1E, 'K': 0x76, 'L': 0x38, 'M': 0x55, 'N': 0x54, 'O': 0x3F, 'P': 0x73,
    'Q': 0x67, 'R': 0x50, 'S': 0x6D, 'T': 0x78, 'U': 0x3E, 'V': 0x1C, 'W': 0x2A, 'X': 0x76,
    'Y': 0x6E, 'Z': 0x5B,
    # lowercase where it looks different
    'b': 0x7C, 'c': 0x58, 'd': 0x5E, 'h': 0x74, 'i': 0x04, 'n': 0x54, 'o': 0x5C, 'r': 0x50,
    't': 0x78, 'u': 0x1C,
    ' ': 0x00, '-': 0x40, '_': 0x08, '=': 0x48, '°': 0x63, '*': 0x63, "'": 0x20, '"': 0x22,
    '[': 0x39, ']': 0x0F, '(': 0x39, ')': 0x0F, '?': 0x53, '/': 0x52, '|': 0x30, '^': 0x23,
}


def seg7(char):
    """7-segment bits of a character (unknown characters are blank)."""
    if char in SEG7:
        return SEG7[char]
    return SEG7.get(char.upper(), 0)


def cells(text):
    """Cells of a text: '.'/',' and ':' attach to the digit before them."""
    out = []
    for ch in str(text):
        if ch in '.,':
            if out and not out[-1].dp:
                out[-1] = out[-1]._replace(dp=True)
            else:
                out.append(Cell(' ', True, False))
        elif ch == ':':
            if out:
                out[-1] = out[-1]._replace(colon=True)
            else:
                out.append(Cell(' ', False, True))
        elif ch in '\n\r\t':
            out.append(BLANK)
        else:
            out.append(Cell(ch, False, False))
    return out


def unknown_chars(text, known):
    """Characters of text that the display cannot show (punctuation handled by cells is fine)."""
    return sorted({ch for ch in str(text) if ch not in '.,:\n\r\t' and not known(ch)})


def fit(cs, width, align='left'):
    """Exactly width cells: padded with blanks (left- or right-aligned), or cut."""
    cs = list(cs)[:width]
    pad = [BLANK] * (width - len(cs))
    return pad + cs if align == 'right' else cs + pad


def format_number(value, digits, decimals=None, decimal_point=True):
    """Text for a number on `digits` digits, right-aligned, or None when it does not fit.

    decimals=None: as many decimals as fit (at most 3). Without decimal points on the display
    the number is rounded to an integer.
    """
    value = float(value)
    if value != value or value in (float('inf'), float('-inf')):
        return None
    if not decimal_point:
        candidates = [0]
    elif decimals is not None:
        candidates = [max(0, int(decimals))]
    else:
        candidates = [3, 2, 1, 0]
    for d in candidates:
        text = f'{value:.{d}f}'
        if decimals is None and d:
            text = text.rstrip('0').rstrip('.')       # auto: 1.500 -> 1.5, 2.000 -> 2
        if text in ('-0', '-'):
            text = '0'
        if len(text.replace('.', '')) <= digits:
            return text
    return None


def format_clock(now, digits, h24=True, colon=True, decimal_point=False):
    """HH:MM (4 digits) or HH:MM:SS (6) from a datetime-like object.

    The separator is a colon when `colon`, a decimal point when the display has no colon
    (`decimal_point`), else nothing.
    """
    hour = now.hour if h24 else (now.hour % 12 or 12)
    sep = ':' if colon else ('.' if decimal_point else '')
    if digits >= 6:
        return f'{hour:2d}{sep}{now.minute:02d}{sep}{now.second:02d}'
    return f'{hour:2d}{sep}{now.minute:02d}'


class Scroller:
    """A text wider than the display, moving one digit at a time, with a blank gap, in a loop."""

    def __init__(self, cs, width, gap=None):
        self.cells = list(cs) + [BLANK] * (width if gap is None else gap)
        self.width = width
        self.offset = 0

    def window(self):
        n = len(self.cells)
        return [self.cells[(self.offset + i) % n] for i in range(self.width)]

    def step(self):
        self.offset = (self.offset + 1) % len(self.cells)
        return self.window()
