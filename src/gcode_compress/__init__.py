"""Compress G-code for Marlin's binary file transfer (M28 B1).

The output is a 7-byte header and the data. The header: 0, 'G', 'C', the compressor ('H' heatshrink,
'N' none), window and lookahead bits (0 if none), 1 for G-code delta data (else 0). The host that uploads it
(e.g. ESP3D's /upload_serial) reads the header, puts the format in the OPEN packet and sends the data as it
is. Marlin decodes it while it writes the file, and the file on the SD card is the original G-code byte for byte.

G-code delta (gcode_delta.h): each line becomes a template (the line without its numbers) and the
differences of its numbers. Heatshrink: LZSS with the given window and lookahead. The default is G-code delta alone:
heatshrink after it makes big files 7 to 10% smaller, for 8 KB of RAM and a third more work in Marlin.

Before it returns, compress() decodes the data the way Marlin does and compares it with the original: a bug in
an encoder must stop the upload, not spoil a print.
"""
from . import _native as _codec

__version__ = '0.4.0'

MAGIC = b'\x00GC'
HEADER_SIZE = 7
COMPRESSORS = {'heatshrink': 'H', 'none': 'N'}


class CheckFailed(Exception):
  """the compressed data does not decode to the original"""


def is_compressed(data):
  return data[:3] == MAGIC


def options(compressor=None, window=None, lookahead=None, delta=True):
  """(compressor letter, window, lookahead) with the defaults filled in; ValueError if Marlin cannot take them"""
  if compressor is None: compressor = 'none' if delta and window is None and lookahead is None else 'heatshrink'
  c = COMPRESSORS.get(compressor)
  if c is None: raise ValueError(f'compressor: one of {", ".join(COMPRESSORS)}')
  if c == 'H':
    window = 13 if window is None else window
    lookahead = (5 if window > 8 else 4) if lookahead is None else lookahead
    # Marlin's decoder reads a whole copy token from 25 bits
    if not (4 <= window <= 15 and 3 <= lookahead < window and 1 + window + lookahead <= 25):
      raise ValueError('heatshrink: window 4-15, lookahead 3 to window - 1, window + lookahead at most 24')
  else:
    if window is not None or lookahead is not None: raise ValueError('none: no window, no lookahead')
    window = lookahead = 0
  return c, window, lookahead


def compress(text, compressor=None, window=None, lookahead=None, delta=True):
  """G-code -> header + data. ValueError for bad options, CheckFailed if it does not decode to text."""
  c, window, lookahead = options(compressor, window, lookahead, delta)
  step1 = _codec.delta_encode(text) if delta else text
  if c == 'H': packed = _codec.heatshrink_encode(step1, window, lookahead)
  else: packed = step1
  # decode both steps the way Marlin does
  n1 = len(step1)
  if c == 'H': back = _codec.heatshrink_decode(packed, window, lookahead, n1)
  else: back = packed
  if back is not None and delta: back = back == step1 and _codec.delta_decode(back, len(text))
  if back != text: raise CheckFailed('the decoded file differs from the original')
  return bytes([0, ord('G'), ord('C'), ord(c), window, lookahead, int(delta)]) + packed
