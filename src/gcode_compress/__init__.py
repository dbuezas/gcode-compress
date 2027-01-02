"""Compress G-code for Marlin's binary file transfer (M28 B1).

The output is a 7-byte header and the data. The header: 0, 'G', 'C', then 'N', 0, 0, 1 for G-code delta, or 'H', 8, 4, 0
for heatshrink (window and lookahead bits). The host that uploads it (e.g. Marlink) reads the header, puts the format in
the OPEN packet and sends the data as it is. Marlin decodes it while it writes the file, and the file on the SD card is
the original G-code byte for byte.

G-code delta (gcode_delta.h): each line becomes a template (the line without its numbers) and the differences of its
numbers, for a move also to one of the last 1872 moves. Heatshrink (LZSS) is for a Marlin without G-code delta.

Before it returns, compress() decodes the data the way Marlin does and compares it with the original: a bug in
an encoder must stop the upload, not spoil a print.
"""
from . import _native as _codec

__version__ = '0.7.0'

MAGIC = b'\x00GC'
HEADER_SIZE = 7
COMPRESSORS = ('delta', 'heatshrink')
WINDOW, LOOKAHEAD = 8, 4  # heatshrink, as in every Marlin with BINARY_FILE_TRANSFER


class CheckFailed(Exception):
  """the compressed data does not decode to the original"""


def is_compressed(data):
  return data[:3] == MAGIC


def compress(text, compressor='delta', low_ram=False):
  """G-code -> header + data. ValueError for bad options, CheckFailed if it does not decode to text."""
  if compressor not in COMPRESSORS: raise ValueError(f'compressor: one of {", ".join(COMPRESSORS)}')
  if low_ram and compressor != 'delta': raise ValueError('low RAM is only for delta')
  # then decode it the way Marlin does
  if compressor == 'delta':
    data = _codec.delta_encode(text, bool(low_ram))
    same = _codec.delta_check(data, text, bool(low_ram))
  else:
    data = _codec.heatshrink_encode(text, WINDOW, LOOKAHEAD)
    same = _codec.heatshrink_decode(data, WINDOW, LOOKAHEAD, len(text)) == text
  if not same: raise CheckFailed('the decoded file differs from the original')
  return MAGIC + (b'N\0\0\1' if compressor == 'delta' else bytes([ord('H'), WINDOW, LOOKAHEAD, 0])) + data
