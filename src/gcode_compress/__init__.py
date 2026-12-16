"""Compress G-code for Marlin's binary file transfer (M28 B1).

The output is a 7-byte header and the data. The header: 0, 'G', 'C', the compressor ('D' deflate,
'H' heatshrink, 'N' none), window and lookahead bits (0 if none), 1 for G-code delta data (else 0). The host
that uploads it (e.g. ESP3D's /upload_serial) reads the header, puts the format in the OPEN packet and sends
the data as it is. Marlin decodes it while it writes the file, and the file on the SD card is the original
G-code byte for byte.

G-code delta (gcode_delta.h): each line becomes a template (the line without its numbers) and the
differences of its numbers. Heatshrink: LZSS with the given window and lookahead. Deflate (zlib, raw): in
chunks of 8 KB of input, each ended with a sync flush and written as a 2-byte length (little-endian) and its
data, so Marlin decodes a whole chunk at a time.

Before it returns, compress() decodes the data the way Marlin does and compares it with the original: a bug in
an encoder must stop the upload, not spoil a print.
"""
import zlib

try:
  from . import _native as _codec
  NATIVE = True
except ImportError:
  from . import _pure as _codec
  NATIVE = False

__version__ = '0.1.0'

MAGIC = b'\x00GC'
HEADER_SIZE = 7
CHUNK_IN, CHUNK_MAX = 8192, 8192 + 64   # Marlin's chunk buffer holds CHUNK_MAX
COMPRESSORS = {'deflate': 'D', 'heatshrink': 'H', 'none': 'N'}


class CheckFailed(Exception):
  """the compressed data does not decode to the original"""


def is_compressed(data):
  return data[:3] == MAGIC


def options(compressor='deflate', window=None, lookahead=None):
  """(compressor letter, window, lookahead) with the defaults filled in; ValueError if Marlin cannot take them"""
  c = COMPRESSORS.get(compressor)
  if c is None: raise ValueError(f'compressor: one of {", ".join(COMPRESSORS)}')
  if c == 'H':
    window = 13 if window is None else window
    lookahead = (5 if window > 8 else 4) if lookahead is None else lookahead
    # Marlin's decoder reads a whole copy token from 25 bits
    if not (4 <= window <= 15 and 3 <= lookahead < window and 1 + window + lookahead <= 25):
      raise ValueError('heatshrink: window 4-15, lookahead 3 to window - 1, window + lookahead at most 24')
  elif c == 'D':
    window = 15 if window is None else window
    if not 9 <= window <= 15 or lookahead is not None: raise ValueError('deflate: window 9-15, no lookahead')
    lookahead = 0
  else:
    if window is not None or lookahead is not None: raise ValueError('none: no window, no lookahead')
    window = lookahead = 0
  return c, window, lookahead


def deflate_chunks(data, W):
  z = zlib.compressobj(9, zlib.DEFLATED, -W, 9, zlib.Z_DEFAULT_STRATEGY)
  out = bytearray()
  for i in range(0, len(data), CHUNK_IN):
    b = z.compress(data[i:i + CHUNK_IN]) + z.flush(zlib.Z_SYNC_FLUSH)
    if len(b) > CHUNK_MAX: raise CheckFailed('a deflate chunk is too big for Marlin')
    out += len(b).to_bytes(2, 'little') + b
  return bytes(out)


def inflate_chunks(data, W, max):
  """None if bad or longer than max"""
  z = zlib.decompressobj(-W)
  out, i, n = [], 0, len(data)
  try:
    while i < n:
      if n - i < 2: return None
      k = int.from_bytes(data[i:i + 2], 'little')
      if k > CHUNK_MAX or n - i - 2 < k: return None
      out.append(z.decompress(data[i + 2:i + 2 + k], max + 1)); i += 2 + k
      if z.unconsumed_tail: return None
  except zlib.error:
    return None
  out = b''.join(out)
  return out if len(out) <= max else None


def compress(text, compressor='deflate', window=None, lookahead=None, delta=True):
  """G-code -> header + data. ValueError for bad options, CheckFailed if it does not decode to text."""
  c, window, lookahead = options(compressor, window, lookahead)
  step1 = _codec.delta_encode(text) if delta else text
  if c == 'H': packed = _codec.heatshrink_encode(step1, window, lookahead)
  elif c == 'D': packed = deflate_chunks(step1, window)
  else: packed = step1
  # decode both steps the way Marlin does
  n1 = len(step1)
  if c == 'H': back = _codec.heatshrink_decode(packed, window, lookahead, n1)
  elif c == 'D': back = inflate_chunks(packed, window, n1)
  else: back = packed
  if back is not None and delta: back = back == step1 and _codec.delta_decode(back, len(text))
  if back != text: raise CheckFailed('the decoded file differs from the original')
  return bytes([0, ord('G'), ord('C'), ord(c), window, lookahead, int(delta)]) + packed
