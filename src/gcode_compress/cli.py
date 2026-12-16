"""gcode-compress [options] file.gcode            compress in place (a slicer's post-processing script)
gcode-compress [options] in.gcode out.gcode

As a post-processing script (PrusaSlicer, OrcaSlicer, Bambu Studio, SuperSlicer): these set SLIC3R_PP_HOST to
"File" for an export to disk, or to the host type for an upload. Only an upload is compressed: an exported file
stays plain G-code, so other tools can still read it. With no SLIC3R_PP_HOST (another slicer, or by hand) the
file is always compressed.

If the compressed file does not decode to the original, it fails and leaves the file as it is: the slicer then
stops and sends nothing. A copy of that G-code is kept in ~/.gcode-compress/ to report the bug.
"""
import argparse
import os
import shutil
import sys
import time
from pathlib import Path

from . import CheckFailed, NATIVE, compress, is_compressed, __version__


def main(argv=None):
  p = argparse.ArgumentParser(prog='gcode-compress', description=__doc__.split('\n\n')[0],
                              formatter_class=argparse.RawDescriptionHelpFormatter,
                              epilog='The defaults give the smallest files. A Marlin that cannot take them refuses '
                                     'the upload and says which option to change.')
  p.add_argument('--compressor', choices=['deflate', 'heatshrink', 'none'], default='deflate')
  p.add_argument('--window', type=int, help='window bits: deflate 9-15 (default 15), heatshrink 4-15 (default 13)')
  p.add_argument('--lookahead', type=int, help='heatshrink lookahead bits, 3 to window - 1 (default 5, 4 for window 8 or less)')
  p.add_argument('--delta', action=argparse.BooleanOptionalAction, default=True, help='G-code delta data first (default on)')
  p.add_argument('--version', action='version', version=f'%(prog)s {__version__} ({"C" if NATIVE else "pure Python"})')
  p.add_argument('input')
  p.add_argument('output', nargs='?')
  a = p.parse_args(argv)

  in_place = a.output is None
  host = os.environ.get('SLIC3R_PP_HOST')
  if in_place and host in ('', 'File'): return 0  # an export to disk, or an unknown host: stays plain G-code
  if a.compressor == 'none' and not a.delta:
    if in_place: return 0
    p.error('--compressor=none --no-delta: nothing to do')

  src = Path(a.input)
  text = src.read_bytes()
  if is_compressed(text):
    if in_place: return 0
    p.error(f'{src} is already compressed')
  t0 = time.monotonic()
  try:
    out = compress(text, a.compressor, a.window, a.lookahead, a.delta)
  except ValueError as e:
    p.error(str(e))
  except CheckFailed as e:
    keep = Path.home() / '.gcode-compress'
    keep.mkdir(exist_ok=True)
    copy = keep / f'failed-{time.strftime("%Y%m%d-%H%M%S")}.gcode'
    shutil.copyfile(src, copy)
    print(f'{src}: CHECK FAILED, {e}: not sent. The G-code is kept in {copy}', file=sys.stderr)
    return 1
  dst = src if in_place else Path(a.output)
  tmp = dst.with_name(dst.name + '.compress-tmp')
  tmp.write_bytes(out)
  os.replace(tmp, dst)
  print(f'{src}: {len(text)} -> {len(out)} bytes ({100 * len(out) / max(len(text), 1):.0f}%) in '
        f'{time.monotonic() - t0:.2f} s, checked: decodes to the original', file=sys.stderr)
  return 0


if __name__ == '__main__':
  sys.exit(main())
