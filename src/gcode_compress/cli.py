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

from . import COMPRESSORS, CheckFailed, compress, is_compressed, __version__


def main(argv=None):
  p = argparse.ArgumentParser(prog='gcode-compress', description=__doc__.split('\n\n')[0],
                              formatter_class=argparse.RawDescriptionHelpFormatter,
                              epilog='G-code delta needs a Marlin with BINARY_FILE_TRANSFER_GCODE_DELTA.')
  p.add_argument('--compressor', choices=COMPRESSORS, default='delta',
                 help='delta: G-code delta (the default); heatshrink: for a Marlin without G-code delta')
  p.add_argument('--best', action='store_true', help='G-code delta about 2%% smaller, but twice as long to make')
  p.add_argument('--low-ram', action='store_true',
                 help='for a Marlin with BINARY_FILE_TRANSFER_GCODE_DELTA_LOW_RAM; any Marlin with G-code delta takes it, but it is bigger')
  p.add_argument('--version', action='version', version=f'%(prog)s {__version__}')
  p.add_argument('input')
  p.add_argument('output', nargs='?')
  a = p.parse_args(argv)

  in_place = a.output is None
  host = os.environ.get('SLIC3R_PP_HOST')
  if in_place and host in ('', 'File'): return 0  # an export to disk, or an unknown host: stays plain G-code

  src = Path(a.input)
  text = src.read_bytes()
  if is_compressed(text):
    if in_place: return 0
    p.error(f'{src} is already compressed')
  t0 = time.monotonic()
  try:
    out = compress(text, a.compressor, a.best, a.low_ram)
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
