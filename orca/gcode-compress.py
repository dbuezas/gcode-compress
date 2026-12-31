# /// script
# dependencies = ["gcode-compress>=0.1"]
# [tool.orcaslicer.plugin]
# name = "gcode-compress"
# description = "Compress G-code uploads for Marlin's binary file transfer (G-code delta + heatshrink 13): Benchy 3.7 MB -> 0.7 MB"
# author = "David Buezas"
# version = "0.2.0"
# ///
# OrcaSlicer plugin: compresses the G-code when it is uploaded to the printer. An export to disk stays plain G-code.
# To turn it on: Process settings > Others > Slicing Pipeline Plugin = gcode-compress.
# Its options are in the plugin's configuration in OrcaSlicer, the same as the command's: see the README.
import json
import time

import orca
import gcode_compress


# the arguments of gcode_compress.compress(). null: the default of that compressor
DEFAULTS = {'compressor': 'heatshrink', 'window': None, 'lookahead': None, 'delta': True}


class GcodeCompress(orca.slicing.SlicingPipelineCapabilityBase):
  def get_name(self):
    return 'gcode-compress'

  def get_default_config(self):
    return dict(DEFAULTS)

  def execute(self, ctx):
    if ctx.step != orca.slicing.Step.psGCodePostProcess or ctx.host in ('', 'File'):
      return orca.ExecutionResult(orca.PluginResult.Skipped, 'not an upload', '')
    t0 = time.monotonic()
    with open(ctx.gcode_path, 'rb') as f: text = f.read()
    if gcode_compress.is_compressed(text):
      return orca.ExecutionResult(orca.PluginResult.Skipped, 'already compressed', '')
    try:
      options = {**DEFAULTS, **json.loads(self.get_config())}
      if options['compressor'] == 'none' and not options['delta']:
        return orca.ExecutionResult(orca.PluginResult.Skipped, 'compressor none without delta: nothing to do', '')
      out = gcode_compress.compress(text, **options)
    except (gcode_compress.CheckFailed, TypeError, ValueError) as e:  # the last two: bad options
      return orca.ExecutionResult(orca.PluginResult.FatalError, f'gcode-compress: {e}: not sent', '')
    with open(ctx.gcode_path, 'wb') as f: f.write(out)
    return orca.ExecutionResult(orca.PluginResult.Success, f'gcode-compress: {len(text)} -> {len(out)} bytes in '
                                f'{time.monotonic() - t0:.2f} s', '')


@orca.plugin
class Package(orca.base):
  def register_capabilities(self):
    orca.register_capability(GcodeCompress)
