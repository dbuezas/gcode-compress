# /// script
# dependencies = ["gcode-compress>=0.1"]
# [tool.orcaslicer.plugin]
# name = "gcode-compress"
# description = "Compress G-code uploads for Marlin's binary file transfer (deflate 15 + G-code delta): Benchy 3.7 MB -> 0.6 MB"
# author = "David Buezas"
# version = "0.1.0"
# ///
# OrcaSlicer plugin: compresses the G-code when it is uploaded to the printer. An export to disk stays plain G-code.
# To turn it on: Process settings > Others > Slicing Pipeline Plugin = gcode-compress.
# It takes the default options (the smallest files). For other options (a Marlin without deflate or G-code
# delta), use the gcode-compress command as a post-processing script instead: see the README.
import time

import orca
import gcode_compress


class GcodeCompress(orca.slicing.SlicingPipelineCapabilityBase):
  def get_name(self):
    return 'gcode-compress'

  def execute(self, ctx):
    if ctx.step != orca.slicing.Step.psGCodePostProcess or ctx.host in ('', 'File'):
      return orca.ExecutionResult(orca.PluginResult.Skipped, 'not an upload', '')
    t0 = time.monotonic()
    with open(ctx.gcode_path, 'rb') as f: text = f.read()
    if gcode_compress.is_compressed(text):
      return orca.ExecutionResult(orca.PluginResult.Skipped, 'already compressed', '')
    try:
      out = gcode_compress.compress(text)
    except gcode_compress.CheckFailed as e:
      return orca.ExecutionResult(orca.PluginResult.FatalError, f'gcode-compress: {e}: not sent', '')
    with open(ctx.gcode_path, 'wb') as f: f.write(out)
    return orca.ExecutionResult(orca.PluginResult.Success, f'gcode-compress: {len(text)} -> {len(out)} bytes in '
                                f'{time.monotonic() - t0:.2f} s', '')


@orca.plugin
class Package(orca.base):
  def register_capabilities(self):
    orca.register_capability(GcodeCompress)
