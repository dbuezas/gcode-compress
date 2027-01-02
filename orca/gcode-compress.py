# /// script
# dependencies = ["gcode-compress==0.6.2"]
# [tool.orcaslicer.plugin]
# name = "gcode-compress"
# description = "Compress G-code uploads for Marlin's binary file transfer (G-code delta): Benchy 3.6 MB -> 0.34 MB"
# author = "David Buezas"
# version = "0.6.2"
# ///
# OrcaSlicer plugin: compresses the G-code when it is uploaded to the printer. An export to disk stays plain G-code.
# To turn it on: Process settings > Others > Slicing Pipeline Plugin = gcode-compress.
# Its options are in the plugin's configuration in OrcaSlicer, the same as the command's: see the README.
import json
import time

import orca
import gcode_compress


# the arguments of gcode_compress.compress().
DEFAULTS = {'compressor': 'delta', 'low_ram': False}


class GcodeCompress(orca.slicing.SlicingPipelineCapabilityBase):
  def get_name(self):
    return 'gcode-compress'

  def get_default_config(self):
    return dict(DEFAULTS)

  def on_load(self):  # after an update the app keeps running the old package until it restarts
    with open(__file__, encoding='utf-8') as f: wanted = f'"gcode-compress=={gcode_compress.__version__}"' in f.read()
    if not wanted:
      orca.host.ui.push_notification(orca.host.ui.NotificationLevel.WarningNotificationLevel,
                                     'gcode-compress is updated. Restart OrcaSlicer to use the new version.')

  def execute(self, ctx):
    if ctx.step != orca.slicing.Step.psGCodePostProcess or ctx.host in ('', 'File'):
      return orca.ExecutionResult(orca.PluginResult.Skipped, 'not an upload', '')
    t0 = time.monotonic()
    with open(ctx.gcode_path, 'rb') as f: text = f.read()
    if gcode_compress.is_compressed(text):
      return orca.ExecutionResult(orca.PluginResult.Skipped, 'already compressed', '')
    try:
      options = {**DEFAULTS, **json.loads(self.get_config())}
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
