"""The OrcaSlicer plugin, with a stand-in for the module that OrcaSlicer gives it."""
import importlib.util
import json
import pathlib
import sys
import types

import pytest

from test_roundtrip import TEXT

PLUGIN = pathlib.Path(__file__).parent.parent / 'orca' / 'gcode-compress.py'


@pytest.fixture
def run(tmp_path, monkeypatch):
  class Base:
    def get_config(self): return self.config

  orca = types.ModuleType('orca')
  orca.base = object
  orca.plugin = lambda c: c
  orca.slicing = types.SimpleNamespace(SlicingPipelineCapabilityBase=Base,
                                       Step=types.SimpleNamespace(psGCodePostProcess=1))
  orca.PluginResult = types.SimpleNamespace(Success='success', Skipped='skipped', FatalError='fatal')
  orca.ExecutionResult = lambda status, message, data: (status, message)
  monkeypatch.setitem(sys.modules, 'orca', orca)
  spec = importlib.util.spec_from_file_location('orca_plugin', PLUGIN)
  plugin = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(plugin)

  def run(config='{}', host='OctoPrint'):
    f = tmp_path / 'a.gcode'
    f.write_bytes(TEXT)
    capability = plugin.GcodeCompress()
    capability.config = config if isinstance(config, str) else json.dumps(config)
    status, message = capability.execute(types.SimpleNamespace(step=1, host=host, gcode_path=str(f)))
    return status, message, f.read_bytes()
  run.defaults = plugin.GcodeCompress().get_default_config()
  return run


def test_defaults(run):
  for config in ('{}', run.defaults):   # before and after they were saved
    status, _, out = run(config)
    assert status == 'success' and out[:7] == b'\x00GCN\x00\x00\x01'


@pytest.mark.parametrize('config, header', [
  ({'compressor': 'heatshrink'}, b'\x00GCH\x0d\x05\x01'),   # the default until 0.3: in saved configurations
  ({'compressor': 'none'}, b'\x00GCN\x00\x00\x01'),
  ({'window': 8}, b'\x00GCH\x08\x04\x01'),
  ({'delta': False}, b'\x00GCH\x0d\x05\x00'),
  ({'compressor': 'heatshrink', 'window': 8}, b'\x00GCH\x08\x04\x01'),
])
def test_options(run, config, header):
  status, _, out = run(config)
  assert status == 'success' and out[:7] == header


@pytest.mark.parametrize('config', [{'compressor': 'zip'}, {'window': 99}, {'window': '13'}, {'compresor': 'none'}, '[1]'])
def test_bad_options_send_nothing(run, config):
  status, message, out = run(config)
  assert status == 'fatal' and 'not sent' in message and out == TEXT


def test_stays_plain(run):
  assert run({'compressor': 'none', 'delta': False})[::2] == ('skipped', TEXT)
  assert run(host='File')[::2] == ('skipped', TEXT)
