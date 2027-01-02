"""The OrcaSlicer plugin, with a stand-in for the module that OrcaSlicer gives it."""
import importlib.util
import json
import pathlib
import sys
import types

import pytest

from gcode_compress import __version__, compress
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
  run.plugin = plugin
  return run


def test_defaults(run):
  for config in ('{}', run.defaults):   # before and after they were saved
    status, _, out = run(config)
    assert status == 'success' and out[:7] == b'\x00GCN\x00\x00\x01'


@pytest.mark.parametrize('config', [{'low_ram': True}, {'compressor': 'heatshrink'}])
def test_options(run, config):
  status, _, out = run(config)
  assert status == 'success' and out == compress(TEXT, **config) != compress(TEXT)


@pytest.mark.parametrize('config', [{'compressor': 'zip'}, {'low_rm': True}, {'compressor': 'heatshrink', 'low_ram': True}, '[1]'])
def test_bad_options_send_nothing(run, config):
  status, message, out = run(config)
  assert status == 'fatal' and 'not sent' in message and out == TEXT


def test_stays_plain(run):
  assert run(host='File')[::2] == ('skipped', TEXT)


def test_the_plugin_asks_for_exactly_this_package():  # with less, an update of the plugin keeps the old package
  text = PLUGIN.read_text(encoding='utf-8')
  assert f'# version = "{__version__}"\n' in text
  assert f'# dependencies = ["gcode-compress=={__version__}"]\n' in text


@pytest.mark.parametrize('running, notices', [(__version__, 0), ('0.0', 1)])
def test_asks_for_a_restart_after_an_update(run, monkeypatch, running, notices):
  shown = []
  ui = types.SimpleNamespace(push_notification=lambda level, text: shown.append(text),
                             NotificationLevel=types.SimpleNamespace(WarningNotificationLevel=1))
  monkeypatch.setattr(run.plugin.orca, 'host', types.SimpleNamespace(ui=ui), raising=False)
  monkeypatch.setattr(run.plugin.gcode_compress, '__version__', running)
  run.plugin.GcodeCompress().on_load()
  assert len(shown) == notices
