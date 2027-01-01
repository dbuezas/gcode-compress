import pytest

from gcode_compress import compress
from gcode_compress.cli import main
from test_roundtrip import TEXT


def test_in_place_upload(tmp_path, monkeypatch):
  f = tmp_path / 'a.gcode'
  f.write_bytes(TEXT)
  monkeypatch.setenv('SLIC3R_PP_HOST', 'OctoPrint')
  assert main([str(f)]) == 0
  out = f.read_bytes()
  assert out[:7] == b'\x00GCN\x00\x00\x01'
  assert main([str(f)]) == 0            # already compressed: left as it is
  assert f.read_bytes() == out


def test_export_stays_plain(tmp_path, monkeypatch):
  f = tmp_path / 'a.gcode'
  f.write_bytes(TEXT)
  for host in ('File', ''):
    monkeypatch.setenv('SLIC3R_PP_HOST', host)
    assert main([str(f)]) == 0
    assert f.read_bytes() == TEXT


def test_no_host_compresses(tmp_path, monkeypatch):
  monkeypatch.delenv('SLIC3R_PP_HOST', raising=False)
  f, g = tmp_path / 'a.gcode', tmp_path / 'b.gcode'
  f.write_bytes(TEXT)
  assert main(['--compressor=heatshrink', str(f), str(g)]) == 0
  assert g.read_bytes()[:7] == b'\x00GCH\x08\x04\x00'
  assert f.read_bytes() == TEXT


def test_low_ram(tmp_path, monkeypatch):
  monkeypatch.delenv('SLIC3R_PP_HOST', raising=False)
  f, g = tmp_path / 'a.gcode', tmp_path / 'b.gcode'
  f.write_bytes(TEXT)
  assert main(['--low-ram', str(f), str(g)]) == 0
  assert g.read_bytes() == compress(TEXT, low_ram=True) != compress(TEXT)


def test_low_ram_is_only_for_delta(tmp_path, monkeypatch):
  monkeypatch.delenv('SLIC3R_PP_HOST', raising=False)
  f = tmp_path / 'a.gcode'
  f.write_bytes(TEXT)
  with pytest.raises(SystemExit): main(['--low-ram', '--compressor=heatshrink', str(f)])
  assert f.read_bytes() == TEXT
