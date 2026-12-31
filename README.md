# gcode-compress

Compresses G-code for Marlin's binary file transfer (`M28 B1`), so an upload over WiFi or serial takes a
fraction of the time. Marlin decodes it while it writes the file: the file on the SD card is the original
G-code, byte for byte.

| 3DBenchy                               | size    |
|----------------------------------------|---------|
| uncompressed G-code                    | 3627 KB |
| heatshrink 13                          | 1448 KB |
| G-code delta                           | 864 KB  |
| G-code delta + heatshrink 13 (default) | 702 KB  |

On a MacBook Air M5 it takes about 0.05 s for Benchy. Before it writes anything, it decodes the data the way Marlin does and
compares it with the original. If they differ, it fails, and the slicer sends nothing.

The printer needs a Marlin with `BINARY_FILE_TRANSFER` and the decoders for the format (heatshrink, G-code
delta), and a host that sends the file with that protocol. A Marlin that cannot take a format refuses the
upload and says which option to change.

Hosts that send it:

- ESP3D (WiFi): its `/upload_serial` upload.
- USB or serial: Marlin's `buildroot/share/scripts/MarlinBinaryProtocol.py`
  (`python MarlinBinaryProtocol.py /dev/ttyUSB0 file.gcode --baud=250000`).
- Not OctoPrint itself: it sends files to the SD card as text (`M28`), so a compressed file would arrive as
  garbage.

## Install

```sh
pipx install gcode-compress      # or: uv tool install gcode-compress, or: pip install gcode-compress
```

There are ready-built wheels for Windows, macOS and Linux (x86-64 and ARM, also 32-bit ARM such as a
Raspberry Pi, and musl such as Alpine). Elsewhere, pip builds the C module from source: it needs a C compiler.

## Use it in a slicer

### PrusaSlicer, OrcaSlicer, Bambu Studio, SuperSlicer

Post-processing scripts (PrusaSlicer: Print Settings > Output options; Orca and Bambu: Process > Others): the full path of the `gcode-compress` command
(`which gcode-compress`; on Windows, `where gcode-compress` gives a `.exe`). Options go after it:

```
/Users/me/.local/bin/gcode-compress --compressor=heatshrink --window=8
```

These slicers say whether the file is uploaded or exported (`SLIC3R_PP_HOST`). Only an upload is compressed:
an exported file stays plain G-code, so other tools can still read it.

### OrcaSlicer plugin (no install needed)

OrcaSlicer 2.5 and later can run Python plugins, and install their packages by themselves:

1. Plugins > Install local plugin: [`orca/gcode-compress.py`](orca/gcode-compress.py). Then turn it on.
2. Process settings > Others > Slicing Pipeline Plugin: `gcode-compress`.

It compresses uploads with the default options. To change them, edit the plugin's configuration in the Plugins
dialog. They are the same as the [command's](#options), and `null` means the default:

```json
{ "compressor": "heatshrink", "window": null, "lookahead": null, "delta": true }
```

With a fast connection, such as SPI and good WiFi, `"compressor": "none"` (G-code delta alone) is nearly as fast.

### Other slicers

Run it on the G-code before the upload: `gcode-compress file.gcode` compresses in place,
`gcode-compress in.gcode out.gcode` writes a new file. Cura's post-processing scripts work on text lines, so
it cannot run there.

## Options

```
--compressor=heatshrink|none   default heatshrink
--window=N        heatshrink window bits, 4-15 (default 13).
                  Marlin needs at least this window: BINARY_FILE_TRANSFER_HEATSHRINK_WINDOW (8 if not set)
--lookahead=N     heatshrink lookahead bits, 3 to window - 1 (default 5, 4 for window 8 or less)
--delta | --no-delta   G-code delta data first (default --delta): needs BINARY_FILE_TRANSFER_GCODE_DELTA
```

## The format

A 7-byte header and the data. The header: `0, 'G', 'C'`, the compressor (`'H'` heatshrink, `'N'` none),
the window and lookahead bits (0 if none), 1 for G-code delta data (else 0). The host reads the
header, puts the format in the OPEN packet, and sends the data as it is.

- G-code delta ([gcode_delta.h](src/gcode_compress/gcode_delta.h)): each line becomes a template (the line
  without its numbers) and the differences of its numbers, in pairs of decimal digits: Marlin only adds and copies
  digits. Version 0.3 changed it: files of 0.3 need a Marlin with the decoder for them, and that Marlin refuses files
  of 0.2.
- Heatshrink ([heatshrink.h](src/gcode_compress/heatshrink.h)): LZSS with the given window and lookahead.

## In Python

```python
import gcode_compress
data = gcode_compress.compress(open('a.gcode', 'rb').read())   # default: G-code delta + heatshrink 13
```

## Making a release

1. Set the version in `pyproject.toml`, `src/gcode_compress/__init__.py` and `orca/gcode-compress.py`.
2. Push a tag `vX.Y.Z`. The `wheels` workflow builds and tests the wheels on every platform and publishes them
   to PyPI (trusted publishing: set up once on pypi.org for this repo, environment `pypi`).

## License

LGPL 2.1 or later.
