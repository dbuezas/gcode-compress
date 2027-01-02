# gcode-compress

Compresses G-code for Marlin's binary file transfer (`M28 B1`), so an upload over WiFi or serial takes a
fraction of the time. Marlin decodes it while it writes the file: the file on the SD card is the original
G-code, byte for byte.

| 3DBenchy                       | size    |      |
|--------------------------------|---------|------|
| uncompressed G-code            | 3627 KB |      |
| **G-code delta (default)**     | 295 KB  | 12x  |
| G-code delta, `--low-ram`      | 375 KB  | 10x  |
| `--compressor=heatshrink`      | 1723 KB | 2.1x |

It takes a fraction of a second. Before it writes anything, it decodes the data the way Marlin does and
compares it with the original. If they differ, it fails, the slicer sends nothing,
and the command keeps a copy of the G-code in `~/.gcode-compress/`.

The printer needs a Marlin with `BINARY_FILE_TRANSFER`, and a host that sends the file with that protocol.

**G-code delta is not in the official Marlin yet.** It needs the changes of
[this pull request](https://github.com/MarlinFirmware/Marlin/pull/29171), with
`BINARY_FILE_TRANSFER_GCODE_DELTA` turned on. Any other Marlin with `BINARY_FILE_TRANSFER` needs
`--compressor=heatshrink`.

Hosts that send it:

- [Marlink](https://github.com/dbuezas/marlink) (WiFi, on an ESP32 or ESP8266): upload from the slicer as usual.
- USB or serial: `buildroot/share/scripts/MarlinBinaryProtocol.py` from the same
  [pull request](https://github.com/MarlinFirmware/Marlin/pull/29171). The one in the official Marlin has no
  command line yet. It needs `pip install pyserial`:
  `python MarlinBinaryProtocol.py /dev/ttyUSB0 file.gcode --baud=250000`.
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

Enter the full path of the `gcode-compress` command as a post-processing script:

- PrusaSlicer and SuperSlicer: Print Settings > Output options > Post-processing scripts, in Expert mode.
- OrcaSlicer and Bambu Studio: Process > Others > Post-processing scripts, in Advanced mode.

`which gcode-compress` shows the path, on Windows `where.exe gcode-compress`. Options go after it. A path with
spaces needs quotes:

```
/Users/me/.local/bin/gcode-compress --compressor=heatshrink
"C:\Users\John Smith\.local\bin\gcode-compress.exe" --compressor=heatshrink
```

These slicers say whether the file is uploaded or exported (`SLIC3R_PP_HOST`). Only an upload is compressed:
an exported file stays plain G-code, so other tools can still read it.

### OrcaSlicer plugin (no install needed)

OrcaSlicer 2.5 and later can run Python plugins, and install their packages by themselves:

1. Download [`gcode-compress.py`](https://github.com/dbuezas/gcode-compress/blob/main/orca/gcode-compress.py) (the button "Download raw file").
2. Plugins > Install local plugin: choose that file. Then turn it on.
3. Process settings > Others > Slicing Pipeline Plugin, in Advanced mode: `gcode-compress`.

To update it, install the new file the same way and restart OrcaSlicer: that also brings the new package. Do not turn
the plugin on before the restart: Windows cannot replace the package while OrcaSlicer uses it.

It compresses uploads with the default options. To change them, edit the plugin's configuration in the Plugins
dialog. They are the same as the [command's](#options):

```json
{ "compressor": "delta", "low_ram": false }
```

### Other slicers

Run it on the G-code before the upload: `gcode-compress file.gcode` compresses in place,
`gcode-compress in.gcode out.gcode` writes a new file. Cura's post-processing scripts work on text lines, so
it cannot run there.

## Options

```
--compressor=delta|heatshrink   delta: G-code delta, the default
                                heatshrink (window 8, lookahead 4): for a Marlin without G-code delta
--low-ram                       for a Marlin with BINARY_FILE_TRANSFER_GCODE_DELTA_LOW_RAM (1.9 KB of RAM, not 9.6).
                                Every Marlin with G-code delta can take these files, but they are bigger.
                                Not with --compressor=heatshrink, which always needs little RAM
```

## The format

A 7-byte header and the data. The header: `0, 'G', 'C'`, then `'N', 0, 0, 1` for G-code delta or `'H', 8, 4, 0` for
heatshrink (its window and lookahead bits). The host reads the header, puts the format in the OPEN packet, and sends
the data as it is.

- G-code delta ([gcode_delta.h](https://github.com/dbuezas/gcode-compress/blob/main/src/gcode_compress/gcode_delta.h)): each line becomes a template (the line
  without its numbers) and the differences of its numbers, in as few bits as they need. Marlin works out E from the
  length of the move, so only what is left of it is sent. A move that is like one of the last 1872 (the wall next to it, the
  layer below) is sent as the difference to that one. Such moves are parallel, so a different length is only sent once,
  not for X and for Y.
  Marlin has a small memory that the data itself fills: with the templates, and for each one a table of what a line can be (how
  many bits each number has, and which template comes next). A few bits choose one of them. So the compressor can get
  better, and its files still work with the same Marlin.
  With `--low-ram` only the last 4 moves count, and there is room for fewer templates. The rest is the same.
  The first byte is the version of the format: Marlin refuses data that it does not know.
- Heatshrink ([heatshrink.h](https://github.com/dbuezas/gcode-compress/blob/main/src/gcode_compress/heatshrink.h)): LZSS.

## In Python

```python
import gcode_compress
data = gcode_compress.compress(open('a.gcode', 'rb').read())   # default: G-code delta
```

## Contributing

How to build, test, change and release it: [CONTRIBUTING.md](https://github.com/dbuezas/gcode-compress/blob/main/CONTRIBUTING.md).

## License

LGPL 2.1 or later.
