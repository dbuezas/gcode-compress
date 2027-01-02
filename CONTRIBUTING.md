# Contributing

## Build and test

```
pip install . pytest
pytest tests
```

This needs a C compiler. Install again after every change in the C code. GitHub runs the same tests on Windows, macOS and Linux for every pull request.

## Before you open a pull request

1. **Get an independent review of the whole change, and fix what it finds.** If you work with AI, let a separate agent do it, one that did not write the code. If you do not, ask another person or review it yourself on another day.
2. In the pull request, say what changes and why, what the review found, and what you tested. "Not tested on a printer" is a fine answer, a missing one is not.

## Changes to the G-code delta

- **The format belongs to Marlin.** Printers decode it already, so a change needs Marlin's decoder first. An encoder may write only what [`gcode_delta.h`](src/gcode_compress/gcode_delta.h) describes. If the format changes, so does its first byte, and Marlin refuses the files that it cannot read. Most ideas do not need that: the data says itself what the templates are, and which widths the numbers have.
- **Never send a wrong file.** `compress()` decodes its own output and compares it with the input. That decoder is written from the description, and shares almost nothing with the encoder, so that it finds its errors.
- **Every bug gets a test** with the smallest input that shows it.
- **Measure size and time on many files**, from different slicers and with real profiles: walls, infill, supports, arcs, vase mode, several objects. A tiny change moves single files by about 1% up or down, so judge the mean. Give both figures, and the lines of code that they cost.
- **Test with more than one compiler, and with sanitizers** (`-fsanitize=address,undefined`). An error once showed only with gcc on Linux, and not with clang on macOS.

## Making a release

Every version has a [release on GitHub](https://github.com/dbuezas/gcode-compress/releases), not only a tag. A version on PyPI can never be replaced, only followed by a new one.

1. Merge what goes in, and wait until the checks of `main` pass.
2. Set the new version in `src/gcode_compress/__init__.py`, and in `orca/gcode-compress.py` twice: its own, and the exact version of the package in `dependencies`. OrcaSlicer keeps an installed package as long as the plugin accepts it, so only the exact version makes an update of the plugin also update the package. A test checks that all three are the same.
3. Commit it as "Release X.Y.Z" and push it with its tag:
   ```
   git commit -am "Release X.Y.Z"
   git tag vX.Y.Z
   git push origin main vX.Y.Z
   ```
4. GitHub builds and tests the packages on every system. Only if all pass, it publishes them on PyPI, without a password ([trusted publishing](https://docs.pypi.org/trusted-publishers/), environment `pypi`).
5. When the version is on [PyPI](https://pypi.org/project/gcode-compress/), install it from there, and compress a file with it.
6. Create the release on GitHub: `gh release create vX.Y.Z --verify-tag --title X.Y.Z --notes "..."`. Say in a few sentences what changes for users, and not how the code changed.
7. Update the plugin in OrcaSlicer as the README says, and look up the version of the installed package.
