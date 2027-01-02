# Contributing

## Releases

Every version has a [release on GitHub](https://github.com/dbuezas/gcode-compress/releases), not only a tag:

1. Set the version in `src/gcode_compress/__init__.py` and `orca/gcode-compress.py`, and commit it as "Release X.Y.Z".
2. Push the tag `vX.Y.Z`. GitHub builds and tests the wheels on every system, and publishes them on PyPI only if all pass.
3. When the version is on PyPI, create the release from that tag. Say in a few sentences what changes for users.
