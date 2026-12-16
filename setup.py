# The C module. optional: where it does not build, the package still installs and uses _pure.py.
from setuptools import Extension, setup

setup(
  ext_modules=[Extension(
    'gcode_compress._native',
    sources=['src/gcode_compress/_native.c', 'src/gcode_compress/gcode_delta.c', 'src/gcode_compress/heatshrink.c'],
    py_limited_api=True,
    optional=True,
  )],
  options={'bdist_wheel': {'py_limited_api': 'cp39'}},
)
