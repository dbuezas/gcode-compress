# The C module: the encoders and decoders.
from setuptools import Extension, setup

setup(
  ext_modules=[Extension(
    'gcode_compress._native',
    sources=['src/gcode_compress/_native.c', 'src/gcode_compress/gcode_delta.c', 'src/gcode_compress/heatshrink.c'],
    depends=['src/gcode_compress/gcode_delta.h', 'src/gcode_compress/heatshrink.h'],  # puts them in the sdist
    py_limited_api=True,
  )],
  options={'bdist_wheel': {'py_limited_api': 'cp39'}},
)
