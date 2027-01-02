/*
  _native - the C encoders and decoders for Python.

  This code is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.
*/
#define PY_SSIZE_T_CLEAN
#define Py_LIMITED_API 0x03090000
#include <Python.h>
#include <stdlib.h>

#include "gcode_delta.h"
#include "heatshrink.h"

// buf[0..n) as bytes, then free buf; (size_t)-1 gives None
static PyObject *to_bytes(uint8_t *buf, size_t n) {
  PyObject *r;
  if (n == (size_t)-1) { r = Py_None; Py_INCREF(r); }
  else r = PyBytes_FromStringAndSize((const char *)buf, (Py_ssize_t)n);
  free(buf);
  return r;
}

static PyObject *delta_encode(PyObject *self, PyObject *args) {
  const uint8_t *in; Py_ssize_t n; int low_ram;
  if (!PyArg_ParseTuple(args, "y#p", &in, &n, &low_ram)) return NULL;
  uint8_t *out;
  size_t k;
  Py_BEGIN_ALLOW_THREADS
  out = gcode_delta_encode(in, (size_t)n, low_ram, &k);
  Py_END_ALLOW_THREADS
  if (!out) return PyErr_NoMemory();
  return to_bytes(out, k);
}

static PyObject *delta_decode(PyObject *self, PyObject *args) {
  const uint8_t *in; Py_ssize_t n, max;
  if (!PyArg_ParseTuple(args, "y#n", &in, &n, &max)) return NULL;
  if (max < 0) { PyErr_SetString(PyExc_ValueError, "max is negative"); return NULL; }
  uint8_t *out = malloc((size_t)max + 1);
  if (!out) return PyErr_NoMemory();
  size_t k;
  Py_BEGIN_ALLOW_THREADS
  k = gcode_delta_decode(in, (size_t)n, out, (size_t)max);
  Py_END_ALLOW_THREADS
  return to_bytes(out, k);
}

static PyObject *delta_check(PyObject *self, PyObject *args) {
  const uint8_t *in, *text; Py_ssize_t n, size; int low_ram;
  if (!PyArg_ParseTuple(args, "y#y#p", &in, &n, &text, &size, &low_ram)) return NULL;
  int ok;
  Py_BEGIN_ALLOW_THREADS
  ok = gcode_delta_check(in, (size_t)n, text, (size_t)size, low_ram);
  Py_END_ALLOW_THREADS
  return PyBool_FromLong(ok);
}

static PyObject *hs_encode(PyObject *self, PyObject *args) {
  const uint8_t *in; Py_ssize_t n; unsigned W, L;
  if (!PyArg_ParseTuple(args, "y#II", &in, &n, &W, &L)) return NULL;
  uint8_t *out = malloc((size_t)n + (size_t)n / 8 + 8);
  if (!out) return PyErr_NoMemory();
  size_t k;
  Py_BEGIN_ALLOW_THREADS
  k = heatshrink_encode(in, (size_t)n, W, L, out);
  Py_END_ALLOW_THREADS
  if (k == (size_t)-1) { free(out); return PyErr_NoMemory(); }
  return to_bytes(out, k);
}

static PyObject *hs_decode(PyObject *self, PyObject *args) {
  const uint8_t *in; Py_ssize_t n, max; unsigned W, L;
  if (!PyArg_ParseTuple(args, "y#IIn", &in, &n, &W, &L, &max)) return NULL;
  if (max < 0) { PyErr_SetString(PyExc_ValueError, "max is negative"); return NULL; }
  uint8_t *out = malloc((size_t)max + 1);
  if (!out) return PyErr_NoMemory();
  size_t k;
  Py_BEGIN_ALLOW_THREADS
  k = heatshrink_decode(in, (size_t)n, W, L, out, (size_t)max);
  Py_END_ALLOW_THREADS
  return to_bytes(out, k);
}

static PyMethodDef methods[] = {
  {"delta_encode", delta_encode, METH_VARARGS, "delta_encode(data, low_ram) -> G-code delta data"},
  {"delta_decode", delta_decode, METH_VARARGS, "delta_decode(data, max) -> G-code, None if bad or longer than max"},
  {"delta_check", delta_check, METH_VARARGS, "delta_check(data, text, low_ram) -> does data decode to text?"},
  {"heatshrink_encode", hs_encode, METH_VARARGS, "heatshrink_encode(data, window, lookahead) -> bytes"},
  {"heatshrink_decode", hs_decode, METH_VARARGS, "heatshrink_decode(data, window, lookahead, max) -> bytes, None if longer than max"},
  {NULL, NULL, 0, NULL}
};

static struct PyModuleDef module = { PyModuleDef_HEAD_INIT, "_native", NULL, -1, methods };

PyMODINIT_FUNC PyInit__native(void) { return PyModule_Create(&module); }
