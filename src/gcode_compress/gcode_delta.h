/*
  gcode_delta - G-code as templates and number differences. Marlin decodes it while it writes the file
  (Marlin/src/libs/gcode_delta.h), and gets the original file back byte for byte: a line is only encoded
  when it prints back exactly as it was.

  A line with numbers is a template (the line with each number taken out) and its numbers. G-code repeats a few
  templates ("G1 X# Y# E#", ";WIDTH:#", "G1 F#"), and each number is close to the same number in the last line of
  its template, so most lines take a few bytes.

  The work is here, not in Marlin: differences come in pairs of decimal digits, so Marlin adds and copies text, and
  never converts a number. And this side decides which templates Marlin keeps, and where in its memory. It knows
  the whole file, so it drops the one that is needed again last.

  The data starts with 0xD2. Then records:
    0x00-0x7F, values    1 to 8 lines of one template: bits 0-3 its slot, bits 4-6 the lines minus 1
    0x80 + slot, place, template, formats
                         a new template for a slot, at place * 4 in the 1024 bytes that Marlin has for them. What
                         was there, or in this slot, is gone. template: the line up to and including '\n', each number
                         replaced by a 0x01 byte; 1 to 6 numbers, at most 32 bytes. Its numbers start at 0
    0x90 + slot, k, format
                         number k (from 0) of a template gets another format, and starts at 0 again
    0xA0, n, n bytes     text as it is
  Value: the difference to the same number in the last line of this template, counted in units of its last decimal,
  without the sign of the number. In pairs of decimal digits, the last two first: each byte is the pair, -50 to 49
  (the last byte of a value: -50 to 76), plus 50; bit 7 is set when another pair follows. 0x7F before that: the
  number changes its sign, and starts at 0.
  Format: bits 0-3 decimals (0-9); bit 4 "trim": no zeros at the end of the decimals, and no '.' without
  decimals (170.340 -> "170.34", 2.000 -> "2"); bit 5 "no leading zero": ".5" for 0.5; bit 6: negative.
  The digits right after the letter that starts a line are part of the template ("G1", "M104").
  In Marlin's memory a template takes 1 byte, its text, and 14 bytes for each number.

  This code is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.
*/
#pragma once
#include <stddef.h>
#include <stdint.h>

// Encode in[0..n). Returns the data, for the caller to free(), and its size; NULL without memory.
uint8_t *gcode_delta_encode(const uint8_t *in, size_t n, size_t *size);

// Decode in[0..n) into out[0..cap), with the same result as Marlin. Returns the bytes written, or (size_t)-1 for bad
// data or a full output. For checking the encoder's output.
size_t gcode_delta_decode(const uint8_t *in, size_t n, uint8_t *out, size_t cap);
