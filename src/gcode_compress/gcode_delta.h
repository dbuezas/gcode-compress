/*
  gcode_delta - G-code as templates and number differences. Marlin decodes it while it writes the file
  (Marlin/src/libs/gcode_delta.h), and gets the original file back byte for byte: a line is only encoded
  when it prints back exactly as it was.

  A line with numbers is a template (the line with each number taken out) and its numbers. Both sides keep
  32 slots of templates; the encoder says which slot a new template goes in (an empty one, else the one
  unused longest). A line whose template is in a slot is sent as the slot and its numbers, each as the
  difference to that number in the last line of the same template. G-code repeats a few templates ("G1 X# Y# E#", ";WIDTH:#", "G1 F#"), and the differences
  are small, so most lines take a few bytes.

  Records:
    0x00, text up to and including '\n'     a line as it is (the last one may end without '\n')
    0x80 + i, template, per number: format, value
                                            a new template, in slot i (0-31), in place of the one there.
                                            template: the line up to and including '\n', each number
                                            replaced by a 0x01 byte; 1 to 6 numbers, at most 32 bytes
    0x40 + i, values                        the template in slot i
    0x60 + i, changed, formats, values      the same, and the numbers whose bit k is set in "changed" (number k
                                            of the line) get a new format: one format byte each, in order
  value: zigzag varint of the number as an integer at its decimals (143.068 at 3 decimals -> 143068), minus
  the same number of the last line of this template; the number itself in a new template, and for a number
  with a new format.
  The digits right after the letter that starts a line are part of the template ("G1", "M104").
  Format of a number: bits 0-3 decimals (0-9); bit 4 "trim": no zeros at the end of the decimals, and no '.'
  without decimals (170.340 -> "170.34", 2.000 -> "2"); bit 5 "no leading zero": ".5" for 0.5.

  This code is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.
*/
#pragma once
#include <stddef.h>
#include <stdint.h>

// Encode in[0..n) into out, which must hold 2 * n + 1 bytes (a line is never longer than as text, which
// costs 1 byte more). Returns the bytes written.
size_t gcode_delta_encode(const uint8_t *in, size_t n, uint8_t *out);

// Decode in[0..n) into out[0..cap), the same way as Marlin. Returns the bytes written, or (size_t)-1 for bad
// data or a full output. For checking the encoder's output.
size_t gcode_delta_decode(const uint8_t *in, size_t n, uint8_t *out, size_t cap);
