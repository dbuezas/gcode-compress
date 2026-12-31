/*
  gcode_delta - G-code as templates and number differences. Marlin decodes it while it writes the file
  (Marlin/src/libs/gcode_delta.h), and gets the original file back byte for byte: a line is only encoded
  when it prints back exactly as it was.

  A line with numbers is a template (the line with each number taken out) and its numbers. G-code repeats a few
  templates ("G1 X# Y# E#", ";WIDTH:#", "G1 F#"), and each number is close to the same number in the line before. The
  differences go into bit fields: each template has up to 7 layouts, with the widths that suit its lines best. A
  slicer's E grows with the length of the move, so Marlin works out E from X and Y, and only what is left is sent.

  The hard work is here, not in Marlin. This side knows the whole file: it picks the layouts, which templates Marlin
  keeps, and where in its memory. It drops the one that is needed again last.

  The data starts with 0xD3. Then records:
    0x00-0xDF, lines     1, 2, 3, 4, 6, 10 or 24 lines (bits 5-7: which of these) from the template in slot (bits 0-4) on.
                         After a line comes one of the template that this one names as its follower
    0xE0, slot, place, follower, layouts, text; and with numbers: formats, move, second, widths
                         a new template for a slot, at place * 4 in the 1152 bytes that Marlin has for them.
                         What was there, or in this slot, is gone.
                         text: the line up to and including '\n', each number replaced by a 0x01 byte; at most 64 bytes
                         and 6 numbers. move: number X (Y comes next) + 8 * number E, or 0xFF. second: a bit for each
                         layout. widths: 1 to 17 bits for each number, for each of the up to 7 layouts
    0xE1, slot, k, format   number k (from 0) of a template gets another format
    0xE2, n, n bytes     text as it is
    0xE3, n, bytes       a line "; ", n (bits 0-6) base64 characters as 6 bits each, highest first, and "\n" (bit 7: "\r\n")
  Format: bits 0-3 decimals (0-9); bit 4 "trim": no zeros at the end of the decimals, and no '.' without decimals
  (170.340 -> "170.34", 2.000 -> "2"); bit 5 "no leading zero": ".5" for 0.5; bit 6 shared: X, Y or E, by the letter before
  it, else a number of this template; bit 7: it starts at 0 in every line (relative E).
  Line: the difference of each number to its last value, in units of its last decimal (for a number below 0: of its size).
    With layouts, a bit field, lowest bits first, up to a whole byte: 3 bits which layout, then the signed differences in its widths.
    A layout that is not there: the rest of that byte is not used, and bytes follow, as without layouts:
    7 bits each, the lowest first, bit 7: more; less half of what so many bits can hold.
  In a layout of a move X and Y are (if its bit in `second` is set) the differences to the dx and dy of the last move, and E
    is the difference to length * factor. All of this in 17 bits, more is cut off. A move as bytes has its differences as they
    are; one that needs more than 17 bits counts as 0 here. Length: get_length() in gcode_delta.c, / 2^shift.
    Then, if E grows, and by 8 or more less or more than length * factor, and shift < 10: factor = E's difference / length.
  At the start all numbers, dx, dy and the factor are 0.
  The digits right after the letter that starts a line are part of the template ("G1", "M104").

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
