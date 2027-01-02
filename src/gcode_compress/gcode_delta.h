/*
  gcode_delta - G-code as templates and number differences. Marlin decodes it while it writes the file
  (Marlin/src/libs/gcode_delta.h), and gets the original file back byte for byte: a line is only encoded
  when it prints back exactly as it was.

  A line with numbers is a template (the line with each number taken out) and its numbers. G-code repeats a few
  templates ("G1 X# Y# E#", ";WIDTH:#", "G1 F#"), and each number is close to the same number in the line before. The
  differences go into bit fields: each template has up to 7 layouts, with the widths that suit its lines best. A
  slicer's E grows with the length of the move, so Marlin works out E from X and Y, and only what is left is sent.

  A move is often like one a little earlier: a wall next to another one, the same line in the layer below. So Marlin keeps
  the last 2048 moves, and the data says which one comes close. Such moves are parallel, but often not as long as each
  other: what the longer axis is off says how much the other one is, so only a small rest is left of that one.

  The hard work is here, not in Marlin. This side knows the whole file: it picks the layouts, the old moves, which templates
  Marlin keeps, and where in its memory. It drops the one that is needed again last.

  The data starts with 0xE7: the lines are a stream of bits, the lowest first in each byte. Then records. The first byte of
  each, and the count of lines, are 8 bits of the stream; what else a record has starts at the next whole byte, and ends at one.
    0x00-0xDF, lines     1 to 6 lines (bits 5-7: 0 to 5), or as many as the next 8 bits say (6; 0: 256), from the template in slot
                         (bits 0-4) on. After a line comes one of the template that this one names as its follower
    0xE0, slot, place, follower, text; and with numbers: formats, constants, move, layouts, constants
                         a new template for a slot (bits 0-4), at place * 4 in the 1088 bytes that Marlin has for
                         them. What was there, or in this slot, is gone.
                         slot, bits 5-7: how many layouts. follower (bits 0-4), bit 5: a move, or with one number: it moves
                         the factor; bit 6: with constants; bit 7: place + 256.
                         text: the line up to and including '\n', each number replaced by a 0x01 byte. At most 48 bytes and 6
                         numbers; the other bytes + 12 for each number: at most 88; the whole record: at most 64.
                         constants: how many, 1 to 13; and at the end each of them, 4 bytes, the lowest first, signed: twice
                         its value, + 1 if it is not a difference but what the number becomes. Not for a move.
                         move: number X (Y comes next) + 8 * number E, 7: no E (a travel, an arc). Or 4 bytes: slope.
                         A layout: (5 * numbers + 9) / 8 bytes, the lowest first: bits 0-1 predictor; then 5 bits for each
                         number: 15 to 31: 32 - its width; 14: always 0; 1 to 13: that constant
    0xE1, slot + 32 * k, format   number k (from 0) of a template gets another format
    0xE1, 0xE0, n        the first two of E's ten digits become n: for a jump that is too big for a difference
    0xE8-0xEF, n         the older move is now the move (bits 0-2) * 256 + n + 1 back
                         (data made for little RAM: never more than 4 back)
    0xE2, n, n bytes     text as it is, up to 60 bytes
    0xFF                 nothing: the rest of this byte is not used. The end is filled up with ones
  Format: bits 0-3 digits before the '.' (1-10; the others of the 10 are the decimals); bit 4 "trim": no zeros at the end of the
  decimals, and no '.' without decimals (170.340 -> "170.34", 2.000 -> "2"), not with 10 digits before the '.'; bit 5 "no leading
  zero": ".5" for 0.5; bit 6: it starts at 0 in every line (relative E); bit 7: a number of this template, else X, Y or E of all
  moves, by the letter before it. 0xE1 does not change bit 7.
  Line: the difference of each number to its last value, in units of its last decimal (for a number below 0: of its size).
    With layouts: 3 bits which one, then the signed differences in its widths. A layout that is not there: bytes follow (at any
    bit), as without layouts: 7 bits each, the lowest first, bit 7: more; less half of what so many bits can hold.
  In a layout of a move X and Y are as they are, or with a predictor (not 0) what is left after an older move (x, y): the one 4 back,
    or what 0xE8 says; of its numbers the low 16 bits are kept, signed. What is left of its longer axis comes first (X, if they are
    the same): r. The other one goes along in the same direction: it is predicted as y + r * y / x, rounded to 0 (x: the longer one;
    r * y in 32 bits, signed; x = 0: y).
    And E is the difference to length * factor. In bytes the differences are as they are.
    All of this in 32 bits, more is cut off, also in the squares for the length (a move of 65.536 mm or more with 3 decimals gets a
    wrong one, but the same in the encoder). Length: get_length() / 2^shift; length * factor is rounded to the nearest.
    Then, if E's difference is more than 8 below length * factor, or 8 or more above: if it is 0, factor = 0; if E grows, and shift < 10,
    factor = E's difference / length; and base = factor.
  A template whose one number moves the factor (";WIDTH:0.45"): this number starts at 0. Its predictor: 1: its last difference; 2: the
    same, negative. After it: factor = base + (the number - what it was when base was set) * slope / 2^16, rounded down.
  At the start all numbers, the moves and the factor are 0.

  This code is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.
*/
#pragma once
#include <stddef.h>
#include <stdint.h>

// Encode in[0..n). low_ram: for a Marlin that keeps only 4 moves; any Marlin can decode it, but it is bigger.
// Returns the data, for the caller to free(), and its size; NULL without memory.
uint8_t *gcode_delta_encode(const uint8_t *in, size_t n, int low_ram, size_t *size);

// Decode in[0..n) into out[0..cap), with the same result as Marlin. Returns the bytes written, or (size_t)-1 for bad
// data or a full output. For checking the encoder's output.
size_t gcode_delta_decode(const uint8_t *in, size_t n, uint8_t *out, size_t cap);

// Does in[0..n) decode to text[0..size)? Without room for a copy of the text, and faster than gcode_delta_decode() and memcmp().
int gcode_delta_check(const uint8_t *in, size_t n, const uint8_t *text, size_t size);
