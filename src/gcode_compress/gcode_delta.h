/*
  gcode_delta - G-code as templates and number differences. Marlin decodes it while it writes the file
  (Marlin/src/libs/gcode_delta.h), and gets the original file back byte for byte: a line is only encoded
  when it prints back exactly as it was.

  The hard work is here, not in Marlin. This side knows the whole file: it picks the templates, the entries of each one (the
  widths of the differences, together with the line that comes next), the older moves, and where in Marlin's memory all of it
  goes. It drops the template that is needed again last. It can get better without a new Marlin.

  A line with numbers is a template (the line with each number taken out) and the differences of its numbers. X, Y and E of all
  moves are the same three numbers for all templates. Marlin works out E from the length of the move, and a move is often like an
  older one, so only what is left of them is in the data.

  The decoder has a memory of words, and the data writes what it wants there: the templates, which numbers they have, and which
  widths their differences. So all of that can change without a new decoder. Nothing in this memory can make the decoder read or
  write outside: it is not checked when it comes in, only bounded where it is used.

  The data: the byte 0xE8 (another one: another format). Then a stream of bits, the lowest first in each byte; nothing starts at a
  whole byte. The decoder is always in a slot (0 to 31), at first in 0. The next bits are the code of an entry of its template, and
  the entry says all of the line: the widths of the differences, which follow, and the slot of the next line.

  Memory: 476 words of 32 bits (352 in data made for little RAM), all 0 at the start.
    1: W, a number that moves the factor (";WIDTH:0.45")     2: its slope     3: the last difference of W
    4-19: 16 bits for each slot: the word where its template has its head. Slot 0 stays empty: word 0 is always 0
    from 20 on: constants, then templates and numbers, as the encoder likes it
  Template: its entries, (5 * numbers + 14) / 8 bytes each, the last one first, up to the head; the head; the text before the
    first number, up to a whole word; then for each number a word, and the text after it, up to a whole word.
  Head: 0: no template
    bit 0      a move
    bits 1-5   in a move: 1-2: which of its numbers is X (Y comes next); 3-5: which one is E, 7: none
               else: where its constants are: at word 20 + 4 * this
    bit 6      no move, and its one number is W
    bits 7-9   how many numbers, at most 5
    bits 10-15 bytes of text before the first one
    bits 16-31 up to 4 groups of entries, 4 bits each: bits 0-2: e, it has 2^e entries; bit 3: it is the last one
  Code of an entry: a 1 for each group before its own, a 0 (not in the last group), then e bits: which one of the group. At least
    1 bit, and at most 31 entries.
  Entry: bits 0-4: the slot of the next line; bits 5-6: predictor; then 5 bits for each number, the first one lowest:
    15 to 31   a signed difference of 32 - this many bits follows
    3 to 14    the difference is constant 0 to 11 of its template
    2          it follows in bytes: 7 bits each, the lowest first, bit 7: more; less half of what so many bits can hold; at most 5
    1          it is 0
  Predictor 3: no line. Go to the slot of bits 0-4. But if that is this slot, or if this slot has no template (and so no code):
    0, slot                 5 bits: go to this slot
    1, 0, n                 11 bits: the older move is from now on n + 1 back. Not more than the decoder keeps: 1872, or 4 in data
                            for little RAM. Others are bad data, and free for a later format
    1, 1, 0 (2 bits)        the end
    1, 1, 1 (2 bits), at, n, n bytes     11 and 5 bits: they go into the memory, from byte `at` on
    1, 1, 2 or 3 (2 bits), n, text       5 bits; n characters of 7 (2) or 8 bits (3)
  Number: bits 0-3: bytes of text after it
    bits 4-6   8 - its decimals - the fewest digits before the '.'
    bits 7-8   the fewest digits before the '.' (0: ".5")
    bit 12     no zeros at the end of the decimals, and no '.' without decimals (170.340 -> "170.34", 2.000 -> "2")
    bit 13     0: it is X, Y or E of all moves: 0 to 2 in bits 16-17     1: it is the word of the memory in bits 16-24
    bit 14     and that word is not used: it starts at 0 in every line (relative E)
  Difference: in units of the last decimal. For a word of the memory: if bit 31 is not as bit 30, it is no difference, but with bit
    31 the other way the new value.
  Move: X and Y are as they are, or with predictor 1 what is left after the older move (x, y), the one 4 back or what the data
    said; of its numbers the low 16 bits are kept, signed. What is left of its longer axis comes first (X, if they are the same): r.
    The other one goes along in the same direction: it is predicted as y + r * y / x, rounded to 0 (x: the longer one; x = 0: y).
    E is what is left after length * factor, rounded to the nearest. The length is get_length() / 2^shift, and
    factor = base + (W - W then) * slope / 2^16, rounded down. If E was more than 8 below that, or 8 or more above it:
    base = E / length if E > 0 and shift < 10; 0 if E = 0; else factor. And "W then" is W now.
  W: as it is, or with predictor 1: what is left after the last difference of W, negative; 2: after the last difference.
  All of this in 32 bits, more is cut off, also in the squares for the length: the encoder does the same.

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
// low_ram: in a Marlin that keeps only 4 moves.
int gcode_delta_check(const uint8_t *in, size_t n, const uint8_t *text, size_t size, int low_ram);
