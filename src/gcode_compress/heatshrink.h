/*
  heatshrink - LZSS with any window (4-15 bits) and lookahead (3 to window - 1 bits), as Marlin
  decodes it (window 8, lookahead 4). Bits MSB first. Literal: tag 1 + 8 bits. Copy: tag 0 + window bits (offset - 1) + lookahead
  bits (length - 1). The last byte is padded with fewer bits than a token.

  This code is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.
*/
#pragma once
#include <stddef.h>
#include <stdint.h>

// Encode in[0..n) into out, which must hold n * 9 / 8 + 8 bytes. Returns the output size, (size_t)-1 when
// out of memory.
size_t heatshrink_encode(const uint8_t *in, size_t n, unsigned W, unsigned L, uint8_t *out);

// Decode the way Marlin's FastHSD does (output before the start reads as zeros) into out[0..max). Returns the
// output size, (size_t)-1 if out is too small.
size_t heatshrink_decode(const uint8_t *in, size_t n, unsigned W, unsigned L, uint8_t *out, size_t max);
