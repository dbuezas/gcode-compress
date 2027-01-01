/*
  heatshrink - see heatshrink.h

  This code is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.
*/
#include "heatshrink.h"

#include <stdlib.h>
#include <string.h>

typedef struct { uint8_t *o; uint32_t bits, n; } BitOut;
static void put_bits(BitOut *b, uint32_t v, unsigned k) {
  b->bits = (b->bits << k) | v; b->n += k;
  while (b->n >= 8) { b->n -= 8; *b->o++ = (uint8_t)(b->bits >> b->n); }
}

typedef struct {
  const uint8_t *in;
  size_t n, window, maxlen;
  int32_t *head, *prev;
} Matcher;

#define H2(m, p) ((uint32_t)(m)->in[p] << 8 | (m)->in[(p) + 1])  // the hash table has 2^16 entries: exact

// the longest earlier match at i (positions before i are in the chains); its length, and its start in *pos
static size_t find(const Matcher *m, size_t i, size_t *pos) {
  enum { CHAIN = 256 };
  size_t best = 0;
  *pos = 0;
  if (i + 1 >= m->n) return 0;
  const size_t lim = m->n - i < m->maxlen ? m->n - i : m->maxlen;
  int chain = CHAIN;
  for (int32_t j = m->head[H2(m, i)]; j >= 0 && i - (size_t)j <= m->window && chain--; j = m->prev[j]) {
    size_t k = 0;
    while (k < lim && m->in[j + k] == m->in[i + k]) k++;
    if (k > best) { best = k; *pos = (size_t)j; if (k == lim) break; }
  }
  return best;
}

static void insert(Matcher *m, size_t i) {
  const uint32_t h = H2(m, i);
  m->prev[i] = m->head[h];
  m->head[h] = (int32_t)i;
}

// hash chains on 2 bytes (a 2-byte copy pays off with small windows) and lazy matching
size_t heatshrink_encode(const uint8_t *in, size_t n, unsigned W, unsigned L, uint8_t *out) {
  enum { HASH = 1 << 16 };
  if (n > SIZE_MAX / 9) return (size_t)-1;  // 32 bits cannot count the bits of more
  Matcher m = { in, n, (size_t)1 << W, (size_t)1 << L,
                malloc(sizeof(int32_t) * HASH), malloc(sizeof(int32_t) * (n + 1)) };
  if (!m.head || !m.prev) { free(m.head); free(m.prev); return (size_t)-1; }
  memset(m.head, -1, sizeof(int32_t) * HASH);
  // a copy pays off from this length: it costs 1 + W + L bits, a literal 9
  const size_t minlen = (1 + W + L) / 9 + 1;
  BitOut b = { out, 0, 0 };
  for (size_t i = 0; i < n;) {
    size_t bestpos, best = find(&m, i, &bestpos);
    // lazy: if the match one byte later is longer, this byte goes as a literal
    if (best >= minlen && best < m.maxlen && i + 2 < n) {
      insert(&m, i);  // i is in the chain for i + 1
      size_t nextpos;
      if (find(&m, i + 1, &nextpos) > best) best = 0;
      m.head[H2(&m, i)] = m.prev[i];  // taken out again: the loop below puts it back
    }
    const size_t take = best >= minlen ? best : 1;
    if (take > 1) { put_bits(&b, 0, 1); put_bits(&b, (uint32_t)(i - bestpos - 1), W); put_bits(&b, (uint32_t)(take - 1), L); }
    else put_bits(&b, 0x100u | in[i], 9);
    for (size_t k = 0; k < take; k++, i++)
      if (i + 1 < n) insert(&m, i);
  }
  if (b.n) *b.o++ = (uint8_t)(b.bits << (8 - b.n));
  free(m.head); free(m.prev);
  return (size_t)(b.o - out);
}

static uint32_t get_bits(const uint8_t *in, size_t *bit, unsigned k) {
  uint32_t v = 0;
  for (unsigned i = 0; i < k; i++, (*bit)++) v = v << 1 | ((in[*bit >> 3] >> (7 - (*bit & 7))) & 1);
  return v;
}

size_t heatshrink_decode(const uint8_t *in, size_t n, unsigned W, unsigned L, uint8_t *out, size_t max) {
  size_t o = 0, bit = 0;
  const size_t bits = n * 8;
  while (bit + 9 <= bits) {
    if (get_bits(in, &bit, 1)) { if (o == max) return (size_t)-1; out[o++] = (uint8_t)get_bits(in, &bit, 8); continue; }
    if (bit + W + L > bits) break;  // padding
    const size_t off = get_bits(in, &bit, W) + 1, len = get_bits(in, &bit, L) + 1;
    for (size_t i = 0; i < len; i++, o++) {
      if (o == max) return (size_t)-1;
      out[o] = o >= off ? out[o - off] : 0;
    }
  }
  return o;
}
