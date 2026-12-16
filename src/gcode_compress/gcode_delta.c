/*
  gcode_delta - see gcode_delta.h

  This code is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.
*/
#include "gcode_delta.h"

#include <string.h>

#define TRIM 0x10
#define NO_LEADING_ZERO 0x20
#define TEMPLATES 32       // the list
#define NUMBERS 6          // the most numbers in a template
#define TEMPLATE_SIZE 32   // the longest template, with its '\n'
#define HOLE 0x01          // a number's place in a template
#define RECENT 8           // a trimmed format keeps the most decimals of this many lines of its template


// num in format fmt, as Marlin's decoder prints it (Marlin/src/libs/gcode_delta.h, put_number()).
// Returns the length.
static size_t format_number(int32_t num, uint8_t fmt, char *out) {
  const uint8_t d = fmt & 0x0F;
  char digits[12];
  uint32_t a = num < 0 ? 0u - (uint32_t)num : (uint32_t)num;
  uint8_t i = 0, low = 0;
  do { digits[i++] = (char)('0' + a % 10); a /= 10; } while (a || i <= d);
  if (fmt & TRIM) while (low < d && digits[low] == '0') low++;
  char *o = out;
  if (num < 0) *o++ = '-';
  const int skip_zero = (fmt & NO_LEADING_ZERO) && i == d + 1 && digits[d] == '0' && low < d;
  while (i > d) { --i; if (!(skip_zero && i == d)) *o++ = digits[i]; }
  if (low < d) *o++ = '.';
  while (i > low) *o++ = digits[--i];
  return (size_t)(o - out);
}

// does num in format fmt print as s[0..len)?
static int prints_as(int64_t num, uint8_t fmt, const uint8_t *s, size_t len) {
  if (num > INT32_MAX || num < INT32_MIN) return 0;
  char buf[24];
  return format_number((int32_t)num, fmt, buf) == len && !memcmp(buf, s, len);
}

typedef struct {
  int64_t digits;     // the number without '.', as written: "170.34" -> 17034
  uint8_t decimals;   // as written: 2
  uint8_t trimmed;    // no zero at the end of the decimals (or no decimals)
  uint8_t lead;       // 1: "0.5", 0: ".5", 2: no say (the integer part is not 0, or there are no decimals)
} Number;

// [-][digits][.digits]; returns 0 if s[0..len) is not like that
static int parse_number(const uint8_t *s, size_t len, Number *out) {
  size_t i = 0;
  if (len && s[0] == '-') i++;
  const size_t int_start = i;
  while (i < len && s[i] >= '0' && s[i] <= '9') i++;
  const size_t int_digits = i - int_start;
  size_t frac_digits = 0;
  if (i < len && s[i] == '.') {
    i++;
    while (i < len && s[i] >= '0' && s[i] <= '9') i++, frac_digits++;
  }
  if (i != len || int_digits + frac_digits == 0 || int_digits + frac_digits > 10 || frac_digits > 9) return 0;
  int64_t v = 0;
  for (size_t k = int_start; k < len; k++)
    if (s[k] != '.') v = v * 10 + (s[k] - '0');
  out->digits = s[0] == '-' ? -v : v;
  out->decimals = (uint8_t)frac_digits;
  out->trimmed = frac_digits == 0 || s[len - 1] != '0';
  out->lead = frac_digits == 0 ? 2 : int_digits == 0 ? 0 : (int_digits == 1 && s[int_start] == '0') ? 1 : 2;
  return 1;
}

static int64_t pow10i(int n) { int64_t p = 1; while (n-- > 0) p *= 10; return p; }

// The number and format for s[0..len), in the format cur if it prints the same, else a new one.
// want: the most decimals of this number in the last RECENT lines of the template, this one included. A
// trimmed format with more goes down to want: one "X10.12345" must not make every later X difference 100
// times bigger. Returns 0 if no format prints it back exactly.
static int choose(uint8_t cur, uint8_t want, const uint8_t *s, size_t len, int64_t *num, uint8_t *fmt) {
  Number n;
  if (!parse_number(s, len, &n)) return 0;
  const uint8_t cd = cur & 0x0F;
  // the current format: at its decimals, if it has at least as many as the text
  if (n.decimals <= cd && !((cur & TRIM) && want < cd)) {
    const int64_t v = n.digits * pow10i(cd - n.decimals);
    if (prints_as(v, cur, s, len)) { *num = v; *fmt = cur; return 1; }
  }
  // a new format: trimmed text keeps "trim" at want decimals, so shorter numbers fit in it too
  const uint8_t lead = n.lead == 2 ? (cur & NO_LEADING_ZERO) : n.lead ? 0 : NO_LEADING_ZERO;
  if (n.trimmed) {
    const uint8_t d = want;
    const int64_t v = n.digits * pow10i(d - n.decimals);
    if (prints_as(v, d | TRIM | lead, s, len)) { *num = v; *fmt = d | TRIM | lead; return 1; }
  }
  if (prints_as(n.digits, n.decimals | lead, s, len)) { *num = n.digits; *fmt = n.decimals | lead; return 1; }
  return 0;
}

static uint8_t *put_zigzag(uint8_t *o, int32_t v) {
  uint32_t z = ((uint32_t)v << 1) ^ (uint32_t)(v >> 31);
  while (z >= 0x80) { *o++ = (uint8_t)(z | 0x80); z >>= 7; }
  *o++ = (uint8_t)z;
  return o;
}

typedef struct {
  uint8_t text[TEMPLATE_SIZE];  // the line, each number replaced by HOLE, with its '\n'
  uint8_t len, numbers;
  int32_t last[NUMBERS];        // the numbers of the last line of this template
  uint8_t format[NUMBERS];
  uint8_t decimals[NUMBERS][RECENT - 1];  // encoder: the decimals as written in its last lines, newest first
  uint32_t used;                // encoder: the line it was last used in
} Template;

typedef struct {
  Template t[TEMPLATES];  // an empty slot has len 0
  uint32_t line;          // encoder: lines so far
} Slots;

// the slot for a new template: an empty one, else the one unused longest
static uint8_t slot_for_new(const Slots *l) {
  uint8_t best = 0;
  for (uint8_t k = 0; k < TEMPLATES; k++) {
    if (!l->t[k].len) return k;
    if (l->t[k].used < l->t[best].used) best = k;
  }
  return best;
}

static int is_digit(uint8_t c) { return c >= '0' && c <= '9'; }

// a number starts at s[i]: [-]digits or [-].digit
static int number_at(const uint8_t *s, size_t i, size_t len) {
  if (s[i] == '-') i++;
  return i < len && (is_digit(s[i]) || (s[i] == '.' && i + 1 < len && is_digit(s[i + 1])));
}

// the end of the number at s[i]: [-][digits][.digits]
static size_t number_end(const uint8_t *s, size_t i, size_t len) {
  if (s[i] == '-') i++;
  while (i < len && is_digit(s[i])) i++;
  if (i < len && s[i] == '.') { i++; while (i < len && is_digit(s[i])) i++; }
  return i;
}

// Encode the line s[0..len) (its '\n' follows) as a template record. Returns the end of the record, or NULL
// to send it as text. The list changes only when the line is encoded.
static uint8_t *encode_line(Slots *l, const uint8_t *s, size_t len, uint8_t *out) {
  uint8_t text[TEMPLATE_SIZE];
  size_t tl = 0, start[NUMBERS], end[NUMBERS], i = 0;
  int n = 0;
  if (len && s[0] >= 'A' && s[0] <= 'Z') {  // "G1", "M104": part of the template
    i = 1;
    while (i < len && is_digit(s[i])) i++;
    if (i >= TEMPLATE_SIZE) return NULL;
    memcpy(text, s, i);
    tl = i;
  }
  while (i < len) {
    if (tl + 1 >= TEMPLATE_SIZE || s[i] == HOLE) return NULL;
    if (number_at(s, i, len)) {
      if (n == NUMBERS) return NULL;
      start[n] = i;
      i = number_end(s, i, len);
      end[n++] = i;
      text[tl++] = HOLE;
    }
    else text[tl++] = s[i++];
  }
  if (!n) return NULL;
  text[tl++] = '\n';

  int slot = -1;
  for (int k = 0; k < TEMPLATES && slot < 0; k++)
    if (l->t[k].len == tl && !memcmp(l->t[k].text, text, tl)) slot = k;
  const Template *t = slot >= 0 ? &l->t[slot] : NULL;
  int64_t num[NUMBERS];
  uint8_t fmt[NUMBERS], decimals[NUMBERS];
  for (int k = 0; k < n; k++) {
    Number nb;
    if (!parse_number(s + start[k], end[k] - start[k], &nb)) return NULL;
    decimals[k] = nb.decimals;
    uint8_t want = nb.decimals;
    if (t) for (int j = 0; j < RECENT - 1; j++) if (t->decimals[k][j] > want) want = t->decimals[k][j];
    if (!choose(t ? t->format[k] : 0, want, s + start[k], end[k] - start[k], &num[k], &fmt[k])) return NULL;
  }
  if (!t) slot = slot_for_new(l);

  uint8_t rec[1 + TEMPLATE_SIZE + NUMBERS * 6], *o = rec;
  uint8_t changed = 0;
  if (!t) {
    *o++ = (uint8_t)(0x80 | slot);
    memcpy(o, text, tl);
    o += tl;
    for (int k = 0; k < n; k++) { *o++ = fmt[k]; o = put_zigzag(o, (int32_t)num[k]); }
  }
  else {
    for (int k = 0; k < n; k++) {
      const int64_t d = num[k] - t->last[k];
      // another format, or a difference too big for 32 bits: the number itself
      if (fmt[k] != t->format[k] || d > INT32_MAX || d < INT32_MIN) changed |= 1 << k;
    }
    *o++ = (uint8_t)((changed ? 0x60 : 0x40) | slot);
    if (changed) {
      *o++ = changed;
      for (int k = 0; k < n; k++)
        if (changed >> k & 1) *o++ = fmt[k];
    }
    for (int k = 0; k < n; k++)
      o = put_zigzag(o, (changed >> k & 1) ? (int32_t)num[k] : (int32_t)(num[k] - t->last[k]));
  }
  // As text the line takes len + 2 bytes. A new template may take more (it pays off with the next lines),
  // up to twice that, so that the output stays within 2 * n + 1 bytes; a known template may not.
  const size_t size = (size_t)(o - rec);
  if (size > (t ? len + 2 : 2 * (len + 1))) return NULL;

  Template *u = &l->t[slot];
  if (!t) { memset(u, 0, sizeof(*u)); memcpy(u->text, text, tl); u->len = (uint8_t)tl; u->numbers = (uint8_t)n; }
  for (int k = 0; k < n; k++) {
    u->last[k] = (int32_t)num[k];
    u->format[k] = fmt[k];
    memmove(u->decimals[k] + 1, u->decimals[k], RECENT - 2);
    u->decimals[k][0] = decimals[k];
  }
  u->used = l->line;
  memcpy(out, rec, size);
  return out + size;
}

size_t gcode_delta_encode(const uint8_t *in, size_t n, uint8_t *out) {
  static Slots l;
  memset(&l, 0, sizeof(l));
  uint8_t *o = out;
  for (size_t i = 0; i < n; l.line++) {
    const uint8_t *nl = memchr(in + i, '\n', n - i);
    const size_t len = nl ? (size_t)(nl - (in + i)) : n - i;
    uint8_t *e = nl ? encode_line(&l, in + i, len, o) : NULL;  // a template always ends with '\n'
    if (e) o = e;
    else {
      *o++ = 0;
      memcpy(o, in + i, len + (nl ? 1 : 0));
      o += len + (nl ? 1 : 0);
    }
    i += len + (nl ? 1 : 0);
  }
  return (size_t)(o - out);
}

static int valid_format(uint8_t c) { return (c & 0x0F) <= 9 && c <= 0x3F; }

size_t gcode_delta_decode(const uint8_t *in, size_t n, uint8_t *out, size_t cap) {
  static Slots l;
  memset(&l, 0, sizeof(l));
  size_t i = 0, o = 0;
#define PUT(c) do { if (o == cap) return (size_t)-1; out[o++] = (uint8_t)(c); } while (0)
  while (i < n) {
    const uint8_t rec = in[i++];
    if (rec == 0) {                         // a line as it is
      while (i < n) { const uint8_t c = in[i++]; PUT(c); if (c == '\n') break; }
      continue;
    }
    Template *t;
    uint8_t changed = 0;
    t = &l.t[rec & 0x1F];
    const int fresh = (rec & 0xE0) == 0x80;
    if (fresh) {
      t->len = t->numbers = 0;
      for (;;) {
        if (i == n || t->len == TEMPLATE_SIZE) return (size_t)-1;
        const uint8_t c = in[i++];
        t->text[t->len++] = c;
        if (c == HOLE && ++t->numbers > NUMBERS) return (size_t)-1;
        if (c == '\n') break;
      }
      if (!t->numbers) return (size_t)-1;
    }
    else {
      if ((rec & 0xC0) != 0x40 || !t->len) return (size_t)-1;
      if (rec & 0x20) {
        if (i == n) return (size_t)-1;
        changed = in[i++];
        if (!changed || changed >> t->numbers) return (size_t)-1;
        for (int k = 0; k < t->numbers; k++)
          if (changed >> k & 1) {
            if (i == n || !valid_format(in[i])) return (size_t)-1;
            t->format[k] = in[i++];
          }
      }
    }
    for (int p = 0, k = 0; p < t->len; p++) {
      if (t->text[p] != HOLE) { PUT(t->text[p]); continue; }
      if (fresh) {
        if (i == n || !valid_format(in[i])) return (size_t)-1;
        t->format[k] = in[i++];
      }
      uint32_t acc = 0;
      for (int shift = 0;; shift += 7) {
        if (i == n || shift > 28) return (size_t)-1;
        const uint8_t c = in[i++];
        acc |= (uint32_t)(c & 0x7F) << shift;
        if (!(c & 0x80)) break;
      }
      const int32_t v = (int32_t)(acc >> 1) ^ -(int32_t)(acc & 1);
      t->last[k] = fresh || (changed >> k & 1) ? v : (int32_t)((uint32_t)t->last[k] + (uint32_t)v);
      char buf[24];
      const size_t len = format_number(t->last[k], t->format[k], buf);
      for (size_t j = 0; j < len; j++) PUT(buf[j]);
      k++;
    }
  }
#undef PUT
  return o;
}
