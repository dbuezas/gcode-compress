/*
  gcode_delta - see gcode_delta.h

  This code is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.
*/
#include "gcode_delta.h"

#include <stdlib.h>
#include <string.h>

enum { START = 0xD2, NEW_TEMPLATE = 0x80, NEW_FORMAT = 0x90, TEXT = 0xA0 };  // records
enum { TRIM = 0x10, NO_LEADING_ZERO = 0x20, NEGATIVE = 0x40 };               // format bits
enum { OTHER_SIGN = 0x7F, MORE = 0x80 };                                     // in values
#define SLOTS 16
#define RUN 8              // the most lines in a record
#define NUMBERS 6          // the most numbers in a template
#define TEMPLATE_SIZE 32   // the longest template, with its '\n'
#define DIGITS 10          // the most digits in a number
#define HOLE 0x01          // a number's place in a template
#define PLACES 256         // Marlin's memory for templates, in units of 4 bytes
#define RECENT 8           // a trimmed format keeps the most decimals of this many lines of its template
#define BIGGEST 4949494949u  // any difference up to this fits in 5 pairs
#define LAST_MOST 76       // the last pair of a value may be up to this: 7 bits hold it, below OTHER_SIGN
#define NEVER INT32_MAX

// ---- a line: its template and its numbers

typedef struct {
  uint64_t digits;         // the number without '-' and '.', as written: "170.34" -> 17034
  uint8_t decimals;        // as written: 2
  uint8_t format;          // the NEGATIVE bit, and NO_LEADING_ZERO for ".5"
  uint8_t zero;            // "0.5" or ".5": it shows whether there is a leading zero
  const uint8_t *text;
  uint8_t len;
} Number;

typedef struct {
  uint8_t text[TEMPLATE_SIZE];
  uint8_t len, numbers;
  Number number[NUMBERS];
} Line;

static int is_digit(uint8_t c) { return c >= '0' && c <= '9'; }

// The line s[0..len), with its '\n'. Returns 0 when it can only go as text.
static int read_line(const uint8_t *s, size_t len, Line *l) {
  size_t i = 0;
  l->len = l->numbers = 0;
  if (s[len - 1] != '\n') return 0;
  if (s[0] >= 'A' && s[0] <= 'Z') {  // "G1", "M104": part of the template
    do {
      if (l->len == TEMPLATE_SIZE) return 0;
      l->text[l->len++] = s[i++];
    } while (is_digit(s[i]));
  }
  while (i < len) {
    if (l->len == TEMPLATE_SIZE || s[i] == HOLE) return 0;
    size_t k = i + (s[i] == '-');
    if (!is_digit(s[k]) && !(s[k] == '.' && is_digit(s[k + 1]))) { l->text[l->len++] = s[i++]; continue; }
    if (l->numbers == NUMBERS) return 0;
    Number *n = &l->number[l->numbers++];
    const size_t whole = k;
    uint64_t v = 0;
    while (is_digit(s[k]) && k - whole <= DIGITS) v = v * 10 + (s[k++] - '0');
    const size_t whole_digits = k - whole;
    size_t decimals = 0;
    if (s[k] == '.' && is_digit(s[k + 1]))
      for (k++; is_digit(s[k]) && decimals <= DIGITS; decimals++) v = v * 10 + (s[k++] - '0');
    if (whole_digits + decimals > DIGITS || decimals > 9) return 0;
    n->digits = v;
    n->decimals = (uint8_t)decimals;
    n->format = (s[i] == '-' ? NEGATIVE : 0) | (whole_digits ? 0 : NO_LEADING_ZERO);
    n->zero = decimals && (!whole_digits || (whole_digits == 1 && s[whole] == '0'));
    n->text = s + i;
    n->len = (uint8_t)(k - i);
    l->text[l->len++] = HOLE;
    i = k;
  }
  return l->numbers;
}

// A number in a format, as Marlin prints it. Returns the length.
static size_t print_number(uint64_t v, uint8_t format, uint8_t *out) {
  uint8_t digits[DIGITS], *o = out;
  for (int i = DIGITS; i--; v /= 10) digits[i] = (uint8_t)('0' + v % 10);
  const int point = DIGITS - (format & 0x0F);
  int from = 0, to = DIGITS;
  while (from < point && digits[from] == '0') from++;
  if (from == point && !(format & NO_LEADING_ZERO)) from--;
  if (format & TRIM) while (to > point && digits[to - 1] == '0') to--;
  if (format & NEGATIVE) *o++ = '-';
  if ((format & TRIM) && from == point && to == point) *o++ = '0';
  for (int i = from; i < to; i++) {
    if (i == point) *o++ = '.';
    *o++ = digits[i];
  }
  return (size_t)(o - out);
}

// n in this format, if it prints as it was written
static int fits(const Number *n, uint8_t format, uint64_t *v) {
  uint64_t x = n->digits;
  for (int k = (format & 0x0F) - n->decimals; k > 0; k--) x *= 10;
  uint8_t text[DIGITS + 3];
  if ((format & 0x0F) < n->decimals || x > BIGGEST) return 0;
  *v = x;
  return print_number(x, format, text) == n->len && !memcmp(text, n->text, n->len);
}

// The number and format for n: the format it has if that prints the same, else a new one.
// want: the most decimals of this number in the last RECENT lines of the template, this one included. A
// trimmed format with more goes down to want: one "X10.12345" must not make every later X difference 100
// times bigger. Returns 0 if no format prints it back exactly.
static int choose(const Number *n, uint8_t now, uint8_t want, uint64_t *v, uint8_t *format) {
  const uint8_t sign = n->format & NEGATIVE,
                zero = n->zero ? n->format & NO_LEADING_ZERO : now & NO_LEADING_ZERO;
  *format = (now & ~NEGATIVE) | sign;
  if (!((now & TRIM) && want < (now & 0x0F)) && fits(n, *format, v)) return 1;
  *format = want | TRIM | zero | sign;
  if (fits(n, *format, v)) return 1;
  *format = n->decimals | zero | sign;
  return fits(n, *format, v);
}

// ---- when is a template needed again

typedef struct { uint32_t hash; int32_t line; uint8_t len, text[TEMPLATE_SIZE]; } Seen;

// next[i]: the next line with the template of line i, or NEVER. Lines without a template: -1.
static int32_t *find_next(const uint8_t *in, size_t n) {
  size_t lines = 1, size = 1024, count = 0;
  for (size_t i = 0; i < n; i++) lines += in[i] == '\n';
  if (lines >= NEVER) return NULL;
  int32_t *next = malloc(lines * sizeof(*next));
  Seen *seen = calloc(size, sizeof(*seen));  // len 0: free
  if (!next || !seen) goto failed;
  int32_t k = 0;
  for (size_t i = 0; i < n; k++) {
    const uint8_t *nl = memchr(in + i, '\n', n - i);
    const size_t len = nl ? (size_t)(nl - in) + 1 - i : n - i;
    Line l;
    next[k] = -1;
    if (nl && read_line(in + i, len, &l)) {
      if (2 * count >= size) {
        Seen *more = calloc(4 * size, sizeof(*seen));
        if (!more) goto failed;
        for (size_t j = 0; j < size; j++) {
          if (!seen[j].len) continue;
          size_t at = seen[j].hash & (4 * size - 1);
          while (more[at].len) at = (at + 1) & (4 * size - 1);
          more[at] = seen[j];
        }
        free(seen);
        seen = more;
        size *= 4;
      }
      uint32_t h = 2166136261u;
      for (int j = 0; j < l.len; j++) h = (h ^ l.text[j]) * 16777619u;
      h ^= h >> 15;
      Seen *s = &seen[h & (size - 1)];
      while (s->len && (s->hash != h || s->len != l.len || memcmp(s->text, l.text, l.len)))
        s = s + 1 < seen + size ? s + 1 : seen;
      if (s->len) next[s->line] = k;
      else { s->hash = h; s->len = l.len; memcpy(s->text, l.text, l.len); count++; }
      s->line = k;
      next[k] = NEVER;
    }
    i += len;
  }
  free(seen);
  return next;
failed:
  free(next);
  free(seen);
  return NULL;
}

// ---- the encoder

typedef struct {
  uint8_t text[TEMPLATE_SIZE];
  uint8_t len;                            // 0: this slot is free
  int from, to;                           // its place in Marlin's memory
  int32_t next;                           // the line that needs it again
  uint64_t last[NUMBERS];
  uint8_t format[NUMBERS];
  uint8_t decimals[NUMBERS][RECENT - 1];  // the decimals as written in its last lines, newest first
} Template;

// A place and a slot for a new template: free ones, or those of the templates that are needed again last. Returns
// the slot, or -1 when all others are needed before line `next`.
static int make_room(Template *t, const Line *l, int32_t next, int *place) {
  const int need = (1 + l->len + 13 * l->numbers + 3) / 4;
  int64_t best = -1;
  int free_slot = -1, last = 0;
  for (int i = 0; i < SLOTS; i++) {
    if (!t[i].len) free_slot = i;
    else if (t[i].next >= t[last].next || !t[last].len) last = i;
  }
  for (int i = 0; i <= 2 * SLOTS; i++) {  // at the start, or right behind or before another one
    const Template *by = &t[(i ? i - 1 : 0) / 2];
    const int from = !i ? 0 : i & 1 ? by->to : by->from - need;
    if ((i && !by->len) || from < 0 || from + need > PLACES) continue;
    int64_t soonest = (int64_t)NEVER + 1;
    int covers = 0;
    for (int j = 0; j < SLOTS; j++)
      if (t[j].len && t[j].from < from + need && t[j].to > from) {
        covers = 1;
        if (t[j].next < soonest) soonest = t[j].next;
      }
    if (!covers && free_slot < 0) soonest = t[last].next;
    if (soonest > best) { best = soonest; *place = from; }
  }
  if (best <= next) return -1;
  for (int j = 0; j < SLOTS; j++)
    if (t[j].len && t[j].from < *place + need && t[j].to > *place) { t[j].len = 0; free_slot = j; }
  if (free_slot < 0) free_slot = last;
  t[free_slot].from = *place;
  t[free_slot].to = *place + need;
  return free_slot;
}

static uint8_t *put_value(uint8_t *o, int64_t v) {
  for (;;) {
    int64_t pair = v % 100;
    if (pair < -50) pair += 100;
    if (pair > 49 && v > LAST_MOST) pair -= 100;
    v = (v - pair) / 100;
    *o++ = (uint8_t)(pair + 50) | (v ? MORE : 0);
    if (!v) return o;
  }
}

uint8_t *gcode_delta_encode(const uint8_t *in, size_t n, size_t *size) {
  // the longest a line can get: a new template, a format for each number, and the values
  enum { MOST = 2 + TEMPLATE_SIZE + NUMBERS + 3 * NUMBERS + 1 + 7 * NUMBERS };
  Template t[SLOTS];
  memset(t, 0, sizeof(t));
  int32_t *next = find_next(in, n);
  size_t cap = n / 2 + 4096, used = 0, run = 0, text = 0;  // run, text: where the open record is, 0: none
  uint8_t *out = malloc(cap);
  if (!next || !out) goto failed;
  out[used++] = START;
  int32_t k = 0;
  for (size_t i = 0; i < n; k++) {
    const uint8_t *nl = memchr(in + i, '\n', n - i);
    const size_t len = nl ? (size_t)(nl - in) + 1 - i : n - i;
    if (cap - used < len + 2 * (len / 255 + 2) + MOST) {
      cap = cap * 3 / 2 + 2 * len + 4096;
      uint8_t *more = realloc(out, cap);
      if (!more) goto failed;
      out = more;
    }
    uint8_t *o = out + used;
    Line l;
    int slot = -1, known = 0;
    if (next[k] >= 0 && read_line(in + i, len, &l)) {
      for (int j = 0; j < SLOTS && slot < 0; j++)
        if (t[j].len == l.len && !memcmp(t[j].text, l.text, l.len)) slot = j;
      known = slot >= 0;
      uint64_t v[NUMBERS];
      uint8_t format[NUMBERS];
      int ok = known || next[k] != NEVER;
      for (int j = 0; j < l.numbers && ok; j++) {
        uint8_t want = l.number[j].decimals;
        if (known) for (int r = 0; r < RECENT - 1; r++) if (t[slot].decimals[j][r] > want) want = t[slot].decimals[j][r];
        ok = choose(&l.number[j], known ? t[slot].format[j] : 0, want, &v[j], &format[j]);
      }
      int place = 0;
      if (ok && !known) slot = make_room(t, &l, next[k], &place);
      if (!ok) slot = -1;
      if (slot >= 0) {
        Template *u = &t[slot];
        text = 0;
        if (!known) {
          memcpy(u->text, l.text, l.len);
          u->len = l.len;
          memset(u->decimals, 0, sizeof(u->decimals));
          *o++ = (uint8_t)(NEW_TEMPLATE | slot);
          *o++ = (uint8_t)place;
          memcpy(o, l.text, l.len);
          o += l.len;
          for (int j = 0; j < l.numbers; j++) { *o++ = u->format[j] = format[j]; u->last[j] = 0; }
          run = 0;
        }
        for (int j = 0; j < l.numbers; j++)
          if ((u->format[j] ^ format[j]) & ~NEGATIVE) {
            *o++ = (uint8_t)(NEW_FORMAT | slot);
            *o++ = (uint8_t)j;
            *o++ = u->format[j] = format[j];
            u->last[j] = 0;
            run = 0;
          }
        if (run && (out[run] & 0x0F) == slot && out[run] >> 4 < RUN - 1) out[run] += 0x10;
        else { run = (size_t)(o - out); *o++ = (uint8_t)slot; }
        for (int j = 0; j < l.numbers; j++) {
          if (u->format[j] != format[j]) { *o++ = OTHER_SIGN; u->format[j] = format[j]; u->last[j] = 0; }
          o = put_value(o, (int64_t)v[j] - (int64_t)u->last[j]);
          u->last[j] = v[j];
          memmove(u->decimals[j] + 1, u->decimals[j], RECENT - 2);
          u->decimals[j][0] = l.number[j].decimals;
        }
        u->next = next[k];
      }
    }
    if (slot < 0) {
      // A template that stays in its slot, but not for this line
      if (known) for (int j = 0; j < SLOTS; j++) if (t[j].len && t[j].next == k) t[j].next = next[k];
      run = 0;
      for (size_t j = 0; j < len;) {
        if (!text || out[text] == 255) { *o++ = TEXT; text = (size_t)(o - out); *o++ = 0; }
        size_t m = 255u - out[text];
        if (m > len - j) m = len - j;
        memcpy(o, in + i + j, m);
        out[text] += (uint8_t)m;
        o += m;
        j += m;
      }
    }
    used = (size_t)(o - out);
    i += len;
  }
  free(next);
  *size = used;
  return out;
failed:
  free(next);
  free(out);
  return NULL;
}

// ---- the decoder

typedef struct {
  uint8_t text[TEMPLATE_SIZE];
  uint8_t len;
  int from, to;
  uint64_t last[NUMBERS];
  uint8_t format[NUMBERS];
} Decoded;

size_t gcode_delta_decode(const uint8_t *in, size_t n, uint8_t *out, size_t cap) {
  const size_t BAD = (size_t)-1;
  Decoded t[SLOTS];
  memset(t, 0, sizeof(t));
  size_t i = 0, o = 0;
#define NEXT(c) do { if (i == n) return BAD; c = in[i++]; } while (0)
  uint8_t c;
  NEXT(c);
  if (c != START) return BAD;
  while (i < n) {
    const uint8_t rec = in[i++];
    Decoded *u = &t[rec & 0x0F];
    if (rec == TEXT) {
      NEXT(c);
      if (c > n - i || c > cap - o) return BAD;
      memcpy(out + o, in + i, c);
      i += c;
      o += c;
    }
    else if (rec >= TEXT) return BAD;
    else if (rec >= NEW_FORMAT) {
      uint8_t k;
      int numbers = 0;
      for (int j = 0; j < u->len; j++) numbers += u->text[j] == HOLE;
      NEXT(k);
      NEXT(c);
      if (k >= numbers || (c & 0x0F) > 9 || c > 0x7F) return BAD;
      u->format[k] = c;
      u->last[k] = 0;
    }
    else if (rec >= NEW_TEMPLATE) {
      uint8_t place;
      int numbers = 0;
      NEXT(place);
      u->len = 0;
      do {
        if (u->len == TEMPLATE_SIZE) return BAD;
        NEXT(c);
        u->text[u->len++] = c;
        numbers += c == HOLE;
      } while (c != '\n');
      u->from = place * 4;
      u->to = u->from + 1 + u->len + 13 * numbers;
      if (!numbers || numbers > NUMBERS || u->to > PLACES * 4) return BAD;
      for (int j = 0; j < SLOTS; j++)
        if (&t[j] != u && t[j].len && t[j].from < u->to && t[j].to > u->from) t[j].len = 0;
      for (int j = 0; j < numbers; j++) {
        NEXT(c);
        if ((c & 0x0F) > 9 || c > 0x7F) return BAD;
        u->format[j] = c;
        u->last[j] = 0;
      }
    }
    else {
      if (!u->len) return BAD;
      for (int lines = (rec >> 4) + 1; lines--;)
        for (int p = 0, k = 0; p < u->len; p++) {
          if (u->text[p] != HOLE) {
            if (o == cap) return BAD;
            out[o++] = u->text[p];
            continue;
          }
          NEXT(c);
          if (c == OTHER_SIGN) { u->format[k] ^= NEGATIVE; u->last[k] = 0; NEXT(c); }
          int64_t v = 0, unit = 1;
          for (int pairs = 1;; pairs++) {
            if ((c & 0x7F) > (c & MORE ? 99 : LAST_MOST + 50) || pairs > DIGITS / 2) return BAD;
            v += ((c & 0x7F) - 50) * unit;
            unit *= 100;
            if (!(c & MORE)) break;
            NEXT(c);
          }
          v += (int64_t)u->last[k];
          if (v < 0 || v > 9999999999) return BAD;
          u->last[k] = (uint64_t)v;
          uint8_t text[DIGITS + 3];
          const size_t len = print_number((uint64_t)v, u->format[k], text);
          if (len > cap - o) return BAD;
          memcpy(out + o, text, len);
          o += len;
          k++;
        }
    }
  }
#undef NEXT
  return o;
}
