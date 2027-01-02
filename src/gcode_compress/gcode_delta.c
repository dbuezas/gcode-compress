#include "gcode_delta.h"

#include <setjmp.h>
#include <stdlib.h>
#include <string.h>
#ifdef _MSC_VER
  #include <intrin.h>
#endif

#define MOST_CONSTS 13
enum { BACK = 0xE8, START = 0xE7, NOTHING = 0xFF, NEW_TEMPLATE = 0xE0, NEW_FORMAT = 0xE1, TEXT = 0xE2 };  // records
enum { OWN = 3 };
enum { TRIM = 0x10, NO_ZERO = 0x20, SHARED = 0x40, FRESH = 0x80 };                          // format bits, here; format_byte() is what is sent
#define SLOTS 32
#define NUMBERS 6          // the most numbers in a template
#define TEXT_SIZE 48       // the longest template, with its '\n'
#define RECORD 64          // the longest record, without TEXT
#define LONGEST 88         // the most bytes of a line that Marlin has room for
#define DIGITS 10          // the most digits in a number
#define LOOK_AHEAD 160     // more than TEXT_SIZE + NUMBERS numbers
#define HOLE 0x01          // a number's place in a template
#define PLACES 272         // Marlin's memory for templates, in 4 bytes
#define RECENT 16          // A trimmed format keeps the most decimals of this many lines
#define SELECT 3           // bits: which layout
#define LAYOUTS 7
#define SETS 4             // the most sets of layouts for the most frequent move, each in a slot of its own
#define CELLS 24           // the most widths of a template: they take room from the others
#define WIDEST 17          // the most bits in a field
#define NONE 7             // no number
#define NO_MOVE 0xFF
#define PAST 2048          // the moves that Marlin keeps
#define PAST_LOW_RAM 4     // and with BINARY_FILE_TRANSFER_GCODE_DELTA_LOW_RAM
#define DRIVER 0xFE        // in a template with one number: it moves the factor
#define MOST 9999999999ll      // number: DIGITS digits
#define BIGGEST 2147470000ll  // difference: Marlin adds up to 9999 to it, in 32 bits
#define TOP_UNIT 100000000ll  // of the first two digits together
#define NEVER INT32_MAX

static int bits_of(uint32_t v) {                                // 1 + the highest one; v > 0
#ifdef _MSC_VER
  unsigned long k; _BitScanReverse(&k, v); return (int)k + 1;
#else
  return 32 - __builtin_clz(v);
#endif
}

static inline int first_byte(uint64_t v) {                      // the lowest byte with its high bit; the others are 0 or 0x80 too; v > 0
#ifdef _MSC_VER
  unsigned long k; if (_BitScanForward(&k, (uint32_t)v)) return (int)k >> 3;
  _BitScanForward(&k, (uint32_t)(v >> 32)); return 4 + ((int)k >> 3);
#else
  return __builtin_ctzll(v) >> 3;
#endif
}

// 8 bytes, the lowest first
static inline uint64_t load_8(const uint8_t *p) {
  return (uint64_t)p[0] | (uint64_t)p[1] << 8 | (uint64_t)p[2] << 16 | (uint64_t)p[3] << 24 | (uint64_t)p[4] << 32 | (uint64_t)p[5] << 40 | (uint64_t)p[6] << 48 | (uint64_t)p[7] << 56;
}
static inline void store_8(uint8_t *p, uint64_t v) {
  p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); p[4] = (uint8_t)(v >> 32); p[5] = (uint8_t)(v >> 40); p[6] = (uint8_t)(v >> 48); p[7] = (uint8_t)(v >> 56);
}

// ---- memory: when there is none left, everything is freed, and gcode_delta_encode() returns NULL

#define HIGH 0x8080808080808080ull
typedef struct Block { struct Block *next, *before; } Block;    // in front of what get() gives
typedef struct { jmp_buf none_left; Block blocks; size_t window; } Heap;   // window: how many moves back it may look

static void release(void *p) {
  if (!p) return;
  Block *b = (Block*)p - 1;
  b->before->next = b->next; if (b->next) b->next->before = b->before;
  free(b);
}
static void *get(Heap *h, size_t n, size_t size) {              // n of them, all 0
  Block *b = n <= (SIZE_MAX - sizeof(Block)) / size ? calloc(1, sizeof(Block) + n * size) : NULL;
  if (!b) longjmp(h->none_left, 1);
  b->before = &h->blocks; b->next = h->blocks.next;
  if (b->next) b->next->before = b;
  h->blocks.next = b;
  return b + 1;
}
static void *bigger(Heap *h, void *p, size_t old, size_t n, size_t size) {
  void *q = get(h, n, size);
  if (p) memcpy(q, p, old * size);
  release(p);
  return q;
}

// ---- the lines: their templates and numbers

static const int64_t power[10] = { 1, 10, 100, 1000, 10000, 100000, 1000000, 10000000, 100000000, 1000000000 };

typedef struct { uint32_t low; int16_t high; uint8_t decimals, flags; } Number;     // 170.34: 17034 (48 bits), 2
static inline int64_t value(const Number *n) { return n->high * 4294967296ll + n->low; }
enum { NEGATIVE = 1, WHOLE_0 = 2, NO_WHOLE = 4, LAST_0 = 8 };     // "-", "0.5", ".5", "1.50"
typedef struct { int32_t text, next; uint32_t first; uint16_t len, skip; uint8_t no_template; } Line;    // which text, -1: none; the next line with it; its numbers
// a number that is one of a few spellings, again and again, becomes part of its template's text
#define BAKE_MOST 16       // the most spellings
#define BAKE_TEXT 192      // the most bytes of text for all its spellings: each is a template, and Marlin has room for about 1000
#define BAKE_USES 16       // lines per spelling, at least, on average
typedef struct { uint64_t key[BAKE_MOST + 1]; uint8_t n; } Spellings;  // n > BAKE_MOST: too many
typedef struct {
  uint32_t hash, count; int32_t last;
  uint8_t decimals;                                             // the most of its first number
  uint8_t text[TEXT_SIZE + 8], len, numbers, letter[NUMBERS], move; // move: number X, number E << 3; Y is behind X
  uint8_t reg[NUMBERS];                                         // X, Y, E of all moves: 0 to 2, or OWN: a number of this template
  uint8_t bake;                                                 // a bit for each number that goes into the text
  Spellings *spellings;                                         // of each number; from line BAKE_USES on
  int32_t first;                                                // its first line
  int32_t follower[2];                                          // the texts that came after it last, the last one first
  uint8_t odd;                                                  // read_line() may find other numbers in a line that looks like it: "E.5", "G12.5", "--5"
  uint8_t piece[NUMBERS + 1];                                   // how long the text is before, between and behind the numbers
} Text;
typedef struct { Line *line; size_t lines; Number *number; size_t numbers, cap; Text *text; int32_t texts; Heap *heap; } File;

static int is_digit(uint8_t c) { return (uint8_t)(c - '0') < 10; }

// The digits of a number are no surprise to the processor if they are not looked at one by one. 8 bytes: 0x80 in each that is no digit
static inline uint64_t no_digits(uint64_t w) { w ^= 0x3030303030303030ull; return ((w + 0x7676767676767676ull) | w) & HIGH; }      // (right up to the first one)
static inline uint32_t to_number(uint64_t w, int n) {             // the first n < 8 digits
  w = (w & 0x0F0F0F0F0F0F0F0Full) << 8 << (56 - 8 * n);
  w = (w * 10 + (w >> 8)) & 0x00FF00FF00FF00FFull;
  w = (w * 100 + (w >> 16)) & 0x0000FFFF0000FFFFull;
  return (uint32_t)(w * 10000 + (w >> 32));
}

// The number at s: its length, or 0: there is none that Marlin prints again like this (too long, "007", "-0")
static inline size_t read_number(const uint8_t *s, Number *n) {
  const int minus = s[0] == '-'; s += minus;
  const uint64_t w = load_8(s), no = no_digits(w), next = no & (no - 1);       // next: the second one
  int whole = no ? first_byte(no) : 0, decimals = 0;
  int64_t v = 0;
  if (no && (s[whole] != '.' || next)) {                     // all of it is in w: as one number, without the '.'
    if (s[whole] == '.') decimals = first_byte(next) - whole - 1;
    const uint64_t below = (1ull << 8 * whole) - 1;
    v = to_number((w & below) | (w >> 8 & ~below), whole + decimals);
  }
  else {
    for (whole = 0; is_digit(s[whole]) && whole <= DIGITS; whole++) v = v * 10 + (s[whole] - '0');
    if (s[whole] == '.') for (; is_digit(s[whole + 1 + decimals]) && whole + decimals <= DIGITS; decimals++) v = v * 10 + (s[whole + 1 + decimals] - '0');
  }
  const int digits = whole + decimals, size = digits + (decimals > 0);
  if (!digits || digits > DIGITS || decimals > 9 || (whole > 1 && s[0] == '0') || (minus && !v)) return 0;
  const int first_0 = s[0] == '0', last_0 = s[size - 1] == '0';
  if (minus) v = -v;
  *n = (Number){ (uint32_t)v, (int16_t)(v >> 32), (uint8_t)decimals, (uint8_t)(!whole * NO_WHOLE | ((whole == 1) & first_0) * WHOLE_0 | ((decimals > 0) & last_0) * LAST_0) };
  return (size_t)(minus + size);
}

// The line at s, with its '\n' (there is one), not longer than n. Returns its length, 0: it can only go as text
// fixed: so many numbers, the first ones, go into the text. More and more of them, until Marlin has room for the others
static size_t read_line(const uint8_t *s, size_t n, Text *t, Number *number, int fixed) {
  size_t i = 0;
  int left = fixed;
  t->len = t->numbers = 0;
  const int numbered = s[0] == 'N';  // a line number, N1234, is a number, not text
  if (s[0] >= 'A' && s[0] <= 'Z' && !numbered)  // "G1", "M104": part of the template
    do { if (t->len == TEXT_SIZE) goto as_text; t->text[t->len++] = s[i++]; } while (is_digit(s[i]));
  do {
    if (t->len == TEXT_SIZE || s[i] == HOLE) goto as_text;
    // after a line number, the digits of a G or M word are text, as in the first word
    if (numbered && is_digit(s[i]) && t->len && (t->text[t->len - 1] == 'G' || t->text[t->len - 1] == 'M') && (t->len == 1 || t->text[t->len - 2] == ' ')) {
      do { if (t->len == TEXT_SIZE) goto as_text; t->text[t->len++] = s[i++]; } while (is_digit(s[i]));
      continue;
    }
    const size_t k = i + (s[i] == '-');
    if (!is_digit(s[k]) && !(s[k] == '.' && is_digit(s[k + 1]))) { t->text[t->len++] = s[i++]; continue; }
    if (t->numbers == NUMBERS) return read_line(s, n, t, number, fixed + 1);
    const size_t size = read_number(s + i, &number[t->numbers]);
    if (!size || (left && t->len + size > TEXT_SIZE)) goto as_text;
    if (left) { memcpy(t->text + t->len, s + i, size); t->len += (uint8_t)size; i += size; left--; continue; }
    t->letter[t->numbers++] = t->len ? t->text[t->len - 1] : 0;
    t->text[t->len++] = HOLE;
    i += size;
  } while (!i || s[i - 1] != '\n');
  if (t->len + 11 * t->numbers > LONGEST) return read_line(s, n, t, number, fixed + 1);
  if (t->numbers) return i;
as_text:
  t->numbers = 0;
  i = (size_t)((const uint8_t*)memchr(s, '\n', n) - s) + 1;
  if (i > TEXT_SIZE || memchr(s, HOLE, i)) return 0;
  memcpy(t->text, s, t->len = (uint8_t)i);
  return i;
}

// A line that is too long for a template: how many bytes to skip, so that the rest is one. 0: there is no way
static size_t read_end(const uint8_t *s, size_t len, Text *t, Number *number) {
  const size_t most = TEXT_SIZE + 11 * NUMBERS;              // bytes of a line that is a template
  for (size_t i = len > most ? len - most : 1; i < len; i++) {
    if (s[i - 1] != ' ' || !read_line(s + i, len - i, t, number, 0)) continue;
    // and as much as there is room for of the word before
    size_t k = i;
    for (int room = t->len; room < TEXT_SIZE && room + 11 * t->numbers < LONGEST && k > 1 && !is_digit(s[k - 1]) && s[k - 1] != '.' && s[k - 1] != '-'; room++) k--;
    return read_line(s + k, len - k, t, number, 0) ? k : read_line(s + i, len - i, t, number, 0) ? i : 0;
  }
  return 0;
}
// The same if the line is like the text t, and much faster: most are. 0: it is not
static inline size_t read_like(const Text *t, const uint8_t *s, Number *number) {
  const uint8_t *from = s, *x = t->text;
  for (int j = 0;; j++) {
    const int len = t->piece[j];
    if (len <= 8 ? len && (load_8(s) ^ load_8(x)) << (64 - 8 * len) : memcmp(s, x, len)) return 0;
    s += len; x += len + 1;
    if (j == t->numbers) return (size_t)(s - from);
    const size_t size = read_number(s, &number[j]);
    if (!size) return 0;
    s += size;
  }
}

static uint8_t find_move(const Text *t) {
  if (t->text[0] != 'G') return NO_MOVE;
  const int line = (t->text[1] == '0' || t->text[1] == '1') && !is_digit(t->text[2]);     // arcs have X and Y like moves
  int x = NONE, e = NONE;
  for (int j = 0; j < t->numbers; j++) {
    if (t->letter[j] == 'X' && j + 1 < t->numbers && t->letter[j + 1] == 'Y') x = j;
    if (t->letter[j] == 'E') e = j;
  }
  if (!line) e = NONE;
  return x == NONE ? NO_MOVE : (uint8_t)(x | e << 3);
}
static int has_e(uint8_t move) { return move != NO_MOVE && move != DRIVER && move >> 3 != NONE; }

// the text's number in f->text, a new one if it is not there. t is f->text[f->texts], the next free one
typedef struct { int32_t *at; size_t size; } Texts;            // a hash table of texts, + 1
static void more_room(File *f, Texts *x) {
  if ((size_t)f->texts != x->size / 2) return;
  release(x->at); x->at = get(f->heap, x->size *= 4, sizeof(*x->at));
  f->text = bigger(f->heap, f->text, f->texts, x->size / 2, sizeof(Text));
  for (int32_t k = 0; k < f->texts; k++) { size_t h = f->text[k].hash & (x->size - 1); while (x->at[h]) h = (h + 1) & (x->size - 1); x->at[h] = k + 1; }
}
static int32_t find_text(File *f, Texts *x) {
  Text *t = &f->text[f->texts];
  uint32_t h = 2166136261u;
  for (int j = 0; j < t->len; j++) h = (h ^ t->text[j]) * 16777619u;
  h ^= h >> 15;
  size_t at = h & (x->size - 1);
  for (; x->at[at]; at = (at + 1) & (x->size - 1)) {
    const Text *o = &f->text[x->at[at] - 1];
    if (o->hash == h && o->len == t->len && !memcmp(o->text, t->text, t->len)) return x->at[at] - 1;
  }
  t->hash = h; t->count = 0; t->decimals = 0; t->move = find_move(t); t->bake = 0; t->spellings = NULL; t->follower[0] = t->follower[1] = -1;
  t->odd = t->len > 1 && t->text[1] == HOLE && t->text[0] != 'N';
  for (int j = 0; j < t->numbers; j++) {
    const uint8_t c = t->letter[j];
    t->odd |= c == '-' || c == '.' || c == 'G' || c == 'M' || is_digit(c);
    t->reg[j] = t->text[0] == 'G' && (c == 'X' || c == 'Y' || c == 'E') && !memchr(t->letter, c, j) ? c == 'X' ? 0 : c == 'Y' ? 1 : 2 : OWN;
  }
  memset(t->piece, 0, sizeof(t->piece));
  for (int j = 0, k = 0; j < t->len; j++) if (t->text[j] != HOLE) t->piece[k]++;
  else { if (j && t->text[j - 1] != t->letter[k]) t->reg[k] = OWN; k++; }                     // "E0.5" with the 0 in the text: not the E of all moves
  x->at[at] = ++f->texts;
  return f->texts - 1;
}

// all that is in a number's spelling
static uint64_t spelling(const Number *n) { return (uint64_t)value(n) << 16 | n->decimals << 8 | n->flags; }
static void count_spellings(Text *t, const Number *n) {
  for (int j = 0; j < t->numbers; j++) {
    Spellings *s = &t->spellings[j];
    if (s->n > BAKE_MOST) continue;
    const uint64_t key = spelling(&n[j]);
    int k = 0; while (k < s->n && s->key[k] != key) k++;
    if (k == s->n) { s->key[k] = key; s->n++; }
  }
}
static int spell(const Number *n, uint8_t *to) {
  uint8_t d[24]; int k = 0, len = 0;
  for (int64_t v = llabs(value(n)); v; v /= 10) d[k++] = '0' + v % 10;
  while (k < n->decimals) d[k++] = '0';
  if (value(n) < 0) to[len++] = '-';
  if (k == n->decimals && !(n->flags & NO_WHOLE)) to[len++] = '0';
  while (k > n->decimals) to[len++] = d[--k];
  if (n->decimals) { to[len++] = '.'; while (k) to[len++] = d[--k]; }
  return len;
}

// put the chosen numbers of this line into its template's text; zero: and the 0 of its E ("E0.5")
static void bake(File *f, Texts *x, Line *l, int zero) {
  more_room(f, x);
  const Text *o = &f->text[l->text];
  Text *t = &f->text[f->texts];
  Number *n = &f->number[l->first], keep[NUMBERS];
  int len = 0, numbers = 0, h = 0;
  for (int i = 0; i < o->len; i++) {
    uint8_t d[24]; int size = 1;
    d[0] = o->text[i];
    if (d[0] == HOLE) {
      if (o->bake >> h & 1) size = spell(&n[h], d);
      else {
        t->letter[numbers] = o->letter[h]; keep[numbers] = n[h];
        if (zero && h == o->move >> 3) { if (len == TEXT_SIZE) return; t->text[len++] = '0'; keep[numbers].flags ^= WHOLE_0 | NO_WHOLE; }
        numbers++;
      }
      h++;
    }
    if (len + size > TEXT_SIZE) return;                        // too long: this line stays as it is
    memcpy(t->text + len, d, size); len += size;
  }
  if (len + 11 * numbers > LONGEST) return;                    // the 0 may be one byte too many
  t->len = (uint8_t)len; t->numbers = (uint8_t)numbers;
  memcpy(n, keep, numbers * sizeof(*n));
  l->text = find_text(f, x);
}

// The next line of the same text, for every line
static void link_lines(File *f) {
  int32_t *next = get(f->heap, f->texts + 1, sizeof(*next));
  for (int32_t i = 0; i < f->texts; i++) { next[i] = NEVER; f->text[i].count = 0; }
  for (size_t i = f->lines; i--;) { Line *l = &f->line[i]; if (l->text < 0) continue; l->next = next[l->text]; next[l->text] = (int32_t)i; f->text[l->text].count++; }
  release(next);
}

static uint8_t *find_relative(const File *f);
static const uint8_t *read_file(File *f, const uint8_t *in, size_t n) {
  size_t cap = 1, whole = n;                                 // lines; whole: up to the last '\n'
  while (whole && in[whole - 1] != '\n') whole--;
  for (size_t i = 0; i < n; i += 64) { uint8_t c = 0; for (size_t k = i; k < i + 64 && k < n; k++) c += in[k] == '\n'; cap += c; }
  if (cap >= INT32_MAX) longjmp(f->heap->none_left, 1);      // a line's number has 32 bits
  f->line = get(f->heap, cap + 1, sizeof(Line));
  f->cap = 3 * cap + NUMBERS;
  f->number = get(f->heap, f->cap, sizeof(Number));
  Texts x = { NULL, 1024 };
  f->text = get(f->heap, x.size / 2, sizeof(Text));
  f->lines = f->numbers = 0; f->texts = 0;
  x.at = get(f->heap, x.size, sizeof(*x.at));
  // what reads a line may look at LOOK_AHEAD bytes from its start. So the last ones are read from a copy, with zeros behind them
  uint8_t end[2 * LOOK_AHEAD + 1] = {0};
  const size_t from = n > LOOK_AHEAD ? n - LOOK_AHEAD : 0;
  memcpy(end, in + from, n - from);
  int32_t last = -1;                                                   // the text of the line before
  for (size_t i = 0; i < n;) {
    const uint8_t *s = i < from ? in + i : end + (i - from);
    if (f->numbers + NUMBERS > f->cap) { f->number = bigger(f->heap, f->number, f->cap, 2 * f->cap, sizeof(Number)); f->cap *= 2; }
    more_room(f, &x);
    Line *l = &f->line[f->lines];
    Text *t = &f->text[f->texts];                                      // the next free one
    l->text = -1; l->next = NEVER; l->first = (uint32_t)f->numbers;
    int32_t *guess = last >= 0 ? f->text[last].follower : NULL;
    size_t len = 0;
    for (int k = 0; k < 2 && guess && !len; k++) if (guess[k] >= 0 && (len = read_like(&f->text[guess[k]], s, f->number + f->numbers))) l->text = guess[k];
    if (!len && i < whole && (len = read_line(s, n - i, t, f->number + f->numbers, 0))) l->text = find_text(f, &x);
    if (!len) {
      const uint8_t *nl = memchr(in + i, '\n', n - i); len = nl ? (size_t)(nl - in) + 1 - i : n - i;
      if (len > TEXT_SIZE && len < 1000 && i + len < from && (l->skip = (uint16_t)read_end(s, len, t, f->number + f->numbers))) l->text = find_text(f, &x);
    }
    l->len = (uint16_t)(len < 1000 ? len : 1000);
    if (guess && guess[0] != l->text && l->text >= 0 && !l->skip && !f->text[l->text].odd) { guess[1] = guess[0]; guess[0] = l->text; }
    last = l->text;
    if (last >= 0) {
      t = &f->text[l->text];
      f->numbers += t->numbers;
      t->count++;
      if (t->numbers) {
        if (t->count == 1) t->first = (int32_t)f->lines;
        else f->line[t->last].next = (int32_t)f->lines;
        t->last = (int32_t)f->lines;
        // fewer lines than BAKE_USES never go into the text: no memory for them
        if (t->count == BAKE_USES) {
          t->spellings = get(f->heap, t->numbers, sizeof(Spellings));
          for (int32_t k = t->first; k != NEVER; k = f->line[k].next) count_spellings(t, &f->number[f->line[k].first]);
        }
        else if (t->count > BAKE_USES) count_spellings(t, &f->number[l->first]);
      }
    }
    f->lines++;
    i += len;
  }
  // which numbers go into the text. Not X and Y of G lines: they are the moves
  for (int32_t k = 0; k < f->texts; k++) {
    Text *t = &f->text[k];
    for (int j = 0; t->spellings && j < t->numbers; j++) {
      const Spellings *s = &t->spellings[j];
      if (t->text[0] == 'G' && (t->letter[j] == 'X' || t->letter[j] == 'Y')) continue;
      // in a template with an X (the moves) only a number that never changes: more variants of it break the runs
      if (s->n > 1 && memchr(t->letter, 'X', t->numbers)) continue;
      if (s->n <= BAKE_MOST && (s->n == 1 || s->n * t->len <= BAKE_TEXT) && t->count >= (uint32_t)s->n * BAKE_USES) t->bake |= 1 << j;
    }
    release(t->spellings); t->spellings = NULL;
  }
  const uint8_t *relative = find_relative(f);
  int dot = 0;
  for (size_t i = 0; i < f->lines; i++) {
    Line *l = &f->line[i];
    if (l->text < 0) continue;
    // "E0.5" in a file with "E.5" too: the 0 becomes text, or the format changes again and again
    int zero = 0;
    if (relative[i] && has_e(f->text[l->text].move)) {
      const Number *e = &f->number[l->first + (f->text[l->text].move >> 3)];
      dot |= e->flags & NO_WHOLE;
      zero = dot && e->flags & WHOLE_0 && e->decimals && value(e) > 0;
    }
    if (f->text[l->text].bake || zero) bake(f, &x, l, zero);
    Text *t = &f->text[l->text];
    if (t->numbers && f->number[l->first].decimals > t->decimals) t->decimals = f->number[l->first].decimals;
  }
  release(x.at);
  link_lines(f);
  return relative;
}

// ---- formats

// Does Marlin print n in this format as it was written?
static inline int fits(const Number *n, uint8_t format, int64_t *v) {
  const int decimals = format & 0x0F;
  if (n->decimals > decimals) return 0;
  if (format & TRIM ? n->flags & LAST_0 : n->decimals != decimals) return 0;
  if (n->flags & NO_WHOLE ? !(format & NO_ZERO) : n->flags & WHOLE_0 && n->decimals && format & NO_ZERO) return 0;
  if (!(format & TRIM) && !decimals && format & NO_ZERO) return 0;
  const int more = decimals - n->decimals;
  const int64_t x = value(n), most = power[DIGITS - 1 - more] * 10 - 1;      // MOST without its last digits
  if (x > most || x < -most) return 0;
  *v = x * power[more];
  return 1;
}

// The number and format for n: the format it has if that prints the same, else a new one. want: the most decimals of
// this number in the last RECENT lines, this one included. A trimmed format with more goes down to want: one "X10.12345"
// must not make every later X difference 100 times bigger. scale: the decimals its shared number has now, or -1.
static inline int choose(const Number *n, uint8_t now, int scale, uint8_t want, int64_t *v, uint8_t *format) {
  const uint8_t zero = n->flags & NO_WHOLE ? NO_ZERO : n->flags & WHOLE_0 && n->decimals ? 0 : now & NO_ZERO;
  if (scale >= 0 && want <= scale && now & TRIM) {
    *format = (now & 0xF0) | (uint8_t)scale;
    if (want == scale && fits(n, *format, v)) return 1;
  }
  *format = now;
  if (!(now & TRIM && want < (now & 0x0F)) && fits(n, now, v)) return 1;
  *format = want | TRIM | zero;
  if (fits(n, *format, v)) return 1;
  *format = n->decimals | (n->decimals ? zero : 0);
  return fits(n, *format, v);
}

// ---- layouts

// pred: the predictor of each layout. w: 1 to WIDEST bits, 0: the difference 0, 32 + k: constant k. abs: a bit for each constant that is a value
typedef struct { uint8_t n, pred[LAYOUTS], w[LAYOUTS][NUMBERS], bits[LAYOUTS], nc; uint16_t abs; uint64_t fast[LAYOUTS]; int32_t c[MOST_CONSTS]; } Layouts;

static int layout_size(int numbers) { return (5 * numbers + 9) / 8; }  // in its definition

static inline int width_of(int32_t v) {  // of a signed field: 0 to WIDEST, 31: too big
  const int w = bits_of((uint32_t)(v ^ v >> 31) << 1 | 1) - !v;
  return w > WIDEST ? 31 : w;
}
static inline int value_size(int32_t v) { return (bits_of((uint32_t)(v ^ v >> 31) | 1) + 7) / 7; }    // in bytes, 7 bits each

// ---- what the lines become, before the records are written

enum { E_LINE, E_DEFINE, E_FORMAT, E_TEXT };
typedef struct {
  uint8_t kind, slot; uint16_t k;                     // k: for E_LINE, not 0: the older move is from now on this many moves back
  int32_t text;
  union {
    struct { int32_t line; uint32_t at; };              // at: for E_LINE, where its differences are
    struct { uint8_t format[NUMBERS]; uint16_t place; };   // for E_DEFINE and E_FORMAT
  };
} Event;
typedef struct { Event *e; size_t n, cap; int32_t *d, *v; size_t nd; Heap *heap; int32_t slope, varied; int sets; } Plan;   // varied: the template that is in several slots, in the last `sets` ones

// A number of a template, or X, Y, E of all moves: what it is now. seen: the decimals as written in its last lines, 4 bits each, the newest
// lowest; most: the most of them, for `left` more lines
typedef struct { int64_t v; uint64_t seen; uint8_t scale, most, left; } Register;
static inline void saw(Register *r, uint8_t decimals) {
  r->seen = r->seen << 4 | decimals;
  if (decimals >= r->most) { r->most = decimals; r->left = RECENT - 1; }
  else if (!--r->left) {
    r->most = 0;
    for (int k = RECENT - 2; k >= 0; k--) { const uint8_t d = r->seen >> 4 * k & 15; if (d >= r->most) { r->most = d; r->left = (uint8_t)(RECENT - 1 - k); } }
  }
}

typedef struct {
  int32_t text;                           // -1: this slot is free
  int from, to;                           // its place in Marlin's memory, in 4 bytes
  int32_t next;                           // the line that needs it again
  Register own[NUMBERS];
  uint8_t format[NUMBERS];
  int cost;                               // of its definition, in bytes
  int32_t since, gain;                    // the line that defined it, -1: none; the bytes it saved up to now
} Template;

// What Marlin's memory needs for a template, in 4 bytes
static int room(const Text *t, int layouts, const uint8_t *format) {
  if (!t->numbers) return (4 + t->len + 3) / 4;
  int own = 0;
  for (int j = 0; j < t->numbers; j++) own += !(format[j] & SHARED);
  return 1 + layouts + t->numbers + (t->len - t->numbers + 3) / 4 + 4 * own;
}

// What a template is worth: the cost to define it again, by how soon that is
#define KEEP INT32_MAX      // Template.cost: it always stays
static double worth(const Template *t, int32_t now) { return t->cost == KEEP ? 1e20 : t->text < 0 || t->next == NEVER ? 0 : (double)t->cost / (t->next - now + 1); }

// A place and a slot for a new template: free ones, or those that are worth the least. Returns the slot, or -1 when the
// others are worth more than what the new one saves in its next line
static int make_room(Template *t, int need, int32_t now, int32_t next, int saves, int *place) {
  double w[SLOTS], best = 1e30;
  int free_slot = -1, last = 0;
  for (int i = 0; i < SLOTS; i++) {
    w[i] = worth(&t[i], now);
    if (t[i].text < 0) free_slot = i;
    else if (w[i] < w[last] || t[last].text < 0) last = i;
  }
  for (int i = 0; i <= 2 * SLOTS; i++) {  // at the start, or right behind or before another one
    const Template *by = &t[(i ? i - 1 : 0) / 2];
    const int from = !i ? 0 : i & 1 ? by->to : by->from - need;
    if ((i && by->text < 0) || from < 0 || from + need > PLACES) continue;
    double sum = 0;
    int covers = 0;
    for (int j = 0; j < SLOTS; j++) if (t[j].text >= 0 && t[j].from < from + need && t[j].to > from) { covers = 1; sum += w[j]; }
    if (!covers && free_slot < 0) sum = w[last];
    if (sum < best) { best = sum; *place = from; }
  }
  if (best > (double)saves / (next - now + 1)) return -1;
  for (int j = 0; j < SLOTS; j++)
    if (t[j].text >= 0 && t[j].from < *place + need && t[j].to > *place) { t[j].text = -1; free_slot = j; }
  if (free_slot < 0) free_slot = last;
  t[free_slot].from = *place;
  t[free_slot].to = *place + need;
  return free_slot;
}

// A template that goes and did not save what its definition costs: the next time its lines are text
static void judge(Template *t, const File *f, int32_t now) {
  if (t->since >= 0 && t->gain < 0) for (int32_t k = t->since; k < now; k = f->line[k].next) f->line[k].no_template = 1;
  t->since = -1;
}
static int define_bytes(const Text *x, const Layouts *y) {
  if (!x->numbers) return 5 + x->len;
  return 6 + x->len + x->numbers + y->n * layout_size(x->numbers) + 4 * y->nc;
}

static inline Event *add_event(Plan *p, int kind, int slot, int32_t line, int32_t text) {
  if (p->n == p->cap) { p->e = bigger(p->heap, p->e, p->n, p->cap * 2 + 4096, sizeof(Event)); p->cap = p->cap * 2 + 4096; }
  Event *e = &p->e[p->n++];
  e->kind = (uint8_t)kind; e->slot = (uint8_t)slot; e->k = 0; e->line = line; e->at = 0; e->text = text;
  return e;
}

static int may_drive(const Text *x) { return x->numbers == 1 && x->letter[0] == ':' && x->text[0] == ';' && x->len <= 32; }

// The usual line: its template is there, and all its numbers go in the formats that they have. Puts the differences in d, and the numbers in
// v if they are not of a move. Returns 0, and nothing has changed, if make_plan() has to look at it
static inline int usual_line(Template *t, Register *reg, const Text *x, const Number *n, int relative, int32_t *d, int32_t *v) {
  Register *r[NUMBERS];
  int64_t now[NUMBERS];
  if (x->move == DRIVER) return 0;
  for (int j = 0; j < x->numbers; j++) {
    const uint8_t format = t->format[j];
    const int shared = x->reg[j] != OWN, digits = format & 0x0F;
    const int fresh = relative && x->letter[j] == 'E' && (x->move != NO_MOVE || shared);
    r[j] = shared ? &reg[x->reg[j]] : &t->own[j];
    const int most = r[j]->most > n[j].decimals ? r[j]->most : n[j].decimals;
    if (!(format & TRIM) || most != digits || r[j]->scale != digits || !(format & FRESH) != !fresh || !fits(&n[j], format, &now[j])) return 0;
    const int64_t old = r[j]->v;
    if (llabs(now[j]) > BIGGEST / 2 || llabs(old) > BIGGEST / 2) return 0;
    d[j] = (int32_t)(old < 0 ? old - now[j] : now[j] - old);
    if (x->move == NO_MOVE) v[j] = now[j] < 1 << 30 && now[j] > -(1 << 30) ? (int32_t)now[j] : INT32_MIN;
  }
  for (int j = 0; j < x->numbers; j++) { r[j]->v = t->format[j] & FRESH ? 0 : now[j]; saw(r[j], n[j].decimals); }
  return 1;
}

// Which lines go in which slot, and the differences. relative: for each line, whether E starts at 0
static void make_plan(Plan *p, const File *f, const Layouts *lay, const uint8_t *relative) {
  Template t[SLOTS];
  Register reg[3];
  int8_t *slot_of = get(f->heap, f->texts + 1, 1);
  memset(slot_of, -1, f->texts + 1);
  memset(t, 0, sizeof(t));
  memset(reg, 0, sizeof(reg));
  for (int j = 0; j < SLOTS; j++) t[j].text = t[j].since = -1;
  p->n = p->nd = 0;
  const int first = SLOTS - p->sets, size = p->sets ? 1 + LAYOUTS + f->text[p->varied].numbers + (f->text[p->varied].len - f->text[p->varied].numbers + 3) / 4 : 0;
  for (int j = first; j < SLOTS; j++) { t[j].text = f->texts; t[j].from = PLACES - (SLOTS - j) * size; t[j].to = t[j].from + size; t[j].cost = KEEP; }
  if (!p->e) p->e = get(f->heap, p->cap = f->lines + f->lines / 8 + 4096, sizeof(Event));   // one for each line, and some
  if (!p->d) p->d = get(f->heap, f->numbers + NUMBERS, sizeof(*p->d));
  if (!p->v) p->v = get(f->heap, f->numbers + NUMBERS, sizeof(*p->v));    // the numbers themselves, not of moves
  for (int32_t k = 0; k < (int32_t)f->lines; k++) {
    const Line *l = &f->line[k];
    int slot = -1;
    if (l->text >= 0) {
      const Text *x = &f->text[l->text];
      const Number *n = f->number + l->first;
      slot = slot_of[l->text];
      if (slot >= 0 && t[slot].text != l->text) slot = -1;
      const int known = slot >= 0;
      if (!known && (l->next == NEVER || l->no_template)) { add_event(p, E_TEXT, 0, k, 0); continue; }
      if (known && usual_line(&t[slot], reg, x, n, relative[k], p->d + p->nd, p->v + p->nd)) { t[slot].next = l->next; goto add; }
      int64_t v[NUMBERS];
      uint8_t format[NUMBERS];
      int ok = 1;
      for (int j = 0; j < x->numbers && ok; j++) {
        const int shared = x->reg[j] != OWN;
        const int fresh = relative[k] && x->letter[j] == 'E' && (x->move != NO_MOVE || shared);  // retractions too
        const Register *r = shared ? &reg[x->reg[j]] : known ? &t[slot].own[j] : NULL;
        uint8_t want = n[j].decimals, now = known ? t[slot].format[j] : shared ? r->scale | TRIM : 0;
        if (r && r->most > want) want = r->most;
        if (x->move == DRIVER) want = x->decimals;           // always the same unit
        ok = choose(&n[j], now & (0x0F | TRIM | NO_ZERO), shared ? r->scale : -1, want, &v[j], &format[j]);
        format[j] |= (shared ? SHARED : 0) | (fresh ? FRESH : 0);
      }
      int place = 0;
      if (ok && !known) {
        const Layouts *y = x->numbers ? &lay[l->text] : NULL;
        const int sets = l->text == p->varied ? p->sets : 0;
        if (sets) { slot = first; place = t[first].from; }
        else slot = make_room(t, room(x, y ? y->n + y->nc : 0, format), k, l->next, l->len - l->skip, &place);
        if (slot >= 0) {
          Template *u = &t[slot];
          for (int j = 0; j < SLOTS; j++) if (t[j].text < 0 || j == slot) judge(&t[j], f, k);
          u->since = k; u->cost = define_bytes(x, y); u->gain = -u->cost; if (sets) u->cost = KEEP;
          u->text = l->text; slot_of[l->text] = (int8_t)slot;
          memset(u->own, 0, sizeof(u->own));
          memcpy(u->format, format, NUMBERS);
          for (int j = 0; j < (sets ? sets : 1); j++) {
            Event *e = add_event(p, E_DEFINE, slot + j, k, sets ? f->texts + j : l->text);
            e->place = (uint16_t)(place + j * size);
            memcpy(e->format, format, NUMBERS);
          }
        }
      }
      if (slot >= 0) t[slot].next = l->next;
      if (!ok) slot = -1;
      Register *r[NUMBERS];
      int64_t d;
      for (int j = 0; j < x->numbers && slot >= 0; j++) {
        r[j] = x->reg[j] != OWN ? &reg[x->reg[j]] : &t[slot].own[j];
        int64_t old = r[j]->v;
        if (x->reg[j] == 2 && old >= 0 && v[j] >= 0 && (v[j] - old > BIGGEST || old - v[j] > BIGGEST)) {
          old = v[j] / TOP_UNIT * TOP_UNIT + old % TOP_UNIT;
        }
        d = old < 0 ? old - v[j] : v[j] - old;               // more digits, or fewer: Marlin keeps the sign apart
        if (d > BIGGEST || d < -BIGGEST) slot = -1;
        p->d[p->nd + j] = (int32_t)d;
        if (x->move == NO_MOVE) p->v[p->nd + j] = v[j] < 1 << 30 && v[j] > -(1 << 30) ? (int32_t)v[j] : INT32_MIN;
      }
      if (slot >= 0) {
        for (int j = 0; j < x->numbers; j++) {
          if (format[j] != t[slot].format[j]) { Event *e = add_event(p, E_FORMAT, slot, k, l->text); e->k = (uint8_t)j; e->format[0] = t[slot].format[j] = format[j]; }
          r[j]->v = format[j] & FRESH ? 0 : v[j];
          r[j]->scale = format[j] & 0x0F;
          saw(r[j], n[j].decimals);
        }
      add:
        add_event(p, E_LINE, slot, k, l->text)->at = (uint32_t)p->nd;
        if (t[slot].gain < 1000) {
          t[slot].gain += l->len - l->skip;
          for (int j = 0; j < x->numbers; j++) t[slot].gain -= value_size(p->d[p->nd + j]);
        }
        p->nd += x->numbers;
      }
    }
    if (slot < 0) add_event(p, E_TEXT, 0, k, 0);
  }
  for (int j = 0; j < SLOTS; j++) judge(&t[j], f, NEVER);
  release(slot_of);
}

// ---- moves: E from the length

// for i = 0 to 48: sqrt((32 + 2 * i) << 25) rounded up, at most 65535
static const uint16_t root[49] = {
  32768, 33777, 34756, 35709, 36636, 37541, 38424, 39288, 40133, 40960, 41772, 42567, 43348, 44116, 44870, 45612,
  46341, 47060, 47768, 48465, 49152, 49830, 50499, 51160, 51811, 52455, 53091, 53719, 54340, 54954, 55561, 56162,
  56756, 57344, 57927, 58503, 59074, 59639, 60199, 60754, 61304, 61849, 62389, 62924, 63455, 63982, 64504, 65022,
  65535,
};

// The length of a move, sqrt(dx^2 + dy^2), as l / 2^shift, l < 2^16; 1 / 2^15 for no move. Marlin must get the same number
static uint32_t get_length(int32_t dx, int32_t dy, uint32_t *shift) {
  uint32_t s = ((uint32_t)dx * (uint32_t)dx + (uint32_t)dy * (uint32_t)dy) | 1;
  *shift = (uint32_t)(32 - bits_of(s)) >> 1;
  s <<= *shift * 2;
  const uint32_t i = (s >> 26) - 16;
  return root[i] + (((root[i + 1] - root[i]) * ((s >> 14) & 0xFFF)) >> 12);
}

typedef struct {                                             // as in Marlin
  uint32_t factor;
  int16_t past[PAST][2]; uint32_t past_at, back;
  uint32_t drive, step, drive_then, base; int32_t slope;
} Move;

static int32_t plus(int32_t a, int32_t b) { return (int32_t)((uint32_t)a + (uint32_t)b); }      // in 32 bits, more is cut off
static int32_t minus(int32_t a, int32_t b) { return (int32_t)((uint32_t)a - (uint32_t)b); }

enum { PREDICTORS = 3 };                                     // the most
typedef struct { int32_t dx, dy, e, x[PREDICTORS], y[PREDICTORS]; uint32_t l, shift; } Look;   // a line: its move, the E that the factor gives; x, y: what is left after each predictor

// What is left of a move after an older one (a, b): the number of the longer axis first, then the other one after it has gone along
// in the same direction. Lines next to each other are parallel, but not as long as each other
static inline void along(int32_t x, int32_t y, int32_t a, int32_t b, int32_t *first, int32_t *second) {
  if (abs(b) > abs(a)) { int32_t t = a; a = b; b = t; t = x; x = y; y = t; }
  const int32_t r = minus(x, a);
  *first = r; *second = minus(y, b);
  if (a && r >= -65536 && r < 65536) *second = minus(*second, (int32_t)((uint32_t)r * (uint32_t)b) / a);      // or it is too wide for a layout
}

static void start_moves(Move *m) { memset(m, 0, sizeof(*m)); m->back = 4; }

static inline void look(const Move *m, const int32_t *d, uint8_t move, Look *k) {      // without the predictors
  if (move >= DRIVER) return;
  k->dx = d[move & 7]; k->dy = d[(move & 7) + 1];
  if (!has_e(move)) return;
  k->l = get_length(k->dx, k->dy, &k->shift);
  k->e = (int32_t)(((k->l * m->factor >> k->shift) + 2048) >> 12);
}
static inline void look_back(const Move *m, const int32_t *d, uint8_t move, Look *k) {
  if (move == NO_MOVE) return;
  if (move == DRIVER) { k->x[1] = minus(d[0], m->step); k->x[2] = plus(d[0], m->step); k->y[1] = k->y[2] = 0; return; }
  const int16_t *old = m->past[(m->past_at - m->back) % PAST];
  along(k->dx, k->dy, old[0], old[1], &k->x[1], &k->y[1]);
}
static inline void go_on(Move *m, const Look *k, const int32_t *d, uint8_t move) {
  if (move == NO_MOVE) return;
  if (move == DRIVER) {
    m->step = (uint32_t)d[0]; m->drive += m->step;
    m->factor = m->base + (uint32_t)((int32_t)((m->drive - m->drive_then) * (uint32_t)m->slope) >> 16);
    return;
  }
  m->past[m->past_at][0] = (int16_t)k->dx; m->past[m->past_at][1] = (int16_t)k->dy; m->past_at = (m->past_at + 1) % PAST;
  if (!has_e(move)) return;
  const int32_t e = d[move >> 3];
  if ((uint32_t)minus(e, k->e) + 8 < 16) return;
  if (e > 0 && k->shift < 10) m->factor = ((uint32_t)e << 12 << k->shift) / k->l;
  if (!e) m->factor = 0;                                     // or an E that stays the same is never predicted again
  m->base = m->factor; m->drive_then = m->drive;
}
static void defined(Move *m, uint8_t move, int32_t slope) { if (move == DRIVER) { m->drive = m->step = 0; m->slope = slope; } }

// One line for fit(): the width of every number, 8 bits each, with each predictor; E is always predicted
// k: for every number 4 bits: which of its frequent differences this is, and 4 bits: which of its frequent values (0: none)
typedef struct { uint64_t w[PREDICTORS], k; uint32_t bytes, count; } Widths;
static int in_layout(uint64_t w, uint64_t layout) { return (((layout | HIGH) - w) & HIGH) == HIGH; }
static uint64_t put_width(uint64_t w, int j, uint64_t v) { return (w & ~(0xFFull << 8 * j)) | v << 8 * j; }

typedef struct { uint64_t w, k, mask; uint8_t bits, pred; } Candidate;                 // k, mask: the constants
#define FREQUENT 6
typedef struct { int32_t v[NUMBERS][2][FREQUENT]; uint8_t n[NUMBERS][2]; } Frequent;     // the most frequent differences [0] and values [1]

// For a move: none, or an older move. For a driver: none, its last difference, or that one negative
static int predictors(uint8_t move) { return move == NO_MOVE ? 1 : move == DRIVER ? 3 : 2; }
static int by_count(const void *a, const void *b) {
  const Widths *x = a, *y = b;
  return x->count != y->count ? (x->count > y->count ? -1 : 1) : memcmp(x, y, offsetof(Widths, count));
}

#define FREE_FIELD 0x7F                                       // in Candidate.w: a constant

#define TOP 1000           // how many different lines of a template count
#define EACH 200           // layouts to try: of so many different lines, for each predictor
#define OFTEN 60           // and with constants, of so many
#define AGAIN 3
#define SIZE_POOL 8192
#define PRICE 200          // a place in Marlin's memory is worth a bit for so many lines of the sample: for lines that are no moves, they took most of it
typedef struct { Candidate *c; size_t n; uint32_t *hash, mask; } Pool;      // mask: the size of the hash table - 1
static void add_candidate(Pool *p, Candidate c, int numbers) {  // once
  uint32_t h = (uint32_t)(((c.w ^ c.k * 0x9E3779B97F4A7C15ull ^ c.mask * 77 ^ c.pred) * 0xC2B2AE3D27D4EB4Full) >> 40) & p->mask;
  for (; p->hash[h]; h = (h + 1) & p->mask) { const Candidate *o = &p->c[p->hash[h] - 1]; if (o->w == c.w && o->k == c.k && o->mask == c.mask && o->pred == c.pred) return; }
  int s = SELECT; for (int j = 0; j < numbers; j++) { const int w = c.w >> 8 * j & 0xFF; s += w == FREE_FIELD ? 0 : w; }
  c.bits = (uint8_t)s;
  p->c[p->n++] = c; p->hash[h] = (uint32_t)p->n;
}
// The same, if its numbers are not too wide
static void add_line(Pool *p, Candidate c, int numbers) {
  for (int j = 0; j < numbers; j++) { const int w = c.w >> 8 * j & 0xFF; if (w != FREE_FIELD && w > WIDEST) return; }
  add_candidate(p, c, numbers);
}

typedef struct { const uint64_t *w[PREDICTORS]; const uint32_t *w4[PREDICTORS]; const uint64_t *k; const uint32_t *count; const uint8_t *cost; size_t m; } Lines;
// Most templates have up to 4 numbers. w4: the widths of these in 32 bits, or NULL: twice as many at once
static inline int takes(uint32_t layout, uint32_t w) { return !(~((layout | (uint32_t)HIGH) - w) & (uint32_t)HIGH); }
static uint64_t gain_of(const Lines *l, const Candidate *c) {
  if (l->w4[0] && !c->mask) {
    const uint32_t *w = l->w4[c->pred], *count = l->count, layout = (uint32_t)c->w, bits = c->bits;
    const uint8_t *cost = l->cost;
    uint32_t s = 0;                                          // enough for a sample
    for (size_t i = 0; i < l->m; i++) { const uint32_t save = cost[i] > bits ? cost[i] - bits : 0; s += (takes(layout, w[i]) ? save : 0) * count[i]; }
    return s;
  }
  const uint64_t *w = l->w[c->pred], layout = c->w | HIGH, k = c->k, mask = c->mask;
  const int bits = c->bits;
  uint64_t s = 0;
  if (mask) for (size_t i = 0; i < l->m; i++) { const int save = l->cost[i] - bits; s += save > 0 && ((layout - w[i]) & HIGH) == HIGH && !((l->k[i] ^ k) & mask) ? (uint64_t)save * l->count[i] : 0; }
  else for (size_t i = 0; i < l->m; i++) { const int save = l->cost[i] - bits; s += (uint64_t)((save > 0 && ((layout - w[i]) & HIGH) == HIGH) ? save : 0) * l->count[i]; }
  return s;
}
static void take(const Lines *l, const Candidate *c, uint8_t *cost) {
  if (l->w4[0] && !c->mask) {
    const uint32_t *w = l->w4[c->pred], layout = (uint32_t)c->w;
    const uint8_t bits = c->bits;
    for (size_t i = 0; i < l->m; i++) cost[i] = takes(layout, w[i]) && bits < cost[i] ? bits : cost[i];
    return;
  }
  const uint64_t *w = l->w[c->pred];
  for (size_t i = 0; i < l->m; i++) if (c->bits < cost[i] && in_layout(w[i], c->w) && !((l->k[i] ^ c->k) & c->mask)) cost[i] = c->bits;
}

// The constant for number j of a candidate: its place in y->c, or -1: the difference 0. new: how many bytes more in the record
static int const_of(Layouts *y, const Frequent *q, const Candidate *c, int j, int *bytes) {
  const int k = c->k >> 8 * j & 0xFF, abs = k > 15;
  const int32_t v = q->v[j][abs][(abs ? k >> 4 : k) - 1];
  if (!abs && !v) return -1;
  for (int i = 0; i < y->nc; i++) if (y->c[i] == v && (y->abs >> i & 1) == abs) return i;
  *bytes += 4;
  if (y->nc == MOST_CONSTS) { *bytes = 1000; return 0; }
  y->c[y->nc] = v; y->abs |= (uint16_t)(abs << y->nc);
  return y->nc++;
}

// The best layouts for the lines u, sorted by count, and how many are allowed. spare: the bytes that the record has for them and their constants.
// top: how many different lines count; with less than TOP no other widths are tried. price: the bits that a place in Marlin's
// memory is worth, for a layout or a constant
static void fit(Heap *heap, Widths *u, size_t m, int numbers, int move, int spare, int allowed, size_t top, int64_t price, const Frequent *fr, Layouts *best) {
  if (m > top) {                                             // of the rare rest only some, counted more often
    const size_t some = top / 2;
    const uint32_t step = (uint32_t)((m - some) / (top - some) + 1);
    size_t to = some;
    for (size_t i = some + step / 2; i < m; i += step) { u[to] = u[i]; u[to++].count *= step; }
    m = to;
  }
  const int np = predictors((uint8_t)move);
  int kinds = 1; for (int j = 0; j < numbers; j++) kinds *= 3;  // ways to make numbers constant: none, a difference, a value
  // a file may have very many templates with a few lines: no more room than this one needs
  size_t room = np * (m < EACH ? m : EACH), size = 64;
  if (move == NO_MOVE) room += (m < OFTEN ? m : OFTEN) * kinds;
  if (room > SIZE_POOL) room = SIZE_POOL;
  while (size < 2 * room) size *= 2;
  Pool p = { get(heap, room, sizeof(Candidate)), 0, get(heap, size, sizeof(uint32_t)), (uint32_t)size - 1 };
  uint64_t *eff = get(heap, m * (PREDICTORS + 3), sizeof(*eff)), *ks = eff + PREDICTORS * m, *near_w = ks + m, *near_k = near_w + m;   // the widths with every predictor; the constants
  uint32_t *count = get(heap, 2 * m, sizeof(*count)), *near_count = count + m;
  uint8_t *cost = get(heap, 3 * m, 1), *others = cost + m, *near_cost = others + m;
  uint32_t *w4 = get(heap, 4 * m, sizeof(*w4)), *near_w4 = w4 + 3 * m;
  const Lines l = { { eff, eff + m, eff + 2 * m }, { numbers > 4 ? NULL : w4, w4 + m, w4 + 2 * m }, ks, count, cost, m };
  for (size_t i = 0; i < m; i++) { count[i] = u[i].count; ks[i] = u[i].k; }
  for (int pred = 0; pred < np; pred++) {
    for (size_t i = 0; i < m; i++) w4[pred * m + i] = (uint32_t)(eff[pred * m + i] = u[i].w[pred]);
    for (size_t i = 0, from = p.n; i < m && p.n < from + EACH; i++) add_line(&p, (Candidate){ .w = eff[pred * m + i], .pred = (uint8_t)pred }, numbers);
  }
  if (move == NO_MOVE) for (size_t i = 0; i < m && i < OFTEN && p.n < SIZE_POOL - 1000; i++) {   // the constants of the most frequent lines
    for (int x = 1; x < kinds; x++) {
      Candidate c = { .w = eff[i] }; int ok = 1;
      for (int j = 0, r = x; j < numbers; j++, r /= 3) if (r % 3) {
        const uint64_t mask = r % 3 == 1 ? 0x0F : 0xF0, k = ks[i] >> 8 * j & mask;
        if (!k) { ok = 0; break; }
        c.w = put_width(c.w, j, FREE_FIELD); c.k |= k << 8 * j; c.mask |= mask << 8 * j;
      }
      if (ok) add_line(&p, c, numbers);
    }
  }
  uint64_t plain = 0, *most_gain = get(heap, p.n + 1, sizeof(*most_gain));
  for (size_t i = 0; i < m; i++) { plain += (uint64_t)u[i].bytes * 8 * u[i].count; cost[i] = (uint8_t)(u[i].bytes * 8 + SELECT); }
  Candidate taken[LAYOUTS];
  int have = 0, used = 0;                                   // used: bytes in the record
  for (size_t c = 0; c < p.n; c++) most_gain[c] = gain_of(&l, &p.c[c]);
  for (; have < allowed && used + layout_size(numbers) <= spare; have++) {   // always the one that saves the most, with those before
    int64_t most = 0; size_t pick = 0; int pick_bytes = 0;
    // gains only get smaller: look at one again only if what it saved before is more than the best one now
    for (size_t c = 0; c < p.n; c++) {
      if ((int64_t)most_gain[c] <= most) continue;
      if (have) most_gain[c] = gain_of(&l, &p.c[c]);
      if ((int64_t)most_gain[c] <= most) continue;
      Layouts y = *best; int bytes = layout_size(numbers);
      if (p.c[c].mask) for (int j = 0; j < numbers; j++) if (p.c[c].mask >> 8 * j & 0xFF) const_of(&y, fr, &p.c[c], j, &bytes);
      if (used + bytes > spare) continue;
      const int64_t g = (int64_t)most_gain[c] - 8 * (bytes + 1) - price * (1 + (bytes - layout_size(numbers)) / 4);
      if (g > most) { most = g; pick = c; pick_bytes = bytes; }
    }
    if (!most) break;
    const Candidate *c = &p.c[pick];
    int none = 0;
    for (int j = 0; j < numbers; j++) if (c->mask >> 8 * j & 0xFF) const_of(best, fr, c, j, &none);
    used += pick_bytes;
    taken[have] = *c;
    take(&l, c, cost);
  }
  best->n = (uint8_t)have;
  // each one a bit wider or narrower, with the others as they are, until none gets better
  for (int h = 0, same = 0, left = top == TOP ? AGAIN * have : 0; same < have && left; h = (h + 1) % have, left--) {
    for (size_t i = 0; i < m; i++) others[i] = (uint8_t)(u[i].bytes * 8 + SELECT);
    for (int g = 0; g < have; g++) if (g != h) take(&l, &taken[g], others);
    same++;
    for (int more = 1; more;) {
      more = 0;
      const Candidate c = taken[h];
      // only the lines that one of these could take
      const uint64_t *w = l.w[c.pred], widest = (c.w + (0x0202020202020202ull & ~(c.w >> 5))) | HIGH;   // not a FREE_FIELD
      size_t n = 0;
      for (size_t i = 0; i < m; i++) {
        near_w[n] = w[i]; near_w4[n] = (uint32_t)w[i]; near_k[n] = ks[i]; near_count[n] = count[i]; near_cost[n] = others[i];
        n += ((widest - w[i]) & HIGH) == HIGH && others[i] + 4 > c.bits && !((ks[i] ^ c.k) & c.mask);
      }
      const Lines near = { { near_w, near_w, near_w }, { numbers > 4 ? NULL : near_w4, near_w4, near_w4 }, near_k, near_count, near_cost, n };
      uint64_t now = gain_of(&near, &c);
      for (int x = 0; x < numbers; x++) for (int y = x; y < numbers; y++) for (int dx = -2; dx <= 2; dx++) for (int dy = -2; dy <= 2; dy++) {
        if (!dx || (x == y) != !dy) continue;
        const int wx = (int)(c.w >> 8 * x & 0xFF) + dx, wy = (int)(c.w >> 8 * y & 0xFF) + dy;
        if (wx < 0 || wx > WIDEST || (dy && (wy < 0 || wy > WIDEST))) continue;    // or it is a FREE_FIELD
        Candidate q = c; q.w = put_width(q.w, x, (uint64_t)wx); if (dy) q.w = put_width(q.w, y, (uint64_t)wy);
        q.bits = (uint8_t)(c.bits + dx + dy);
        const uint64_t g = gain_of(&near, &q);
        if (g > now) { now = g; taken[h] = q; more = 1; same = 0; }
      }
    }
    if (!same) same = 1;
  }
  for (size_t i = 0; i < m; i++) cost[i] = (uint8_t)(u[i].bytes * 8 + SELECT);
  for (int h = 0; h < have; h++) take(&l, &taken[h], cost);
  uint64_t now = 8 * (uint64_t)used + 32;
  for (size_t i = 0; i < m; i++) now += (uint64_t)cost[i] * u[i].count;
  if (now >= plain) best->n = best->nc = 0;
  for (int h = 1; h < have; h++) for (int g = h; g && taken[g].bits < taken[g - 1].bits; g--) { const Candidate c = taken[g]; taken[g] = taken[g - 1]; taken[g - 1] = c; }   // the first one that fits is the best
  for (int h = 0; h < best->n; h++) {
    const Candidate *c = &taken[h]; int none = 0;
    best->pred[h] = c->pred; best->bits[h] = c->bits; best->fast[h] = c->w;
    for (int j = 0; j < numbers; j++) best->w[h][j] = (uint8_t)(c->mask >> 8 * j & 0xFF ? 32 + (unsigned)const_of(best, fr, c, j, &none) : c->w >> 8 * j & 0xFF);
    for (int j = 0; j < numbers; j++) if (best->w[h][j] == 31) best->w[h][j] = 0;
  }
  release(most_gain); release(cost); release(count); release(w4); release(eff); release(p.hash); release(p.c);
}

// The layout for a line, or -1: as bytes. d, v: its differences and numbers, for the constants
static int pick_layout(const Layouts *y, const Widths *w, int numbers, int move, const int32_t *d, const int32_t *v) {
  const int size = (int)w->bytes * 8 + SELECT + 1;
  for (int h = 0; h < y->n && y->bits[h] < size; h++) {
    if (!in_layout(w->w[y->pred[h]], y->fast[h])) continue;
    int ok = 1;
    if (move == NO_MOVE) for (int j = 0; j < numbers && ok; j++) {
      const int k = y->w[h][j];
      if (!k) ok = !d[j]; else if (k >= 32) ok = (y->abs >> (k - 32) & 1 ? v[j] : d[j]) == y->c[k - 32];
    }
    if (ok) return h;
  }
  return -1;
}

static inline void line_widths(const int32_t *d, int numbers, int move, const Look *k, Widths *w) {
  *w = (Widths){ .count = 1 };
  for (int j = 0; j < numbers; j++) { w->w[0] |= (uint64_t)width_of(d[j]) << 8 * j; w->bytes += (uint32_t)value_size(d[j]); }
  if (has_e(move)) w->w[0] = put_width(w->w[0], move >> 3, (uint64_t)width_of(minus(d[move >> 3], k->e)));
  for (int p = 1; p < predictors((uint8_t)move); p++) {
    w->w[p] = put_width(w->w[0], move == DRIVER ? 0 : move & 7, (uint64_t)width_of(k->x[p]));
    if (move != DRIVER) w->w[p] = put_width(w->w[p], (move & 7) + 1, (uint64_t)width_of(k->y[p]));
  }
}

// The different lines of a text, counted
static uint32_t hash_widths(const Widths *w) { return (uint32_t)((w->w[0] * 0x9E3779B97F4A7C15ull ^ (w->k * 31 + w->w[1] * 5 + w->w[2] * 3 + w->bytes) * 0xC2B2AE3D27D4EB4Full) >> 32); }
static int by_value(const void *a, const void *b) { const int32_t x = *(const int32_t*)a, y = *(const int32_t*)b; return (x > y) - (x < y); }
typedef struct { Widths *u; uint32_t n, *at, size; } Table;
static void count_widths(Heap *heap, Table *t, const Widths *w) {
  if (2 * t->n >= t->size) {
    const uint32_t size = t->size ? 4 * t->size : 64;
    t->u = bigger(heap, t->u, t->n, size / 2, sizeof(Widths));
    release(t->at); t->at = get(heap, size, sizeof(*t->at)); t->size = size;
    for (uint32_t i = 0; i < t->n; i++) { uint32_t h = hash_widths(&t->u[i]) & (size - 1); while (t->at[h]) h = (h + 1) & (size - 1); t->at[h] = i + 1; }
  }
  uint32_t h = hash_widths(w) & (t->size - 1);
  for (; t->at[h]; h = (h + 1) & (t->size - 1)) {
    Widths *o = &t->u[t->at[h] - 1];
    if (!memcmp(o, w, offsetof(Widths, count))) { o->count++; return; }
  }
  t->u[t->n] = *w; t->at[h] = ++t->n;
}

// the differences and values that come often, for the texts that are no moves
static Frequent *find_frequent(const Plan *p, const File *f) {
  enum { SAMPLE = 4096 };
  Frequent *fr = get(f->heap, f->texts + 1, sizeof(*fr));
  uint32_t *first = get(f->heap, f->texts + 1, sizeof(*first)), *seen = get(f->heap, f->texts + 1, sizeof(*seen));
  uint32_t total = 0;
  for (int32_t i = 0; i < f->texts; i++) { first[i] = total; if (f->text[i].move == NO_MOVE && f->text[i].numbers && f->text[i].count >= 4) total += f->text[i].count < SAMPLE ? f->text[i].count : SAMPLE; }
  first[f->texts] = total;
  uint32_t *at = get(f->heap, total + 1, sizeof(*at));
  for (size_t i = 0; i < p->n; i++) {
    const Event *e = &p->e[i];
    if (e->kind != E_LINE) continue;
    const uint32_t room = first[e->text + 1] - first[e->text];
    if (!room) continue;
    const uint32_t step = (f->text[e->text].count + room - 1) / room, k = seen[e->text]++;
    if (k % step == 0 && k / step < room) at[first[e->text] + k / step] = e->at + 1;
  }
  int32_t *v = get(f->heap, SAMPLE, sizeof(*v));
  for (int32_t i = 0; i < f->texts; i++) for (int j = 0; j < f->text[i].numbers; j++) for (int abs = 0; abs < 2; abs++) {
    uint32_t n = 0, c[FREQUENT] = {0};
    for (uint32_t k = first[i]; k < first[i + 1]; k++) if (at[k]) v[n++] = (abs ? p->v : p->d)[at[k] - 1 + j];
    qsort(v, n, sizeof(*v), by_value);
    for (uint32_t a = 0, b; a < n; a = b) {
      for (b = a + 1; b < n && v[b] == v[a];) b++;
      if (b - a < 2 || (b - a) * 200 < n || v[a] >= 1 << 29 || v[a] <= -(1 << 29)) continue;
      int k = FREQUENT;
      while (k && c[k - 1] < b - a) k--;
      if (k == FREQUENT) continue;
      for (int q = FREQUENT - 1; q > k; q--) { c[q] = c[q - 1]; fr[i].v[j][abs][q] = fr[i].v[j][abs][q - 1]; }
      c[k] = b - a; fr[i].v[j][abs][k] = v[a];
      if (fr[i].n[j][abs] < FREQUENT) fr[i].n[j][abs]++;
    }
  }
  release(v); release(at); release(seen); release(first);
  return fr;
}

static int spare_of(const Text *x) { return RECORD - 8 - x->len - x->numbers - (x->move == DRIVER ? 3 : 0); }   // bytes for layouts and constants

// The best layouts for text i, with the lines in t
static void fit_text(const File *f, Table *t, const Frequent *fr, int32_t i, Layouts *lay) {
  const Text *x = &f->text[i];
  const int most = lay->n;
  uint32_t lines = 0;
  for (uint32_t k = 0; k < t->n; k++) lines += t->u[k].count;
  *lay = (Layouts){0};
  if (!most || lines < 4) return;
  qsort(t->u, t->n, sizeof(*t->u), by_count);
  fit(f->heap, t->u, t->n, x->numbers, x->move, spare_of(x), most, TOP, x->move == NO_MOVE ? (int64_t)f->lines / PRICE : 0, fr, lay);
}

// The layouts of all lines that are no moves. lay[i].n: how many text i may have
static void fit_others(const Plan *p, const File *f, Layouts *lay) {
  Table *t = get(f->heap, f->texts + 1, sizeof(*t));
  const Frequent *fr = find_frequent(p, f);
  Move m; start_moves(&m);
  for (size_t i = 0; i < p->n; i++) {
    const Event *e = &p->e[i];
    const Text *x = &f->text[e->text];
    if (e->kind == E_DEFINE) defined(&m, x->move, 0);
    if (e->kind != E_LINE || !x->numbers || x->move < DRIVER) continue;
    const int32_t *d = p->d + e->at;
    const Frequent *q = &fr[e->text];
    Widths w; Look k = {0};
    look_back(&m, d, x->move, &k); line_widths(d, x->numbers, x->move, &k, &w); go_on(&m, &k, d, x->move);
    for (int j = 0; j < x->numbers; j++) for (int a = 0; a < 2; a++)
      for (int g = 0; g < q->n[j][a]; g++) if (q->v[j][a][g] == (a ? p->v : p->d)[e->at + j]) { w.k |= (uint64_t)(g + 1) << (8 * j + 4 * a); break; }
    count_widths(f->heap, &t[e->text], &w);
  }
  for (int32_t i = 0; i < f->texts; i++) if (f->text[i].move >= DRIVER) fit_text(f, &t[i], &fr[i], i, &lay[i]);
}

static int best_of(const uint32_t *c, int n) { int b = 0; for (int j = 1; j < n; j++) if (c[j] > c[b]) b = j; return b; }

// ---- the path: for every move, how many moves back the older one is (D), and its set. The most frequent move has several sets of layouts, for
// walls, infill and so on: each is a template of its own, and they are always there. Marlin's state at a move that we can choose is only (D, set), and
// a path through these states costs the bits of its moves, and of the records and runs that it starts. best_path() looks for the cheapest one

#define RUN 8              // bits: what a run starts with
#define BACK_BITS 20       // a BACK record: 2 bytes, and half a byte before it; and it cuts the run
#define FRONTS 4           // the most D at a time
#define TRIES 2            // and new ones for a move
#define EARLY 8            // moves: a D often pays a little before the move where the hash finds it
#define STRETCH 4096       // the most moves of a path: then only the best D goes on
#define LOOKS 8            // the last moves of a place that the hash finds
#define PLACES_BITS 13
#define VECTORS 16384
#define SAMPLE_LINES 40000   // what the layouts are chosen from
#define SAMPLE_PIECE 1000    // in pieces of this many lines
#define RARE 16            // and a template gets a layout for so many lines of it in there, at least: each takes room from the others
#define CHUNK 8            // moves that go to a new set together
#define ROUNDS 3           // to fit the sets, and then choose again
#define ROUGH 300          // the most different lines that count, while there are not all sets yet
#define THIN 8             // and then it looks at one of so many chunks
#define THIN_CHUNK 256

// A move: the widths of its numbers without an older move; where a BACK record before it costs least, and if a run ends there; the D that
// the hash finds, here and for one of the next moves; and what best_path() chose
typedef struct { uint64_t w; int32_t dx, dy; uint32_t event, spot; uint16_t winner, early, back; uint8_t bytes, broken, set, bits; } Way;
typedef struct { size_t from, to; } Range;
// enter: for each text, the set that comes most often after it; after: for each set, the text that comes most often after it, or -1: the same set
typedef struct { Layouts y[SETS]; int n; int8_t *enter; int32_t after[SETS]; } Sets;
// What layouts take, for up to SETS sets of them, 8 bits for each set: fits: for a number and its width, the layouts where there is room for it; older: those
// for what is left after an older move. bits: for the layouts that take a move, what the smallest one costs; NO_ROOM if there is none
typedef struct { uint32_t fits[NUMBERS][32], older; uint8_t bits[SETS][256]; } Fits;
#define NO_ROOM 255
typedef struct { uint16_t back; int32_t cost[SETS]; } Front;                          // a D, and what the best path to it costs, for each set
// For each front: from: the set before each set, 2 bits; change: a bit for each set that came by a new D, from the front `best` and its set; before: or from this front
typedef struct { uint16_t back[FRONTS]; uint8_t before[FRONTS], from[FRONTS], change[FRONTS], best[SETS], set[SETS]; } Trace;
typedef struct { const Plan *p; const File *f; Sets s; Fits **fits; Way *way; int16_t (*old)[2]; size_t n; Trace *trace; } Search;      // fits: for each text, NULL: it has no layouts

static int line_at(const Plan *p, size_t i) { return i < p->n && p->e[i].kind == E_LINE ? p->e[i].text : -1; }
// Only X, Y and E of all moves: a number of its own would not be the same in every slot
static int can_vary(const Text *x) {
  for (int j = 0; j < x->numbers; j++) if (x->reg[j] == OWN) return 0;
  return x->move < DRIVER;
}
static void add_layouts(Fits *a, int set, const Layouts *y) {
  for (int h = 0; h < y->n; h++) {
    const uint32_t bit = 1u << (8 * set + h);
    for (int j = 0; j < NUMBERS; j++) for (uint64_t w = 0; w <= (y->fast[h] >> 8 * j & 0xFF); w++) a->fits[j][w] |= bit;
    if (y->pred[h]) a->older |= bit;
  }
  for (int m = 0; m < 256; m++) { int h = 0; while (h < y->n && !(m >> h & 1)) h++; a->bits[set][m] = h < y->n ? y->bits[h] : NO_ROOM; }
}

// What a move costs in each set. any: the layouts that take it without an older move; near: that take it if there is room for the rest of X and Y.
// plain: as bytes. Before there are layouts (a = NULL) X and Y take as many bits as they need, and one more if they are not 0: a layout is
// seldom exactly as wide
typedef struct { const Fits *a; uint32_t near, any; int plain, fixed, X; } Price;
typedef struct { uint8_t x, y; } Rest;                       // the widths of what is left of X and Y
static inline int field(int w) { return w + (w > 0); }
static inline int smaller(int a, int b) { return a < b ? a : b; }
static inline Price price_of(const Search *q, const Fits *a, const Way *o, const Text *t) {
  const int X = t->move & 7;
#define WIDTH(j) ((int)(o->w >> 8 * (j) & 31))
  Price c = { .a = a, .X = X, .plain = o->bytes * 8 + SELECT };
  if (!q->fits) {
    c.fixed = SELECT; for (int j = 0; j < t->numbers; j++) if (j != X && j != X + 1) c.fixed += WIDTH(j);
    c.plain = c.fixed + field(WIDTH(X)) + field(WIDTH(X + 1));
  }
  else if (a) {
    uint32_t fits = UINT32_MAX;
    for (int j = 0; j < t->numbers; j++) if (j != X && j != X + 1) fits &= a->fits[j][WIDTH(j)];
    c.near = fits & a->older; c.any = fits & ~a->older & a->fits[X][WIDTH(X)] & a->fits[X + 1][WIDTH(X + 1)];
  }
  return c;
}
static inline Rest rest_of(const Search *q, size_t i, uint32_t back) {     // q->old: every move, with PAST zeros before the first one, 16 bits as in Marlin
  const Way *o = &q->way[i]; const int16_t *old = q->old[i + PAST - back];
  int32_t x, y; along(o->dx, o->dy, old[0], old[1], &x, &y);
  return (Rest){ (uint8_t)width_of(x), (uint8_t)width_of(y) };
}
// own: in no set, they all cost the same
static inline void add_bits(const Price *c, Rest r, int own, int32_t *cost) {
  if (!c->a) { const int b = c->fixed ? smaller(c->plain, c->fixed + field(r.x) + field(r.y)) : c->plain; for (int k = 0; k < SETS; k++) cost[k] += b; return; }
  const uint32_t m = c->any | (c->near & c->a->fits[c->X][r.x] & c->a->fits[c->X + 1][r.y]);
  for (int k = 0; k < SETS; k++) cost[k] += smaller(c->a->bits[own ? 0 : k][m >> (own ? 0 : 8 * k) & 0xFF], c->plain);
}

// by 2 mm (with 3 decimals), and one of 8 directions
static uint32_t start_hash(uint32_t x, uint32_t y, int32_t dx, int32_t dy) {
  const int32_t ax = abs(dx), ay = abs(dy);
  const int way = (ax > ay / 2 ? dx < 0 ? 2 : 1 : 0) + (ay > ax / 2 ? dy < 0 ? 6 : 3 : 0);
  return ((uint32_t)((int32_t)x >> 11) * 73856093u ^ (uint32_t)((int32_t)y >> 11) * 19349663u ^ (uint32_t)way * 2654435761u) * 2246822519u >> (32 - PLACES_BITS);
}
static uint32_t vector_hash(int32_t dx, int32_t dy, int32_t dx0, int32_t dy0) {     // and the move before
  return ((uint32_t)(dx >> 5) * 2654435761u ^ (uint32_t)(dy >> 5) * 19349663u ^ (uint32_t)(dx0 >> 5) * 73856093u ^ (uint32_t)(dy0 >> 5) * 83492791u) >> 16 & (VECTORS - 1);
}

// All moves. What is in a Way, but back and set, does not depend on the path
static void find_ways(Search *q) {
  const Plan *p = q->p; const File *f = q->f;
  size_t n = 0, spot = 0;
  for (size_t j = 0; j < p->n; j++) n += p->e[j].kind == E_LINE && f->text[p->e[j].text].move < DRIVER;
  Way *way = q->way = get(f->heap, n + 1, sizeof(*way));
  q->old = get(f->heap, n + PAST, sizeof(*q->old));
  uint16_t (*start)[LOOKS] = get(f->heap, 1 << PLACES_BITS, sizeof(*start)), *vector = get(f->heap, VECTORS, sizeof(*vector));      // numbers of moves, + 1, their low 16 bits: an older one is only a bad guess
  uint32_t x = 0, y = 0; int32_t dx0 = 0, dy0 = 0; int cheap = -1;
  uint8_t then[SLOTS] = {0}, slot = 0;                       // the slot that came last after each; of the line before
  Move m; start_moves(&m); m.slope = p->slope;
  n = 0;
  for (size_t j = 0; j < p->n; j++) {
    const Event *e = &p->e[j];
    const Text *t = &f->text[e->text];
    if (e->kind == E_DEFINE) defined(&m, t->move, p->slope);
    if (e->kind != E_LINE) continue;
    const int good = !j || e[-1].kind != E_LINE ? 2 : then[slot] != e->slot;
    if (good > cheap) { cheap = good; spot = j; }
    then[slot] = e->slot; slot = e->slot;
    if (t->move == NO_MOVE) continue;
    const int32_t *d = p->d + e->at;
    Look l = {0}; look(&m, d, t->move, &l); go_on(&m, &l, d, t->move);
    if (t->move == DRIVER) continue;
    Widths w; line_widths(d, t->numbers, t->move, &l, &w);
    way[n] = (Way){ .w = w.w[0], .dx = l.dx, .dy = l.dy, .event = (uint32_t)j, .spot = (uint32_t)spot, .back = 4, .bytes = (uint8_t)w.bytes, .broken = cheap > 0 };
    q->old[n + PAST][0] = (int16_t)l.dx; q->old[n + PAST][1] = (int16_t)l.dy;
    uint16_t *const at = start[start_hash(x, y, l.dx, l.dy)], *const at2 = &vector[vector_hash(l.dx, l.dy, dx0, dy0)];
    const int turned = abs(l.dy) > abs(l.dx), longer = turned ? l.dy : l.dx;
    int most = width_of(l.dx) + width_of(l.dy);
    for (int a = 0; a <= LOOKS && most; a++) {
      const uint32_t back = (uint16_t)(n + 1 - (a < LOOKS ? at[a] : *at2));
      if (back - 1 >= f->heap->window || back > n || width_of(longer - q->old[n + PAST - back][turned]) >= most) continue;     // without a division
      const Rest r = rest_of(q, n, back);
      if (r.x + r.y < most) { most = r.x + r.y; way[n].winner = (uint16_t)back; }
    }
    // it is often worth it a little earlier too, where the hash did not find it
    if (way[n].winner && n && way[n].winner != way[n - 1].winner) for (size_t j = n, a = 0; j-- && a < EARLY && way[n].winner <= j; a++) {
      const Rest r = rest_of(q, j, way[n].winner);
      if (r.x + r.y >= width_of(way[j].dx) + width_of(way[j].dy)) break;
      if (!way[j].early) way[j].early = way[n].winner;
    }
    memmove(at + 1, at, (LOOKS - 1) * sizeof(*at));
    at[0] = *at2 = (uint16_t)++n;
    x += (uint32_t)l.dx; y += (uint32_t)l.dy; dx0 = l.dx; dy0 = l.dy; cheap = -1;
  }
  q->n = n;
  release(vector); release(start);
}

// The cheapest path for some moves, from where the path of those before ended. fixed: D stays as it is. It is Viterbi's search, but only the best D go on
#define FAR (1 << 24)      // the cost of a set that is not there
static void best_path(const Search *q, size_t from, size_t to, int fixed) {
  const uint32_t window = (uint32_t)q->f->heap->window;
  const int32_t text = q->p->varied;
  Way *way = q->way;
  Front now[FRONTS] = {{ .back = from ? way[from - 1].back : 4 }};
  int32_t none[SETS], stay[SETS];                            // bits: 0, and what it costs to stay in a set, if its lines name another template as their follower
  for (int k = 0; k < SETS; k++) {
    none[k] = k && k >= q->s.n ? FAR : 0; stay[k] = none[k] + (q->s.n && q->s.after[k] >= 0 ? RUN : 0);
    now[0].cost[k] = none[k] + (from && k != way[from - 1].set ? RUN : 0);
  }
  int nf = 1;
  for (size_t i = from; i < to; i++) {
    const Way *o = &way[i];
    Trace *t = &q->trace[i - from];
    const int32_t here = q->p->e[o->event].text;
    const int own = !q->s.n || here != text;
    const Price c = price_of(q, q->fits ? q->fits[here] : NULL, o, &q->f->text[here]);
    // what each set costs more here: to start a run with this line, and behind it
    int32_t enter[SETS] = {0}, leave[SETS] = {0}; int inside = 0;
    if (!own) {
      const int32_t was = line_at(q->p, o->event - 1ull), next = line_at(q->p, o->event + 1);
      inside = was == text;
      if (was >= 0 && !inside) for (int k = 0; k < SETS; k++) enter[k] = q->s.enter[was] == k ? 0 : RUN;
      if (next >= 0 && next != text) for (int k = 0; k < SETS; k++) leave[k] = q->s.after[k] == next ? 0 : RUN;
    }
    // the best way to a new D, for every set; from any set, if it is a line of the sets. The record cuts a run, if none starts here anyway
    int32_t change[SETS];
    for (int k = 0; k < SETS; k++) {
      int b = 0; for (int a = 1; a < nf; a++) if (now[a].cost[k] < now[b].cost[k]) b = a;
      change[k] = now[b].cost[k]; t->best[k] = (uint8_t)b; t->set[k] = (uint8_t)k;
    }
    if (!own) {
      int b = 0; for (int k = 1; k < SETS; k++) if (change[k] < change[b]) b = k;
      const int32_t v = change[b]; const uint8_t a = t->best[b];
      for (int k = 0; k < SETS; k++) { change[k] = v + none[k]; t->best[k] = a; t->set[k] = (uint8_t)b; }
    }
    for (int k = 0; k < SETS; k++) change[k] += (fixed ? FAR : BACK_BITS) + (o->broken && !inside ? enter[k] : RUN) + leave[k];
    Front next[FRONTS + TRIES]; uint8_t before[FRONTS + TRIES] = {0}, by[FRONTS + TRIES]; int32_t key[FRONTS + TRIES], best = INT32_MAX;
#define KEY(n) smaller(smaller((n).cost[0], (n).cost[1]), smaller((n).cost[2], (n).cost[3]))
    if (fixed) now[0].back = o->back;
    for (int a = 0; a < nf; a++) {
      int32_t *v = now[a].cost; int come = 0xE4, by_change = 0;
      if (!own) {
        if (inside) for (int k = 0; k < SETS; k++) v[k] += stay[k];
        int b = 0; for (int k = 1; k < SETS; k++) if (v[k] < v[b]) b = k;
        const int32_t limit = v[b] + (inside ? RUN : 0);
        for (int k = 0; k < SETS; k++) { const int less = v[k] > limit + none[k]; v[k] = less ? limit + none[k] : v[k]; come = less ? (come & ~(3 << 2 * k)) | b << 2 * k : come; }
      }
      Front *n = &next[a]; n->back = now[a].back; before[a] = (uint8_t)a;
      for (int k = 0; k < SETS; k++) { const int32_t u = v[k] + enter[k] + leave[k]; by_change |= (u > change[k]) << k; n->cost[k] = smaller(u, change[k]); }
      add_bits(&c, rest_of(q, i, n->back), own, n->cost);
      t->from[a] = (uint8_t)come; by[a] = (uint8_t)by_change;
      key[a] = KEY(*n); best = smaller(best, key[a]);
    }
    // new ones, if they are better for this move than what goes on, even if they do not pay yet
    int nn = nf;
    const int32_t far = BACK_BITS + RUN;
    if (!fixed) {
      int32_t least[SETS]; memcpy(least, change, sizeof(least)); add_bits(&c, (Rest){ 0, 0 }, own, least);
      const Front low = { .cost = { least[0], least[1], least[2], least[3] } };
      if (KEY(low) < best + far) for (int a = 0; a < 4; a++) {
        const uint16_t back = a == 0 ? o->winner : a == 1 ? o->early : (uint16_t)(now[0].back + (a == 2 ? 1 : -1));      // the layers differ a little
        int known = back - 1u >= window;
        for (int k = 0; k < nn; k++) known |= next[k].back == back;
        if (known) continue;
        Front n = { .back = back }; memcpy(n.cost, change, sizeof(change));
        add_bits(&c, rest_of(q, i, back), own, n.cost);
        const int32_t u = KEY(n);
        if (u >= best + far) continue;
        int k = nn - nf < TRIES ? nn++ : nf + TRIES;
        for (; k > nf && key[k - 1] > u; k--) if (k < nf + TRIES) { key[k] = key[k - 1]; next[k] = next[k - 1]; }
        if (k < nf + TRIES) { key[k] = u; next[k] = n; }
      }
      for (int a = nf; a < nn; a++) { by[a] = 0xFF; best = smaller(best, key[a]); }
    }
    // the best ones stay, sorted
    uint8_t at[FRONTS]; nf = 0;
    for (int a = 0; a < nn; a++) {
      if (key[a] >= best + far) continue;
      int k = nf < FRONTS ? nf++ : FRONTS;
      for (; k && key[at[k - 1]] > key[a]; k--) if (k < FRONTS) at[k] = at[k - 1];
      if (k < FRONTS) at[k] = (uint8_t)a;
    }
    for (int a = 0; a < nf; a++) {
      const int b = at[a];
      now[a].back = t->back[a] = next[b].back; t->before[a] = before[b]; t->change[a] = by[b];
      for (int k = 0; k < SETS; k++) now[a].cost[k] = next[b].cost[k] - best;
    }
  }
  int a = 0, k = 0; while (to > from && now[0].cost[k]) k++;
  for (size_t i = to; i-- > from;) {
    const Trace *t = &q->trace[i - from];
    way[i].set = (uint8_t)k; way[i].back = t->back[a];
    if (t->change[a] >> k & 1) { a = t->best[k]; k = t->set[k]; }
    else { a = t->before[a]; k = t->from[a] >> 2 * k & 3; }
  }
}

// The lines of moves i for fit()
static Widths widths_at(const Search *q, size_t i, int X) {
  const Way *o = &q->way[i]; const Rest r = rest_of(q, i, o->back);
  return (Widths){ .w = { o->w, put_width(put_width(o->w, X, (uint64_t)r.x), X + 1, (uint64_t)r.y) }, .bytes = o->bytes, .count = 1 };
}

static void find_followers(Search *q, const Range *r, int n) {
  const File *f = q->f; const int32_t text = q->p->varied; Sets *s = &q->s;
  uint32_t (*in)[SETS] = get(f->heap, f->texts + 1, sizeof(*in)), (*out)[SETS] = get(f->heap, f->texts + 1, sizeof(*out));
  for (int a = 0; a < n; a++) for (size_t i = r[a].from; i < r[a].to; i++) {
    const Way *o = &q->way[i];
    if (line_at(q->p, o->event) != text) continue;
    const int32_t was = line_at(q->p, o->event - 1ull), next = line_at(q->p, o->event + 1);
    if (was >= 0) in[was][o->set]++;
    if (next >= 0 && (next != text || (i + 1 < r[a].to && o[1].set == o->set))) out[next][o->set]++;
  }
  for (int32_t i = 0; i < f->texts; i++) s->enter[i] = (int8_t)best_of(in[i], SETS);
  for (int k = 0; k < SETS; k++) {
    int32_t best = text;
    for (int32_t i = 0; i < f->texts; i++) if (out[i][k] > out[best][k]) best = i;
    s->after[k] = best == text ? -1 : best;
  }
  release(in); release(out);
}

// Layouts for the moves of each set, and then the best sets again
static void fit_sets(Search *q, const Range *r, int n, size_t top) {
  static const Frequent none;
  const Text *x = &q->f->text[q->p->varied];
  Table t[SETS] = {{0}};
  for (int a = 0; a < n; a++) for (size_t i = r[a].from; i < r[a].to; i++)
    if (q->p->e[q->way[i].event].text == q->p->varied) { const Widths w = widths_at(q, i, x->move & 7); count_widths(q->f->heap, &t[q->way[i].set], &w); }
  Fits *fits = q->fits[q->p->varied]; *fits = (Fits){0};
  for (int k = 0; k < q->s.n; k++) {
    q->s.y[k] = (Layouts){0};
    if (t[k].n) { qsort(t[k].u, t[k].n, sizeof(*t[k].u), by_count); fit(q->f->heap, t[k].u, t[k].n, x->numbers, x->move, spare_of(x), LAYOUTS, top, 0, &none, &q->s.y[k]); }
    add_layouts(fits, k, &q->s.y[k]);
    release(t[k].u); release(t[k].at);
  }
  find_followers(q, r, n);
  for (int a = 0; a < n; a++) best_path(q, r[a].from, r[a].to, 1);
}

// The sets. Always the one with the most bits is split: its chunks that are above its average are a new one
static void find_sets(Search *q, const Range *all, int n) {
  const Text *x = &q->f->text[q->p->varied];
  Range *r = get(q->f->heap, (size_t)n * (SAMPLE_PIECE / THIN_CHUNK + 1), sizeof(*r)); int m = 0, c = 0;
  for (int a = 0; a < n; a++) for (size_t i = all[a].from; i < all[a].to; i += THIN_CHUNK)
    if (c++ % THIN == 0) r[m++] = (Range){ i, i + THIN_CHUNK < all[a].to ? i + THIN_CHUNK : all[a].to };
  q->s.enter = get(q->f->heap, q->f->texts + 1, 1);
  for (q->s.n = 1;; q->s.n++) {
    for (int k = 0; k < ROUNDS; k++) fit_sets(q, r, m, ROUGH);
    if (q->s.n == q->p->sets) break;
    uint32_t sum[SETS] = {0}, lines[SETS] = {0};
    for (int a = 0; a < m; a++) for (size_t i = r[a].from; i < r[a].to; i++) {
      Way *o = &q->way[i];
      o->bits = 0;
      if (q->p->e[o->event].text != q->p->varied) continue;
      const Price e = price_of(q, q->fits[q->p->varied], o, x);
      int32_t cost[SETS] = {0}; add_bits(&e, rest_of(q, i, o->back), 0, cost);
      o->bits = (uint8_t)cost[o->set]; sum[o->set] += o->bits; lines[o->set]++;
    }
    const int big = best_of(sum, q->s.n);
    for (int a = 0; a < m; a++) for (size_t i = r[a].from; i < r[a].to; i += CHUNK) {
      uint64_t bits = 0, in = 0; const size_t end = i + CHUNK < r[a].to ? i + CHUNK : r[a].to;
      for (size_t k = i; k < end; k++) if (q->way[k].set == big && q->way[k].bits) { bits += q->way[k].bits; in++; }
      if (bits * lines[big] > sum[big] * in) for (size_t k = i; k < end; k++) if (q->way[k].set == big) q->way[k].set = (uint8_t)q->s.n;
    }
  }
  release(r);
  for (int a = 0; a < n; a++) best_path(q, all[a].from, all[a].to, 1);
  for (int k = 1; k <= ROUNDS; k++) fit_sets(q, all, n, k < ROUNDS ? ROUGH : TOP);
}

// D and the set of every move, and the layouts of the moves: from pieces of the file, first with a rough price. lay has how many a text may have
static void find_path(Plan *p, const File *f, Layouts *lay) {
  static const Frequent none;
  Search q = { .p = p, .f = f, .trace = get(f->heap, STRETCH, sizeof(Trace)) };
  find_ways(&q);
  const int32_t step = f->lines > SAMPLE_LINES ? (int32_t)(f->lines / (SAMPLE_LINES / SAMPLE_PIECE)) + 1 : SAMPLE_PIECE;
  Range *r = get(f->heap, f->lines / (size_t)step + 1, sizeof(*r)); int n = 0;
  for (size_t i = 0; i < q.n; i++) {
    const int32_t line = p->e[q.way[i].event].line;
    if (line % step >= SAMPLE_PIECE) continue;
    if (!n || line / step != p->e[q.way[i - 1].event].line / step) r[n++].from = i;
    r[n - 1].to = i + 1;
  }
  Table *t = get(f->heap, f->texts + 1, sizeof(*t));
  for (int a = 0; a < n; a++) {
    best_path(&q, r[a].from, r[a].to, 0);
    for (size_t i = r[a].from; i < r[a].to; i++) {
      const int32_t text = p->e[q.way[i].event].text; const Widths w = widths_at(&q, i, f->text[text].move & 7);
      if (!p->sets || text != p->varied) count_widths(f->heap, &t[text], &w);
    }
  }
  q.fits = get(f->heap, f->texts + 1, sizeof(*q.fits));
  for (int32_t i = 0; i < f->texts; i++) if (f->text[i].move < DRIVER) {
    const int varied = p->sets && i == p->varied;
    if (!varied) fit_text(f, &t[i], &none, i, &lay[i]);
    if (varied || lay[i].n) { q.fits[i] = get(f->heap, 1, sizeof(Fits)); add_layouts(q.fits[i], 0, &lay[i]); }
  }
  if (p->sets) find_sets(&q, r, n);
  for (size_t i = 0; i < q.n; i += STRETCH) best_path(&q, i, i + STRETCH < q.n ? i + STRETCH : q.n, 0);
  uint16_t back = 4;
  for (size_t i = 0; i < q.n; i++) {
    const Way *o = &q.way[i]; Event *e = &p->e[o->event];
    if (p->sets && e->text == p->varied) { e->slot = (uint8_t)(SLOTS - p->sets + o->set); e->text = f->texts + o->set; }
    if (o->back != back) p->e[o->spot].k = back = o->back;
  }
  if (p->sets) memcpy(lay + f->texts, q.s.y, sizeof(q.s.y));
  release(q.way); release(q.old); release(q.trace); release(q.fits);
}

// The bits for all E with this driver. more: the bytes that its own numbers take more, with always the same unit
static uint64_t e_bits(const Plan *p, const File *f, int32_t driver, int32_t slope, int32_t *slopes, size_t *n, int64_t *more) {
  Move m; start_moves(&m); m.slope = slope;
  uint64_t bits = 0;
  int64_t last_v = 0, last_f = -1, v = 0;
  *more = 0;
  for (size_t i = 0; i < p->n; i++) {
    const Event *e = &p->e[i];
    if (e->kind == E_DEFINE && e->text == driver) { m.drive = m.step = 0; v = 0; }
    if (e->kind == E_FORMAT && e->text == driver) *more -= 3;
    if (e->kind != E_LINE) continue;
    const int32_t *d = p->d + e->at;
    if (e->text == driver) {
      const Number *number = &f->number[f->line[e->line].first];
      int64_t now = value(number);
      for (int j = number->decimals; j < f->text[driver].decimals && llabs(now) <= MOST; j++) now *= 10;
      const int32_t change = (int32_t)(now - v);
      Look k = {0}; look(&m, &change, DRIVER, &k); go_on(&m, &k, &change, DRIVER);
      *more += value_size(change) - value_size(d[0]);
      v = now;
      continue;
    }
    const uint8_t move = f->text[e->text].move;
    if (!has_e(move)) continue;
    Look k = {0}; look(&m, d, move, &k); go_on(&m, &k, d, move);
    const int32_t rest = minus(d[move >> 3], k.e);
    bits += (uint64_t)(rest ? 1 + bits_of((uint32_t)(rest ^ rest >> 31) | 1) : 1);
    if (slopes && d[move >> 3] > 0 && k.shift < 7) {
      const int64_t now = ((uint32_t)d[move >> 3] << 12 << k.shift) / k.l;
      const int64_t dv = v - last_v, s = dv ? (now - last_f) * 65536 / dv : 0;
      if (last_f >= 0 && dv && 8 * llabs(now - last_f) > last_f && llabs(s) < INT32_MAX) slopes[(*n)++] = (int32_t)s;     // short moves know it badly: only clear changes
      last_v = v; last_f = now;
    }
  }
  return bits;
}
// Does a number in a comment (";WIDTH:0.45") say how far E goes? Then factor = its value * slope + something, and
// Marlin keeps the factor right without learning it again. Sets that text's move to DRIVER
static void find_driver(Plan *p, File *f) {
  int32_t driver = -1; p->slope = 0;
  int32_t *slopes = get(f->heap, p->n + 1, sizeof(*slopes));
  int64_t none = 0, best = 0, more;
  uint32_t below = UINT32_MAX;
  for (int tries = 0; tries < 4; tries++) {                 // the most frequent ones
    int32_t c = -1;
    for (int32_t i = 0; i < f->texts; i++) {
      const Text *x = &f->text[i];
      if (may_drive(x) && x->count >= 16 && x->count < below && (c < 0 || x->count > f->text[c].count)) c = i;
    }
    if (c < 0) break;
    below = f->text[c].count;
    size_t n = 0;
    const int64_t without = (int64_t)e_bits(p, f, c, 0, slopes, &n, &more);
    if (!tries) none = best = without;
    if (n < 4) continue;
    qsort(slopes, n, sizeof(*slopes), by_value);
    const int64_t b = (int64_t)e_bits(p, f, c, slopes[n / 2], NULL, NULL, &more) + 8 * more;
    if (b + 64 < none && b < best) { best = b; driver = c; p->slope = slopes[n / 2]; }
  }
  release(slopes);
  if (driver < 0) return;
  Text *x = &f->text[driver];
  x->move = DRIVER;
  uint64_t last = 0;                                         // more than 64 bits are cut off
  for (size_t i = 0; i < p->n; i++) {                        // its differences again, in this unit
    const Event *e = &p->e[i];
    if (e->text != driver) continue;
    if (e->kind == E_DEFINE) last = 0;
    if (e->kind != E_LINE) continue;
    const Number *n = &f->number[f->line[e->line].first];
    const uint64_t v = (uint64_t)value(n) * (uint64_t)power[x->decimals - n->decimals];
    p->d[e->at] = (int32_t)(uint32_t)(v - last); last = v;
  }
}

// ---- the records. Everything above only proposes: which template goes where, which slot a line uses, how far back the older move is. What is
// written comes from here, and from what Marlin has at that point. A proposal that is not possible there is left out, and its lines go as text:
// so a wrong plan makes the file bigger, and never wrong

typedef struct {                                             // a slot, as Marlin has it
  int32_t text; const Layouts *y; int from, to;              // text: -1: nothing is there
  uint8_t follower, format[NUMBERS], want[NUMBERS];          // want: what the format has to be before its next line
  int64_t own[NUMBERS];
} Slot_out;
typedef struct { uint8_t slot; int32_t d[NUMBERS], v[NUMBERS]; } Line_out;
typedef struct {
  const File *f; const uint8_t *in; size_t n, at; int32_t line;      // the next line, and where it starts
  uint8_t *out, *o; size_t cap; uint64_t bits; int nbits;    // lowest bits first
  size_t text;                                               // where the size of the open TEXT is, or 0
  Slot_out t[SLOTS]; int64_t xye[3]; Move m;
  Line_out run[256]; int lines;                              // the lines of the run that is not written yet
} Out;

static inline void write_bits(Out *b, uint32_t v, int n) {   // n < 32; may write 8 bytes. No branches: how full it is is a surprise
  b->bits |= (uint64_t)(v & ((1u << n) - 1)) << b->nbits;
  b->nbits += n;
  store_8(b->o, b->bits);
  b->o += b->nbits >> 3; b->bits >>= b->nbits & ~7; b->nbits &= 7;
}
static void fill_byte(Out *b) { if (b->nbits) { b->o++; b->bits = 0; b->nbits = 0; } }      // it is there already
static void make_space(Out *b, size_t need) {
  const size_t have = (size_t)(b->o - b->out);
  if (b->cap - have >= need) return;
  uint8_t *p = realloc(b->out, b->cap = 2 * b->cap + need);
  if (!p) { free(b->out); longjmp(b->f->heap->none_left, 1); }
  b->out = p; b->o = p + have;
}

static void put_line(Out *b, const Line_out *l) {
  Look k = {0}; Widths w;
  const Slot_out *u = &b->t[l->slot]; const Text *x = &b->f->text[u->text]; const Layouts *y = u->y; const int32_t *d = l->d;
  int h = -1;
  if (!x->numbers) return;
  look(&b->m, d, x->move, &k);
  if (y->n) {
    look_back(&b->m, d, x->move, &k);
    line_widths(d, x->numbers, x->move, &k, &w);
    h = pick_layout(y, &w, x->numbers, x->move, d, l->v);
    write_bits(b, (uint32_t)(h < 0 ? LAYOUTS : h), SELECT);
  }
  if (h >= 0) {
    int32_t rest[NUMBERS];
    const int pred = y->pred[h];
    memcpy(rest, d, sizeof(rest));                           // all of them: faster
    if (has_e(x->move)) rest[x->move >> 3] = minus(rest[x->move >> 3], k.e);
    if (pred && x->move == DRIVER) rest[0] = k.x[pred];
    else if (pred) { int32_t *xy = rest + (x->move & 7); xy[0] = k.x[pred]; xy[1] = k.y[pred]; }
    for (int j = 0; j < x->numbers; j++) if (y->w[h][j] && y->w[h][j] < 32) write_bits(b, (uint32_t)rest[j], y->w[h][j]);
  }
  else for (int j = 0; j < x->numbers; j++) {
    int64_t v = d[j], half = 64;
    int n = 1;
    while (v < -half || v >= half) { half <<= 7; n++; }
    for (v += half; n--; v >>= 7) write_bits(b, (uint32_t)((v & 0x7F) | (n ? 0x80 : 0)), 8);
  }
  go_on(&b->m, &k, d, x->move);
}
static void end_run(Out *b) {
  const int r = b->lines;
  if (!r) return;
  make_space(b, 16 + (size_t)r * (1 + 5 * NUMBERS));
  write_bits(b, (uint32_t)((r > 6 ? 6 : r - 1) << 5 | b->run[0].slot), 8);
  if (r > 6) write_bits(b, (uint32_t)r, 8);
  for (int k = 0; k < r; k++) put_line(b, &b->run[k]);
  b->lines = 0; b->text = 0;
}
static void start(Out *b, uint8_t kind) { end_run(b); make_space(b, 2 * RECORD); write_bits(b, kind, 8); fill_byte(b); b->text = 0; }     // a record: what follows is at whole bytes

// The next line, or only its first bytes, as text
static size_t line_size(const Out *b) {
  const uint8_t *nl = b->f->line[b->line].len < 1000 ? NULL : memchr(b->in + b->at, '\n', b->n - b->at);
  return nl ? (size_t)(nl - b->in) + 1 - b->at : b->f->line[b->line].len < 1000 ? b->f->line[b->line].len : b->n - b->at;
}
static void put_text(Out *b, size_t len) {
  end_run(b);
  for (const uint8_t *s = b->in + b->at; len;) {
    if (!b->text || b->out[b->text] == RECORD - 4) { start(b, TEXT); b->text = (size_t)(b->o - b->out); *b->o++ = 0; }
    make_space(b, RECORD);
    size_t q = RECORD - 4u - b->out[b->text]; if (q > len) q = len;
    memcpy(b->o, s, q); b->out[b->text] += (uint8_t)q; b->o += q; s += q; len -= q;
  }
}
static void put_text_line(Out *b) { put_text(b, line_size(b)); b->at += line_size(b); b->line++; }

// bits 0-3: digits before the '.', TRIM, NO_ZERO, 6: FRESH, 7: not SHARED
static uint8_t format_byte(uint8_t f) {
  const int decimals = f & 0x0F;
  return (uint8_t)((DIGITS - decimals) | (decimals ? f & (TRIM | NO_ZERO) : 0) | (f & FRESH ? 0x40 : 0) | (f & SHARED ? 0 : 0x80));
}

// May this template be in Marlin? All its limits are here
static int legal(const Text *x, const Layouts *y, const uint8_t *format, int place) {
  const int n = x->numbers, layouts = n ? y->n : 0, consts = layouts ? y->nc : 0, driver = x->move == DRIVER, move = x->move < DRIVER;
  if (x->len > TEXT_SIZE || n > NUMBERS || x->len + 11 * n > LONGEST || layouts > LAYOUTS || consts > (move ? 0 : MOST_CONSTS)) return 0;
  if (place + room(x, layouts + consts, format) > PLACES) return 0;
  if (n && x->len + n + (consts > 0) + (driver ? 4 : move) + layouts * layout_size(n) + 4 * consts + 5 > RECORD) return 0;
  if (driver ? n != 1 : move && ((x->move & 7) + 1 >= n || (x->move >> 3 >= n && x->move >> 3 != NONE))) return 0;
  int ok = 1, holes = 0;
  for (int k = 0; k < x->len; k++) {
    ok &= (x->text[k] == '\n') == (k == x->len - 1);
    if (x->text[k] != HOLE) continue;
    ok &= holes < n && (format[holes] & 0x0F) < DIGITS && (!(format[holes] & SHARED) || (k && x->text[k - 1] == x->letter[holes]));    // Marlin knows X, Y and E by the letter
    holes++;
  }
  ok &= holes == n;
  for (int h = 0; h < layouts; h++) {
    int bits = SELECT;
    ok &= y->pred[h] < predictors(x->move);
    for (int j = 0; j < n; j++) {
      const int w = y->w[h][j], fixed = w >= 32, fast = (int)(y->fast[h] >> 8 * j & 0xFF);
      ok &= fixed ? fast == FREE_FIELD && w - 32 < consts : w <= WIDEST && (fast == w || (!w && fast == FREE_FIELD));
      bits += fixed ? 0 : w;
    }
    ok &= y->bits[h] == bits;
  }
  return ok;
}

static void put_template(Out *b, int slot, int32_t text, const Layouts *y, const uint8_t *format, int place, int follower, int32_t slope) {
  const Text *x = &b->f->text[text];
  const int layouts = x->numbers ? y->n : 0, consts = layouts ? y->nc : 0;
  if (!legal(x, y, format, place)) return;
  Slot_out u = { .text = text, .y = y, .from = place, .to = place + room(x, layouts + consts, format), .follower = (uint8_t)follower };
  memcpy(u.format, format, NUMBERS); memcpy(u.want, format, NUMBERS);
  start(b, NEW_TEMPLATE);
  uint8_t *o = b->o;
  *o++ = (uint8_t)(slot | layouts << 5); *o++ = (uint8_t)place; *o++ = (uint8_t)(follower | (x->move != NO_MOVE) << 5 | (consts > 0) << 6 | (place >> 8) << 7);
  memcpy(o, x->text, x->len); o += x->len;
  for (int j = 0; j < x->numbers; j++) *o++ = format_byte(format[j]);
  if (consts) *o++ = (uint8_t)consts;
  if (x->move == DRIVER) for (int k = 0; k < 32; k += 8) *o++ = (uint8_t)((uint32_t)slope >> k);
  else if (x->move != NO_MOVE) *o++ = x->move;
  for (int h = 0; h < layouts; h++) {
    uint32_t word = y->pred[h];
    for (int j = 0; j < x->numbers; j++) { const int w = y->w[h][j]; word |= (uint32_t)(!w ? 14 : w >= 32 ? w - 31 : 32 - w) << (2 + 5 * j); }
    for (int k = 0; k < layout_size(x->numbers); k++) *o++ = (uint8_t)(word >> 8 * k);
  }
  for (int c = 0; c < consts; c++) for (int k = 0; k < 32; k += 8) *o++ = (uint8_t)(((uint32_t)y->c[c] << 1 | (y->abs >> c & 1u)) >> k);
  b->o = o;
  for (int k = 0; k < SLOTS; k++) if (b->t[k].text >= 0 && b->t[k].from < u.to && b->t[k].to > u.from) b->t[k].text = -1;
  b->t[slot] = u;
  defined(&b->m, x->move, slope);
}

// The next line with the template in this slot, if Marlin prints it like that; else as text. back: the older move is from now on so many back, 0: as it was
static void put_next(Out *b, int slot, unsigned back) {
  const Line *l = &b->f->line[b->line];
  Slot_out *u = &b->t[slot];
  const Text *x = &b->f->text[u->text < 0 ? 0 : u->text];
  const Number *n = b->f->number + l->first;
  int64_t *at[NUMBERS], v[NUMBERS], d; int top = -1, same = 1;
  Line_out q; q.slot = (uint8_t)slot;
  if (back && back <= PAST) { start(b, (uint8_t)(BACK | (back - 1) >> 8)); *b->o++ = (uint8_t)(back - 1); b->m.back = back; }
  if (u->text < 0 || u->text != l->text) { put_text_line(b); return; }
  for (int j = 0; j < x->numbers; j++) {
    const uint8_t c = x->letter[j], format = u->want[j];
    at[j] = format & SHARED ? &b->xye[c == 'X' ? 0 : c == 'Y' ? 1 : 2] : &u->own[j];
    int64_t old = *at[j];
    if ((format & 0x0F) >= DIGITS || (format ^ u->format[j]) & SHARED || !fits(&n[j], format, &v[j])) { put_text_line(b); return; }
    if (at[j] == &b->xye[2] && old >= 0 && v[j] >= 0 && llabs(v[j] - old) > BIGGEST) { top = (int)(v[j] / TOP_UNIT); old = top * TOP_UNIT + old % TOP_UNIT; }     // its first two digits change first
    d = old < 0 ? old - v[j] : v[j] - old;                   // more digits, or fewer: Marlin keeps the sign apart
    if (d > BIGGEST || d < -BIGGEST) { put_text_line(b); return; }
    q.d[j] = (int32_t)d; q.v[j] = llabs(v[j]) < 1 << 30 ? (int32_t)v[j] : INT32_MIN;
    same &= format == u->format[j];
  }
  if (!same) for (int j = 0; j < x->numbers; j++) if (u->format[j] != u->want[j]) { start(b, NEW_FORMAT); *b->o++ = (uint8_t)(slot | j << 5); *b->o++ = format_byte(u->format[j] = u->want[j]); }
  if (top >= 0) { start(b, NEW_FORMAT); *b->o++ = 0xE0; *b->o++ = (uint8_t)top; }
  if (l->skip) put_text(b, l->skip);
  for (int j = 0; j < x->numbers; j++) *at[j] = u->format[j] & FRESH ? 0 : v[j];
  if (b->lines == 256 || (b->lines && b->t[b->run[b->lines - 1].slot].follower != slot)) end_run(b);
  b->run[b->lines++] = q;
  b->at += line_size(b); b->line++;
}

static uint8_t *put_records(const Plan *p, const File *f, const Layouts *lay, const uint8_t *in, size_t n, size_t *size) {
  uint8_t *follow = get(f->heap, p->n + 1, 1);               // for every definition, the slot that comes most often after it
  Out *b = get(f->heap, 1, sizeof(*b));
  uint32_t c[SLOTS][SLOTS] = {{0}};
  size_t def[SLOTS]; for (int s = 0; s < SLOTS; s++) def[s] = p->n;
  for (size_t i = 0; i < p->n; i++) {
    const Event *e = &p->e[i];
    if (e->kind == E_DEFINE) { follow[def[e->slot]] = (uint8_t)best_of(c[e->slot], SLOTS); def[e->slot] = i; memset(c[e->slot], 0, sizeof(c[0])); }
    else if (i && e->kind == E_LINE && !e->k && e[-1].kind == E_LINE) c[e[-1].slot][e->slot]++;
  }
  for (int s = 0; s < SLOTS; s++) follow[def[s]] = (uint8_t)best_of(c[s], SLOTS);
  b->f = f; b->in = in; b->n = n;
  start_moves(&b->m);
  for (int k = 0; k < SLOTS; k++) b->t[k].text = -1;
  make_space(b, n / 8 + 64);
  write_bits(b, START, 8);
  for (size_t i = 0; i < p->n; i++) {
    const Event *e = &p->e[i];
    const int32_t text = e->text < f->texts ? e->text : p->varied;     // one of the sets
    if (e->kind == E_DEFINE) put_template(b, e->slot, text, &lay[e->text], e->format, e->place, follow[i], p->slope);
    else if (e->kind == E_FORMAT) { for (int k = 0; k < SLOTS; k++) if (k == e->slot || (text == p->varied && b->t[k].text == text)) b->t[k].want[e->k] = e->format[0]; }
    else if ((size_t)e->line < f->lines) {
      while (b->line < e->line) put_text_line(b);            // every line is written, and in its order
      if (b->line == e->line && e->kind == E_LINE) put_next(b, e->slot, e->k);
      else if (b->line == e->line) put_text_line(b);
    }
  }
  while ((size_t)b->line < f->lines) put_text_line(b);
  end_run(b); make_space(b, 16);
  write_bits(b, NOTHING, -b->nbits & 7);
  *size = (size_t)(b->o - b->out);
  uint8_t *out = b->out;
  release(follow); release(b);
  return out;
}

// Is E relative? By the numbers, and not by M82 and M83: it only has to predict well, and files may say it wrong. E that often
// goes down is relative. For each line; groups of up to 200 moves
static uint8_t *find_relative(const File *f) {
  uint8_t *relative = get(f->heap, f->lines + 1, 1);
  int down = 0, up = 0, now = 0;
  size_t from = 0;
  int64_t last = 0;
  for (size_t i = 0; i <= f->lines; i++) {
    if (i == f->lines || down + up == 200) {
      if (down + up > 9 || !from) now = down * 5 > up;
      memset(relative + from, now, i - from);
      from = i; down = up = 0;
      if (i == f->lines) break;
    }
    const Line *l = &f->line[i];
    if (l->text < 0 || !has_e(f->text[l->text].move)) continue;
    const Number *n = &f->number[l->first + (f->text[l->text].move >> 3)];
    const int64_t e = value(n) * power[n->decimals < 6 ? 6 - n->decimals : 0];
    if (e > 0) { if (e < last) down++; else up++; last = e; }
  }
  return relative;
}

// How many sets there is room for. What they push out is measured, with plans for the sample; what they save is known only later, so it is
// what they usually do. 0: only the template itself
static int how_many_sets(const File *f, const Layouts *lay, const uint8_t *relative, int32_t varied) {
  static const int saves[SETS + 1] = { 0, 0, 16, 24, 30 };    // 1/16 bits for each of its lines
  File g = *f; Plan p = { .heap = f->heap, .varied = varied, .sets = SETS + 1 };
  g.line = get(f->heap, f->lines + 1, sizeof(Line));
  int64_t bits = INT64_MAX, more;                            // more: with one set more
  do {
    more = bits; p.sets--;
    memcpy(g.line, f->line, f->lines * sizeof(Line));        // make_plan() leaves marks
    make_plan(&p, &g, lay, relative);
    bits = (int64_t)f->text[varied].count * -saves[p.sets] / 16 + p.sets * 8 * RECORD;
    for (size_t i = 0; i < p.n; i++) {
      const Event *e = &p.e[i];
      if (e->kind == E_TEXT) bits += 8 * f->line[e->line].len;
      if (e->kind == E_DEFINE) bits += 8 * define_bytes(&f->text[e->text], &lay[e->text]);
    }
  } while (bits <= more && p.sets > 1);
  release(g.line); release(p.e); release(p.d); release(p.v);
  if (bits > more) p.sets++;
  return p.sets > 1 ? p.sets : 0;
}

// The layouts of most lines come from a sample; those of the moves later, from a sample that knows their older moves
static uint8_t *encode(Heap *heap, const uint8_t *in, size_t n, size_t *size) {
  if (setjmp(heap->none_left)) return NULL;
  File f = {0}, g;
  Plan p = { .varied = -1 }, q = p;
  f.heap = p.heap = q.heap = heap;
  const uint8_t *relative = read_file(&f, in, n), *some = relative;
  g = f;
  Layouts *lay = get(heap, f.texts + SETS, sizeof(*lay));
  for (int32_t i = 0; i < f.texts; i++) {                    // the room for them, if a sample has 4 lines or more of it
    const Text *x = &f.text[i];
    const uint64_t lines = f.lines > SAMPLE_LINES ? (uint64_t)x->count * SAMPLE_LINES / f.lines : x->count;      // in a sample
    int most = x->numbers * LAYOUTS > CELLS ? CELLS / x->numbers : LAYOUTS;
    while (most > 1 && lines < (uint64_t)most * RARE) most--;
    if (x->numbers && lines >= 4) lay[i].n = (uint8_t)most;
  }
  if (f.lines > SAMPLE_LINES + SAMPLE_LINES / 4) {
    const size_t pieces = SAMPLE_LINES / SAMPLE_PIECE, step = (f.lines - SAMPLE_PIECE) / (pieces - 1);
    uint8_t *r = get(heap, SAMPLE_LINES + 1, 1);
    g.line = get(heap, SAMPLE_LINES + 1, sizeof(Line)); g.lines = 0;
    for (size_t k = 0; k < pieces; k++) {
      memcpy(g.line + g.lines, f.line + k * step, SAMPLE_PIECE * sizeof(Line)); memcpy(r + g.lines, relative + k * step, SAMPLE_PIECE);
      g.lines += SAMPLE_PIECE;
    }
    some = r;
    link_lines(&g);
  }
  make_plan(&p, &g, lay, some);
  find_driver(&p, &g);
  q.slope = p.slope;
  fit_others(&p, &g, lay);
  for (int32_t i = 0; i < f.texts; i++) if (lay[i].n && can_vary(&f.text[i]) && (q.varied < 0 || f.text[i].count > f.text[q.varied].count)) q.varied = i;
  if (q.varied >= 0) {
    f.text = g.text = bigger(heap, f.text, f.texts, f.texts + SETS, sizeof(Text));
    for (int k = 0; k < SETS; k++) f.text[f.texts + k] = f.text[q.varied];
    q.sets = how_many_sets(&g, lay, some, q.varied);
  }
  release(p.d); release(p.v); release(p.e);
  make_plan(&q, &f, lay, relative);
  find_path(&q, &f, lay);
  return put_records(&q, &f, lay, in, n, size);
}

uint8_t *gcode_delta_encode(const uint8_t *in, size_t n, int low_ram, size_t *size) {
  if (n > SIZE_MAX / 9) return NULL;                         // 32 bits cannot count the bits of more
  Heap heap;
  heap.blocks.next = NULL;
  heap.window = low_ram ? PAST_LOW_RAM : PAST;
  uint8_t *out = encode(&heap, in, n, size);
  while (heap.blocks.next) release(heap.blocks.next + 1);
  return out;
}

// ---- the decoder, written from the description of the format and not from Marlin's code: it has to find the errors here

#define BLOCK 16384                      // the text goes out, or is compared, in pieces of about this size
#define LINE_ROOM 160                    // more than a line, or a TEXT record, can have
typedef struct {
  int from, to;                          // its place in Marlin's memory
  uint8_t used, follower, layouts, len, numbers, move, pred[LAYOUTS], format[NUMBERS];
  uint8_t w[LAYOUTS][NUMBERS], restart[LAYOUTS];   // the widths, 0 for a constant; a bit for each number that is new, not a difference
  int32_t constant[LAYOUTS][NUMBERS];    // or 0
  uint8_t text[TEXT_SIZE + 8], end[NUMBERS + 1];   // without the HOLEs: number k comes at end[k]
  int64_t last[NUMBERS], *at[NUMBERS];   // at: where the last value of each number is, here or in xye
} Slot;

static int format_ok(uint8_t f) { return (f & 0x0F) >= 1 && (f & 0x0F) <= (f & 0x10 ? DIGITS - 1 : DIGITS); }

// The next bits of in[0..n), 57 or more of them; 0 behind the end
static inline uint64_t peek(const uint8_t *in, size_t n, size_t bit) {
  const size_t i = bit >> 3;
  uint64_t v = 0;
  if (i < n && n - i >= 8) v = load_8(in + i);
  else for (size_t k = i; k < n; k++) v |= (uint64_t)in[k] << 8 * (k - i);
  return v >> (bit & 7);
}

// Up to 12 characters; it may write 24
static inline uint8_t *print_number(int64_t number, uint8_t format, uint8_t *to) {
  static const uint32_t power[9] = { 1, 10, 100, 1000, 10000, 100000, 1000000, 10000000, 100000000 };
  const int point = format & 0x0F, trim = format & 0x10, no_zero = format & 0x20;
  int end = DIGITS, first = 0;                     // of the 10 digits these are written: first to end - 1
  *to = '-'; to += number < 0;
  const uint64_t all = (uint64_t)(number < 0 ? -number : number);
  const uint32_t high = all < TOP_UNIT ? 0 : (uint32_t)(all / TOP_UNIT), low = (uint32_t)(all - high * (uint64_t)TOP_UNIT);
  // the 8 digits of low, by halves: 4 and 4, 2 each, 1 each; the first one is the lowest byte
  uint64_t v = low / 10000 | (uint64_t)(low % 10000) << 32;
  uint64_t tens = (v * 5243 >> 19) & 0x7F0000007Full;
  v = tens | (v - tens * 100) << 16;
  tens = (v * 103 >> 10) & 0xF000F000F000Full;
  v = tens | (v - tens * 10) << 8;
  if (trim) {                                      // no zeros at the end
    const uint32_t last = (uint32_t)(v >> 32);
    end -= last ? (32 - bits_of(last)) >> 3 : 4;
    if (!last) while (end > 2 && !(v >> 8 * (end - 3) & 0xFF)) end--;
    if (end < point) end = point;
  }
  v += 0x3030303030303030ull;
  if (!high && point >= 2) {
    const int about = bits_of(low | 1) * 1233 >> 12;
    first = DIGITS - about - (low >= power[about]);       // the digits of low: about, or one more
    if (first >= point) first = no_zero ? point : point - 1;
    if (first == point && end == point) { *to = '0'; return to + (trim != 0); }
    if (first < 2) { *to++ = '0'; first = 2; }            // 2 digits before the '.', and only one is needed
    store_8(to, v >> 8 * (first - 2)); to += point - first;
    if (end == point) return to;
    *to = '.'; store_8(to + 1, v >> 8 * (point - 2));
    return to + 1 + end - point;
  }
  uint8_t digit[2 * DIGITS] = { (uint8_t)('0' + high / 10), (uint8_t)('0' + high % 10) };
  store_8(digit + 2, v);
  while (first < point && digit[first] == '0') first++;
  if (first == point && !no_zero) first--;
  if (trim) while (end > point && digit[end - 1] == '0') end--;
  if (first == point && end == point) { *to = '0'; return to + (trim != 0); }
  memcpy(to, digit + first, DIGITS); to += point - first;
  if (end == point) return to;
  *to = '.'; memcpy(to + 1, digit + point, DIGITS);
  return to + 1 + end - point;
}

// Decode in[0..n): into out[0..size), or only compare with text[0..size) if there is no out
static size_t decode(const uint8_t *in, size_t n, uint8_t *out, const uint8_t *text, size_t size) {
  const size_t BAD = (size_t)-1;
  Slot t[SLOTS];
  int64_t xye[3] = {0};
  int16_t past[PAST][2];
  int back = 4; uint32_t moves = 0;
  memset(past, 0, sizeof(past));                   // the last moves, a ring: move k is at k % PAST
  uint32_t factor = 0, base = 0, drive = 0, drive_then = 0, step = 0, slope = 0;
  size_t i = 0, done = 0;
  uint8_t c, block[BLOCK + LINE_ROOM], *o = block;
  memset(t, 0, sizeof(t));
#define NEXT(c) do { if (i == n) return BAD; c = in[i++]; } while (0)
#define FLUSH() do { \
    const size_t k_ = (size_t)(o - block); \
    if (k_ > size - done) return BAD; \
    if (out) memcpy(out + done, block, k_); else if (memcmp(text + done, block, k_)) return BAD; \
    done += k_; o = block; } while (0)
  NEXT(c);
  if (c != START) return BAD;
  const size_t end = n * 8;
  size_t bit = i * 8;                    // the lines are here; the other records at i, and that is a whole byte
  while (bit < end) {
    uint32_t record = (uint32_t)peek(in, n, bit) & 0xFF;
    if (end - bit < 8) {                 // the end
      if (record != (1u << (end - bit)) - 1) return BAD;
      break;
    }
    bit += 8;
    if (record < 0xE0) {                 // lines
      int left = (int)(record >> 5) + 1;
      if (left == 7) { left = (int)(peek(in, n, bit) & 0xFF); bit += 8; if (!left) left = 256; }
      if (bit > end) return BAD;
      for (const Slot *u = &t[record & 31]; left--; u = &t[u->follower]) {
        int32_t d[NUMBERS];
        int layout = LAYOUTS;
        if (!u->used) return BAD;
        if (u->numbers && u->layouts) { layout = (int)(peek(in, n, bit) & 7); bit += SELECT; }
        const int fields = layout < u->layouts;
        if (fields) {
          for (int k = 0; k < u->numbers; k++) {
            const int w = u->w[layout][k];
            const int32_t sign = 1 << w >> 1;
            d[k] = (((int32_t)peek(in, n, bit) & ((1 << w) - 1)) ^ sign) - sign + u->constant[layout][k];
            bit += (size_t)w;
          }
          if (u->restart[layout]) for (int k = 0; k < u->numbers; k++) if (u->restart[layout] >> k & 1) *u->at[k] = 0;
        }
        else for (int k = 0; k < u->numbers; k++) {
          int64_t sum = 0, unit = 1;
          uint32_t v;
          do {
            if (unit == (int64_t)1 << 35) return BAD;
            v = (uint32_t)peek(in, n, bit); bit += 8;
            sum += (v & 0x7F) * unit; unit *= 128;
          } while (v & 0x80);
          sum -= unit / 2;
          if (sum < INT32_MIN || sum > INT32_MAX) return BAD;
          d[k] = (int32_t)sum;
        }
        if (bit > end) return BAD;
        const int pred = fields ? u->pred[layout] : 0;
        if (u->move == DRIVER) {
          if (pred) d[0] = pred & 1 ? plus(d[0], (int32_t)step) : minus(d[0], (int32_t)step);
          step = (uint32_t)d[0]; drive += step;
          factor = base + (uint32_t)((int32_t)((drive - drive_then) * slope) >> 16);
        }
        else if (u->move != NO_MOVE) {
          int32_t *x = &d[u->move & 7];
          if (pred) {
            const int16_t *old = past[(moves - (uint32_t)back) % PAST];
            const int turned = abs(old[1]) > abs(old[0]), longer = old[turned], other = old[!turned];
            const int32_t first = x[0];
            int32_t second = x[1];
            if (longer) second = plus(second, (int32_t)((uint32_t)first * (uint32_t)other) / longer);
            x[turned] = plus(first, longer); x[!turned] = plus(second, other);
          }
          const int32_t dx = x[0], dy = x[1];
          past[moves % PAST][0] = (int16_t)dx; past[moves++ % PAST][1] = (int16_t)dy;
          if (u->move >> 3 != NONE) {
            int32_t *e = &d[u->move >> 3];
            uint32_t shift;
            const uint32_t length = get_length(dx, dy, &shift);
            const int32_t guess = (int32_t)(((length * factor >> shift) + 2048) >> 12);
            if (fields) *e = plus(*e, guess);
            const int32_t now = *e, off = minus(now, guess);
            if (off < -8 || off > 7) {
              if (!now) factor = 0;
              if (now > 0 && shift < 10) factor = ((uint32_t)now << 12 << shift) / length;
              base = factor; drive_then = drive;
            }
          }
        }
        int from = 0;
        for (int k = 0; k <= u->numbers; k++) {        // the text up to each number, or to the end
          const int len = u->end[k] - from;
          memcpy(o, u->text + from, 8);
          if (len > 8) memcpy(o + 8, u->text + from + 8, (size_t)len - 8);
          o += len; from += len;
          if (k == u->numbers) break;
          int64_t *last = u->at[k];
          if (d[k] > INT32_MAX - 9999) return BAD;     // the encoder keeps to BIGGEST
          const int64_t v = *last + (*last < 0 ? -(int64_t)d[k] : d[k]);
          if (v > MOST || v < -MOST) return BAD;
          o = print_number(v, u->format[k], o);
          *last = u->format[k] & 0x40 ? 0 : v;
        }
        if (o - block >= BLOCK) FLUSH();
      }
      continue;
    }
    i = (bit + 7) >> 3;
    if (record == NOTHING) { bit = bit / 8 * 8; continue; }
    if (record == TEXT) {
      NEXT(c);
      if (c > n - i || c > RECORD - 4) return BAD;
      memcpy(o, in + i, c);
      i += c; o += c;
      if (o - block >= BLOCK) FLUSH();
    }
    else if (record == NEW_FORMAT) {
      uint8_t s;
      NEXT(s); NEXT(c);
      if (s == 0xE0) {
        if (xye[2] < 0) return BAD;
        c &= 0x7F;
        xye[2] = xye[2] % TOP_UNIT + (c > 99 ? c - 100 : c) * TOP_UNIT;
      }
      else {
        Slot *u = &t[s & 31];
        if (!u->used || s >> 5 >= u->numbers || !format_ok(c)) return BAD;
        u->format[s >> 5] = (uint8_t)((u->format[s >> 5] & 0x80) | (c & 0x7F));
      }
    }
    else if (record == NEW_TEMPLATE) {
      Slot u;
      uint8_t s, place, letter = 0, constants = 0, which[LAYOUTS][NUMBERS];
      int own = 0;
      memset(&u, 0, sizeof(u));
      NEXT(s); NEXT(place); NEXT(u.follower);
      u.layouts = s >> 5; s &= 31;
      const int is_move = u.follower >> 5 & 1;
      const size_t start = i;
      do {
        if (i - start == TEXT_SIZE) return BAD;
        NEXT(c);
        if (c == HOLE) {
          if (u.numbers == NUMBERS) return BAD;
          u.at[u.numbers] = &xye[letter == 'X' ? 0 : letter == 'Y' ? 1 : 2];
          u.end[u.numbers++] = u.len;
        }
        else u.text[u.len++] = c;
        letter = c;
      } while (c != '\n');
      u.end[u.numbers] = u.len;
      if (u.len + 12 * u.numbers > LONGEST) return BAD;
      u.move = NO_MOVE;
      for (int k = 0; k < u.numbers; k++) { NEXT(c); if (!format_ok(c)) return BAD; u.format[k] = c; if (c & 0x80) { own++; u.at[k] = &t[s].last[k]; } }
      if (u.follower & 0x40) { NEXT(constants); if (constants > 13) return BAD; }
      if (u.numbers) {
        if (is_move && u.numbers > 1 && constants) return BAD;
        if (is_move && u.numbers == 1) {
          u.move = DRIVER; drive = step = slope = 0;
          for (int k = 0; k < 32; k += 8) { NEXT(c); slope |= (uint32_t)c << k; }
        }
        else if (is_move) { NEXT(u.move); if ((u.move & 7) + 1 >= u.numbers || (u.move >> 3 >= u.numbers && u.move >> 3 != NONE)) return BAD; }
        for (int h = 0; h < u.layouts; h++) {
          uint32_t word = 0;
          for (int k = 0; k < layout_size(u.numbers); k++) { NEXT(c); word |= (uint32_t)c << 8 * k; }
          u.pred[h] = word & 3;
          for (int k = 0; k < u.numbers; k++) {
            const int w = word >> (2 + 5 * k) & 31;
            if (w < 14 && (!w || w > constants)) return BAD;
            which[h][k] = (uint8_t)(w < 14 ? w : 0);
            u.w[h][k] = (uint8_t)(w > 14 ? 32 - w : 0);
          }
        }
        for (int x = 1; x <= constants; x++) {
          uint32_t v = 0;
          for (int j = 0; j < 32; j += 8) { NEXT(c); v |= (uint32_t)c << j; }
          for (int h = 0; h < u.layouts; h++) for (int k = 0; k < u.numbers; k++)
            if (which[h][k] == x) { u.constant[h][k] = (int32_t)v >> 1; u.restart[h] |= (uint8_t)((v & 1) << k); }
        }
        if (i - start + 5 > RECORD) return BAD;
      }
      u.from = place | (u.follower & 0x80) << 1;
      u.to = u.from + 1 + constants + u.layouts + u.numbers + (u.len + 3) / 4 + 4 * own;
      if (u.to > PLACES) return BAD;
      for (int k = 0; k < SLOTS; k++) if (t[k].from < u.to && t[k].to > u.from) t[k].used = 0;
      u.used = 1; u.follower &= 31;
      t[s] = u;
    }
    else if (record >= BACK && record < BACK + 8) { NEXT(c); back = (int)((record - BACK) << 8 | c) + 1; }
    else return BAD;
    bit = i * 8;
  }
  FLUSH();
#undef NEXT
#undef FLUSH
  return done;
}

size_t gcode_delta_decode(const uint8_t *in, size_t n, uint8_t *out, size_t cap) { return decode(in, n, out, NULL, cap); }
int gcode_delta_check(const uint8_t *in, size_t n, const uint8_t *text, size_t size) { return decode(in, n, NULL, text, size) == size; }
