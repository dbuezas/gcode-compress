#include "gcode_delta.h"

#include <setjmp.h>
#include <stdlib.h>
#include <string.h>
#ifdef _MSC_VER
  #include <intrin.h>
#endif

#define MOST_CONSTS 12
enum { OWN = 3 };
enum { TRIM = 0x10, NO_ZERO = 0x20, SHARED = 0x40, FRESH = 0x80 };                          // format bits, here; format_byte() is what is sent
#define FORMAT 0xE8        // the first byte
#define SLOTS 31           // 1 to 30 in the data
#define NUMBERS 5          // the most numbers in a template
#define BEHIND 15          // the most bytes of text behind a number
#define TEXT_SIZE 56       // the longest template, with its '\n'
#define RECORD 64          // the longest record, without TEXT
#define LONGEST 200         // the most bytes of a line that Marlin has room for
#define DIGITS 10          // the most digits in a number
#define LOOK_AHEAD 160     // more than TEXT_SIZE + NUMBERS numbers
#define PIECE 48           // bytes: a longer line may be cut
#define HOLE 0x01          // a number's place in a template
#define LISTS 2            // of constants: each template uses one of them
#define WORDS 476
#define FIRST (20 + LISTS * 12)           // the first word of the memory for templates
#define PLACES (WORDS - FIRST)         // Marlin's memory for templates, in 4 bytes
#define RECENT 16          // A trimmed format keeps the most decimals of this many lines
#define SELECT 3           // bits: which layout
#define LAYOUTS 7            // and one more that takes every line, in bytes
#define SETS 4             // the most sets of layouts for the most frequent move, each in a slot of its own
#define ENTRY_COST 40      // bits: an entry in the definition of a template, about
#define CELLS 30           // the most widths of a template: they take room from the others
#define WIDEST 17          // the most bits in a field
#define NONE 7             // no number
#define NO_MOVE 0xFF
#define PAST 1872          // the moves that Marlin keeps
#define WORDS_LOW_RAM 352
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

static inline int lowest_bit(uint32_t v) {                      // v > 0
#ifdef _MSC_VER
  unsigned long k; _BitScanForward(&k, v); return (int)k;
#else
  return __builtin_ctz(v);
#endif
}

static inline int first_byte(uint64_t v) {                      // the lowest byte with its high bit; the others are 0 or 0x80 too; v > 0
#ifdef _MSC_VER
  return (uint32_t)v ? lowest_bit((uint32_t)v) >> 3 : 4 + (lowest_bit((uint32_t)(v >> 32)) >> 3);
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
typedef struct { jmp_buf none_left; Block blocks; size_t window; int words; } Heap;   // words: of Marlin's memory; window: how many moves back it may look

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
enum { NEGATIVE = 1, WHOLE_0 = 2, NO_WHOLE = 4, LAST_0 = 8, KEPT = 4 };     // "-", "0.5", ".5", "1.50"; flags >> KEPT: as Text.kept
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
  uint8_t kept;                                                 // not 0: E is too big for 32 bits, and a number has only so many of its digits
                                                                // before the '.'. Those in front are text, 0x80 here: they are not the same in each line
  uint8_t piece[NUMBERS + 1];                                   // how long the text is before, between and behind the numbers
} Text;
typedef struct { Line *line; size_t lines; Number *number; size_t numbers, cap; Text *text; int32_t texts; Heap *heap; } File;

static int plain_text(const uint8_t *s, size_t n) { uint8_t c = 0; for (size_t k = 0; k < n; k++) c |= (s[k] & 0x80) | (s[k] == HOLE); return !c; }
static int good_text(const Text *t) { int behind = -1; for (int k = 0; k < t->len; k++) { if (t->text[k] & 0x80 && !t->kept) return 0; if (t->text[k] == HOLE) behind = 0; else if (behind >= 0 && ++behind > BEHIND) return 0; } return 1; }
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
static size_t read_line(const uint8_t *s, size_t n, Text *t, Number *number, int fixed, size_t stop) {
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
    if (t->numbers == NUMBERS) return read_line(s, n, t, number, fixed + 1, stop);
    const size_t size = read_number(s + i, &number[t->numbers]);
    if (!size || (left && t->len + size > TEXT_SIZE)) goto as_text;
    if (left) { memcpy(t->text + t->len, s + i, size); t->len += (uint8_t)size; i += size; left--; continue; }
    t->letter[t->numbers++] = t->len ? t->text[t->len - 1] : 0;
    t->text[t->len++] = HOLE;
    i += size;
  } while (!i || (s[i - 1] != '\n' && i < stop));
  if (t->len + 11 * t->numbers > LONGEST) return read_line(s, n, t, number, fixed + 1, stop);
  if (t->numbers) { if (!good_text(t)) { t->numbers = 0; return 0; } return i; }
as_text:
  t->numbers = 0;
  const uint8_t *nl = memchr(s, '\n', n < TEXT_SIZE ? n : TEXT_SIZE);
  i = nl ? (size_t)(nl - s) + 1 : TEXT_SIZE + 1;
  if (i > stop) i = stop;
  if (i > TEXT_SIZE || !plain_text(s, i)) return 0;
  memcpy(t->text, s, t->len = (uint8_t)i);
  return i;
}

// The start of a line that is too long for a template, up to a space. 0: there is no way
static size_t read_start(const uint8_t *s, size_t len, Text *t, Number *number) {
  for (size_t k = len < PIECE ? len : PIECE; k > 6; k--) if (s[k - 1] == ' ') { const size_t n = read_line(s, len, t, number, 0, k); if (n) return n; }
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
static int find_e(const Text *t) { int j = 0; while (j < t->numbers && t->reg[j] != 2) j++; return j < t->numbers ? j : NUMBERS; }      // the E of all moves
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
  else { if (j && t->text[j - 1] != t->letter[k] && !t->kept) t->reg[k] = OWN; k++; }                     // "E0.5" with the 0 in the text: not the E of all moves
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
  t->len = (uint8_t)len; if (!good_text(t)) return;
  if (len + 11 * numbers > LONGEST) return;                    // the 0 may be one byte too many
  t->len = (uint8_t)len; t->numbers = (uint8_t)numbers;
  memcpy(n, keep, numbers * sizeof(*n));
  l->text = find_text(f, x);
}

// A big absolute E: its first digits go into the text, where Marlin's memory gets new ones every 1000 mm. kept: how many stay, with the decimals at most 8
static void cut_e(File *f, Texts *x, Line *l, int j, int kept) {
  more_room(f, x);
  const Text *o = &f->text[l->text];
  Text *t = &f->text[f->texts];
  Number *n = &f->number[l->first + j];
  int cut = -kept, at = 0;
  for (int64_t v = value(n) / power[n->decimals]; v; v /= 10) cut++;
  if (cut < 1 || o->kept || o->len + cut > TEXT_SIZE || o->len + cut + 11 * o->numbers > LONGEST) return;
  for (int h = 0; h < j || o->text[at] != HOLE; at++) h += o->text[at] == HOLE;
  memcpy(t->text, o->text, at); memset(t->text + at, 0x80, cut); memcpy(t->text + at + cut, o->text + at, o->len - at);
  memcpy(t->letter, o->letter, NUMBERS);
  t->len = (uint8_t)(o->len + cut); t->numbers = o->numbers; t->kept = (uint8_t)kept;
  const int32_t texts = f->texts;
  if (good_text(t)) { l->text = find_text(f, x); n->flags |= (uint8_t)(kept << KEPT); }
  if (f->texts == texts) t->kept = 0;                          // it stays the next free one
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
  f->line = get(f->heap, ++cap, sizeof(Line));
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
  size_t line_end = 0;                                                 // where it was found last
  for (size_t i = 0; i < n;) {
    const uint8_t *s = i < from ? in + i : end + (i - from);
    if (f->numbers + NUMBERS > f->cap) { f->number = bigger(f->heap, f->number, f->cap, 2 * f->cap, sizeof(Number)); f->cap *= 2; }
    more_room(f, &x);
    if (f->lines + 1 >= cap) { f->line = bigger(f->heap, f->line, cap, cap + cap / 2 + 64, sizeof(Line)); cap += cap / 2 + 64; }
    Line *l = &f->line[f->lines];
    Text *t = &f->text[f->texts];                                      // the next free one
    l->text = -1; l->next = NEVER; l->first = (uint32_t)f->numbers;
    int32_t *guess = last >= 0 ? f->text[last].follower : NULL;
    size_t len = 0;
    for (int k = 0; k < 2 && guess && !len; k++) if (guess[k] >= 0 && (len = read_like(&f->text[guess[k]], s, f->number + f->numbers))) l->text = guess[k];
    if (!len && i < whole && (len = read_line(s, n - i, t, f->number + f->numbers, 0, SIZE_MAX))) l->text = find_text(f, &x);
    if (!len) {
      if (line_end <= i) { const uint8_t *nl = memchr(in + i, '\n', n - i); line_end = nl ? (size_t)(nl - in) + 1 : n; }
      len = line_end - i;
      size_t k; if (len > PIECE / 2 && i + len < from && (k = read_start(s, len, t, f->number + f->numbers))) { l->text = find_text(f, &x); len = k; }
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
  // a big absolute E. Its decimals: as many as 1 of 8 such numbers has
  size_t with[10] = {0}, all = 0, more = 0; int decimals = 9;
  for (int cut = 0; cut < 2; cut++) {
    for (size_t i = 0; i < f->lines; i++) {
      Line *l = &f->line[i];
      const int j = l->text < 0 ? NUMBERS : find_e(&f->text[l->text]);
      if (j == NUMBERS) continue;
      const Number *e = &f->number[l->first + j];
      if (value(e) < 1000 * power[e->decimals < 7 ? e->decimals : 6]) continue;
      if (!cut) { with[e->decimals]++; all++; }
      else if (e->decimals <= decimals && value(e) > BIGGEST / 2 / power[decimals - e->decimals]) cut_e(f, &x, l, j, decimals < 5 ? 3 : 8 - decimals);
    }
    if (!all) break;
    while (decimals && (more += with[decimals]) * 8 < all) decimals--;
    if (decimals > 7) decimals = 7;
  }
  release(x.at);
  link_lines(f);
  return relative;
}

// ---- formats

// Does Marlin print n in this format as it was written?
static inline int fits(const Number *n, uint8_t format, int64_t *v) {
  const int decimals = format & 0x0F;
  if (n->decimals > decimals || decimals > 7) return 0;
  if (format & TRIM ? n->flags & LAST_0 : n->decimals != decimals) return 0;
  if (n->flags & NO_WHOLE ? !(format & NO_ZERO) : n->flags & WHOLE_0 && n->decimals && format & NO_ZERO) return 0;
  if (!(format & TRIM) && !decimals && format & NO_ZERO) return 0;
  const int more = decimals - n->decimals;
  const int kept = n->flags >> KEPT;
  if (kept && kept + decimals > 8) return 0;
  const int64_t x = kept ? value(n) % power[kept + n->decimals] : value(n), most = power[DIGITS - 1 - more] * 10 - 1;      // MOST without its last digits
  if (x > most || x < -most || llabs(x * power[more]) > INT32_MAX) return 0;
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

// What Marlin's memory needs for a template, in 4 bytes. Each piece of text is some whole words
static int text_words(const Text *t) { int words = 0, n = 0; for (int k = 0; k <= t->len; k++) if (k == t->len || t->text[k] == HOLE) { words += (n + 3) / 4; n = 0; } else n++; return words; }
#define SET_WORDS 18
#define MORE1 2
#define MORE3 3
// in 4 bytes: the room for the entries of a template
static int entry_words(const Text *t, int layouts) { return !t->numbers ? 1 : layouts + (t->numbers < 2 ? MORE1 : MORE3); }
static int room(const Text *t, int layouts, const uint8_t *format) {
  if (!t->numbers) return 2 + (t->len + 3) / 4;
  int own = 0;
  for (int j = 0; j < t->numbers; j++) own += !(format[j] & SHARED);
  return 1 + layouts + t->numbers + text_words(t) + own;
}

// What a template is worth: the cost to define it again, by how soon that is
#define KEEP INT32_MAX      // Template.cost: it always stays
static double worth(const Template *t, int32_t now) { return t->cost == KEEP ? 1e20 : t->text < 0 || t->next == NEVER ? 0 : (double)t->cost / (t->next - now + 1); }

// A place and a slot for a new template: free ones, or those that are worth the least. Returns the slot, or -1 when the
// others are worth more than what the new one saves in its next line
static int make_room(Template *t, int need, int32_t now, int32_t next, int saves, int places, int *place) {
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
    if ((i && by->text < 0) || from < 0 || from + need > places) continue;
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
  if (!x->numbers) return 19 + x->len;
  return 15 + x->len + 3 * x->numbers + 4 * entry_words(x, y->n);
}

static inline Event *add_event(Plan *p, int kind, int slot, int32_t line, int32_t text) {
  if (p->n == p->cap) { p->e = bigger(p->heap, p->e, p->n, p->cap * 2 + 4096, sizeof(Event)); p->cap = p->cap * 2 + 4096; }
  Event *e = &p->e[p->n++];
  e->kind = (uint8_t)kind; e->slot = (uint8_t)slot; e->k = 0; e->line = line; e->at = 0; e->text = text;
  return e;
}

static int may_drive(const Text *x) { return x->numbers == 1 && (x->letter[0] == ':' || (x->letter[0] == ' ' && memchr(x->text, ':', x->len))) && x->text[0] == ';' && x->len <= 32; }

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
    d[j] = (int32_t)(now[j] - (format & FRESH ? 0 : old));
    if (x->move == NO_MOVE) v[j] = now[j] < 1 << 30 && now[j] > -(1 << 30) ? (int32_t)now[j] : INT32_MIN;
  }
  for (int j = 0; j < x->numbers; j++) { if (!(t->format[j] & FRESH)) r[j]->v = now[j]; saw(r[j], n[j].decimals); }
  return 1;
}

// Which lines go in which slot, and the differences. relative: for each line, whether E starts at 0
static void make_plan(Plan *p, const File *f, const Layouts *lay, const uint8_t *relative) {
  const int places = f->heap->words - FIRST;
  Template t[SLOTS];
  Register reg[4];
  int8_t *slot_of = get(f->heap, f->texts + 1, 1);
  memset(slot_of, -1, f->texts + 1);
  memset(t, 0, sizeof(t));
  memset(reg, 0, sizeof(reg));
  for (int j = 0; j < SLOTS; j++) t[j].text = t[j].since = -1;
  p->n = p->nd = 0;
  const int first = SLOTS - p->sets, size = p->sets ? 1 + SET_WORDS + f->text[p->varied].numbers + text_words(&f->text[p->varied]) : 0;
  for (int j = first; j < SLOTS; j++) { t[j].text = f->texts; t[j].from = places - (SLOTS - j) * size; t[j].to = t[j].from + size; t[j].cost = KEEP; }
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
        else slot = make_room(t, room(x, y ? entry_words(x, y->n) : 0, format), k, l->next, l->len - l->skip, places, &place);
        if (slot >= 0) {
          Template *u = &t[slot];
          for (int j = 0; j < SLOTS; j++) if (t[j].text < 0 || j == slot) judge(&t[j], f, k);
          u->since = k; u->cost = define_bytes(x, y); u->gain = -u->cost; if (sets) u->cost = KEEP;
          u->text = l->text; slot_of[l->text] = (int8_t)slot;
          memset(u->own, 0, sizeof(u->own));
          for (int j = 0; j < x->numbers; j++) if (x->reg[j] == OWN && !(format[j] & FRESH)) u->own[j].v = v[j];     // its definition has it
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
        r[j] = x->move == DRIVER ? &reg[3] : x->reg[j] != OWN ? &reg[x->reg[j]] : &t[slot].own[j];
        d = v[j] - (format[j] & FRESH ? 0 : r[j]->v);
        p->d[p->nd + j] = (int32_t)d;
        if (x->move == NO_MOVE) p->v[p->nd + j] = v[j] < 1 << 30 && v[j] > -(1 << 30) ? (int32_t)v[j] : INT32_MIN;
      }
      if (slot >= 0) {
        for (int j = 0; j < x->numbers; j++) {
          if (format[j] != t[slot].format[j]) { Event *e = add_event(p, E_FORMAT, slot, k, l->text); e->k = (uint8_t)j; e->format[0] = t[slot].format[j] = format[j]; }
          if (!(format[j] & FRESH)) r[j]->v = v[j];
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
  if (a && r >= -(1 << 24) && r < 1 << 24) *second = minus(*second, (int32_t)((uint32_t)r * (uint32_t)b) / a);      // or it is too wide for a layout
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
  if (move == DRIVER) { k->x[1] = plus(d[0], m->step); k->x[2] = minus(d[0], m->step); k->y[1] = k->y[2] = 0; return; }
  const int16_t *old = m->past[(m->past_at + PAST - m->back) % PAST];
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
static void defined(Move *m, uint8_t move, int32_t slope) { if (move == DRIVER) m->slope = slope; }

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
#define PRICE 300          // a place in Marlin's memory is worth a bit for so many lines of the sample: for lines that are no moves, they took most of it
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

// The constant for number j of a candidate: its place in y->c, or -1: the difference 0. full: there is no place left
static int const_of(Layouts *y, const Frequent *q, const Candidate *c, int j, int *full) {
  const int k = c->k >> 8 * j & 0xFF, abs = k > 15;
  const int32_t v = q->v[j][abs][(abs ? k >> 4 : k) - 1];
  if (!abs && !v) return -1;
  for (int i = 0; i < y->nc; i++) if (y->c[i] == v && (y->abs >> i & 1) == abs) return i;
  if (y->nc == MOST_CONSTS) { *full = 1; return 0; }
  y->c[y->nc] = v; y->abs |= (uint16_t)(abs << y->nc);
  return y->nc++;
}

// The best layouts for the lines u, sorted by count, and how many are allowed.
// top: how many different lines count; with less than TOP no other widths are tried. price: the bits that a place in Marlin's
// memory is worth, for a layout or a constant
static void fit(Heap *heap, Widths *u, size_t m, int numbers, int move, int allowed, size_t top, int64_t price, const Frequent *fr, Layouts *best) {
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
  int have = 0;
  for (size_t c = 0; c < p.n; c++) most_gain[c] = gain_of(&l, &p.c[c]);
  for (; have < allowed; have++) {   // always the one that saves the most, with those before
    int64_t most = 0; size_t pick = 0;
    // gains only get smaller: look at one again only if what it saved before is more than the best one now
    for (size_t c = 0; c < p.n; c++) {
      if ((int64_t)most_gain[c] <= most) continue;
      if (have) most_gain[c] = gain_of(&l, &p.c[c]);
      if ((int64_t)most_gain[c] <= most) continue;
      Layouts y = *best; int full = 0;
      if (p.c[c].mask) for (int j = 0; j < numbers; j++) if (p.c[c].mask >> 8 * j & 0xFF) const_of(&y, fr, &p.c[c], j, &full);
      const int64_t g = (int64_t)most_gain[c] - ENTRY_COST - price;
      if (!full && g > most) { most = g; pick = c; }
    }
    if (!most) break;
    const Candidate *c = &p.c[pick];
    int none = 0;
    for (int j = 0; j < numbers; j++) if (c->mask >> 8 * j & 0xFF) const_of(best, fr, c, j, &none);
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
  uint64_t now = 32 * (uint64_t)have + 32;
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
  for (int j = 0; j < numbers; j++) { w->w[0] |= (uint64_t)width_of(d[j]) << 8 * j; w->bytes += (uint32_t)value_size(has_e(move) && j == move >> 3 ? minus(d[j], k->e) : d[j]); }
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
// The constants: differences that come often. A few lists, and each template uses one of them: those that save the most bits
typedef struct { int32_t c[LISTS][MOST_CONSTS]; uint8_t n[LISTS], *of; } Constants;         // of: for each text
typedef struct { int32_t v, text; double bits; } Worth;
// A value, not a difference: bit 31 is not as bit 30
static int32_t const_code(int32_t v, int value) { return value ? (int32_t)((uint32_t)v | 1u << 31) : v; }
static int32_t abs_of(int32_t v) { return v < 0 ? -v : v; }
static int const_at(const Constants *p, int32_t text, int32_t v) { const int a = p->of[text]; for (int i = 0; i < p->n[a]; i++) if (p->c[a][i] == v) return i; return -1; }
static int by_worth(const void *a, const void *b) { const Worth *x = a, *y = b; return x->bits != y->bits ? (x->bits > y->bits ? -1 : 1) : x->text != y->text ? x->text - y->text : (x->v > y->v) - (x->v < y->v); }
// w: together for each text. The text that could save the most chooses first
static void choose_pool(Heap *heap, Worth *w, size_t n, int texts, Constants *p) {
  Worth *t = get(heap, (size_t)texts + 1, sizeof(*t)); size_t *from = get(heap, (size_t)texts + 2, sizeof(*from));
  for (int i = 0; i < texts; i++) t[i].text = i;
  for (size_t i = 0; i < n; i++) { t[w[i].text].bits += w[i].bits; from[w[i].text + 1]++; }
  for (int i = 0; i < texts; i++) from[i + 1] += from[i];
  qsort(t, (size_t)texts, sizeof(*t), by_worth);
  for (int i = 0; i < texts && t[i].bits > 0; i++) {
    const int32_t x = t[i].text; Worth *mine = w + from[x]; const size_t m = from[x + 1] - from[x];
    qsort(mine, m, sizeof(*mine), by_worth);
    double best = -1; int at = 0;
    for (int a = 0; a < LISTS; a++) {
      int room = MOST_CONSTS - p->n[a]; double sum = 0;
      for (size_t k = 0; k < m; k++) { int known = 0; for (int j = 0; j < p->n[a]; j++) known |= p->c[a][j] == mine[k].v; if (known) sum += mine[k].bits * 1.01; else if (room) { room--; sum += mine[k].bits; } }
      if (sum > best) { best = sum; at = a; }
    }
    p->of[x] = (uint8_t)at;
    for (size_t k = 0; k < m; k++) if (const_at(p, x, mine[k].v) < 0 && p->n[at] < MOST_CONSTS && mine[k].bits > 64) p->c[at][p->n[at]++] = mine[k].v;
  }
  release(from); release(t);
}
static Frequent *find_frequent(const Plan *p, const File *f, Constants *pool) {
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
  int32_t *v = get(f->heap, SAMPLE, sizeof(*v)); Worth *all = get(f->heap, (size_t)f->texts * NUMBERS * 2 * FREQUENT + 1, sizeof(*all)); size_t many = 0;
  for (int32_t i = 0; i < f->texts; i++) for (int j = 0; j < f->text[i].numbers; j++) for (int abs = 0; abs < 2; abs++) {
    if (abs && f->text[i].reg[j] != OWN) continue;
    uint32_t n = 0, c[FREQUENT] = {0};
    for (uint32_t k = first[i]; k < first[i + 1]; k++) if (at[k]) v[n++] = (abs ? p->v : p->d)[at[k] - 1 + j];
    qsort(v, n, sizeof(*v), by_value);
    for (uint32_t a = 0, b; a < n; a = b) {
      for (b = a + 1; b < n && v[b] == v[a];) b++;
      if (b - a < 2 || (b - a) * 200 < n || v[a] >= 1 << 29 || v[a] <= -(1 << 29) || (abs && v[a] < 0)) continue;
      int k = FREQUENT;
      while (k && c[k - 1] < b - a) k--;
      if (k == FREQUENT) continue;
      for (int q = FREQUENT - 1; q > k; q--) { c[q] = c[q - 1]; fr[i].v[j][abs][q] = fr[i].v[j][abs][q - 1]; }
      c[k] = b - a; fr[i].v[j][abs][k] = v[a];
      if (fr[i].n[j][abs] < FREQUENT) fr[i].n[j][abs]++;
    }
    const double lines = n ? (double)f->text[i].count / n : 0;
    for (int k = 0; k < fr[i].n[j][abs]; k++) if (abs || fr[i].v[j][abs][k]) all[many++] = (Worth){ const_code(fr[i].v[j][abs][k], abs), i, lines * c[k] * bits_of((uint32_t)abs_of(fr[i].v[j][abs][k]) | 1) };
  }
  choose_pool(f->heap, all, many, f->texts, pool); release(all);
  for (int32_t i = 0; i < f->texts; i++) for (int j = 0; j < f->text[i].numbers; j++) {
    for (int abs = 0; abs < 2; abs++) {
      int k = 0; for (int h = 0; h < fr[i].n[j][abs]; h++) if ((!abs && !fr[i].v[j][0][h]) || const_at(pool, i, const_code(fr[i].v[j][abs][h], abs)) >= 0) fr[i].v[j][abs][k++] = fr[i].v[j][abs][h];
      fr[i].n[j][abs] = (uint8_t)k;
    }
  }
  release(v); release(at); release(seen); release(first);
  return fr;
}

// The best layouts for text i, with the lines in t
static void fit_text(const File *f, Table *t, const Frequent *fr, int32_t i, Layouts *lay) {
  const Text *x = &f->text[i];
  const int most = lay->n;
  uint32_t lines = 0;
  for (uint32_t k = 0; k < t->n; k++) lines += t->u[k].count;
  *lay = (Layouts){0};
  if (!most || lines < 4) return;
  qsort(t->u, t->n, sizeof(*t->u), by_count);
  fit(f->heap, t->u, t->n, x->numbers, x->move, most, TOP, x->move == NO_MOVE ? (int64_t)f->lines / PRICE : 0, fr, lay);
}

// The layouts of all lines that are no moves. lay[i].n: how many text i may have
static void fit_others(const Plan *p, const File *f, Layouts *lay, Constants *pool) {
  Table *t = get(f->heap, f->texts + 1, sizeof(*t));
  const Frequent *fr = find_frequent(p, f, pool);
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

#define RUN 8              // bits: what another template than the follower costs
#define BACK_BITS 16       // a BACK record: 2 bytes, and half a byte before it; and it cuts the run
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
#define ROOM 16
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
typedef struct { uint64_t fits[NUMBERS][32], older; uint8_t bits[SETS][ROOM + 1], bytes[SETS]; } Fits;     // ROOM layouts for a set, the cheapest one first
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
static void add_layout(Fits *a, int set, int h, uint64_t w, int older, int bits) {
  const uint64_t bit = 1ull << (ROOM * set + h);
  for (int j = 0; j < NUMBERS; j++) for (uint64_t k = 0; k <= (w >> 8 * j & 0xFF); k++) a->fits[j][k] |= bit;
  if (older) a->older |= bit;
  a->bits[set][h] = (uint8_t)bits;
}
static void no_layouts(Fits *a) { memset(a, 0, sizeof(*a)); memset(a->bits, NO_ROOM, sizeof(a->bits)); memset(a->bytes, SELECT, sizeof(a->bytes)); }
static void add_layouts(Fits *a, int set, const Layouts *y) { for (int h = 0; h < y->n; h++) add_layout(a, set, h, y->fast[h], y->pred[h], y->bits[h]); }

// What a move costs in each set. any: the layouts that take it without an older move; near: that take it if there is room for the rest of X and Y.
// plain: as bytes. Before there are layouts (a = NULL) X and Y take as many bits as they need, and one more if they are not 0: a layout is
// seldom exactly as wide
typedef struct { const Fits *a; uint64_t near, any; int plain, fixed, X; } Price;
typedef struct { uint8_t x, y; } Rest;                       // the widths of what is left of X and Y
static inline int field(int w) { return w + (w > 0); }
static inline int smaller(int a, int b) { return a < b ? a : b; }
static inline Price price_of(const Search *q, const Fits *a, const Way *o, const Text *t) {
  const int X = t->move & 7;
#define WIDTH(j) ((int)(o->w >> 8 * (j) & 31))
  Price c = { .a = a, .X = X, .plain = o->bytes * 8 + (a ? 0 : SELECT) };
  if (!q->fits) {
    c.fixed = SELECT; for (int j = 0; j < t->numbers; j++) if (j != X && j != X + 1) c.fixed += WIDTH(j);
    c.plain = c.fixed + field(WIDTH(X)) + field(WIDTH(X + 1));
  }
  else if (a) {
    uint64_t fits = UINT64_MAX;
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
  const uint64_t m = c->any | (c->near & c->a->fits[c->X][r.x] & c->a->fits[c->X + 1][r.y]);
  for (int k = 0; k < SETS; k++) { const int s = own ? 0 : k; cost[k] += smaller(c->a->bits[s][lowest_bit((uint32_t)(m >> ROOM * s & 0xFFFF) | 1u << ROOM)], c->plain + c->a->bytes[s]); }
}

// by 2 mm (with 3 decimals), and one of 8 directions
static uint32_t start_hash(uint32_t x, uint32_t y, int32_t dx, int32_t dy) {
  const int32_t ax = dx == INT32_MIN ? INT32_MAX : abs(dx), ay = dy == INT32_MIN ? INT32_MAX : abs(dy);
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
      if (back - 1 >= f->heap->window || back > n || width_of(minus(longer, q->old[n + PAST - back][turned])) >= most) continue;     // without a division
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
    for (int k = 0; k < SETS; k++) change[k] += (fixed ? FAR : BACK_BITS) + enter[k] + leave[k];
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
    const int32_t far = BACK_BITS;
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
  Fits *fits = q->fits[q->p->varied]; no_layouts(fits);
  for (int k = 0; k < q->s.n; k++) {
    q->s.y[k] = (Layouts){0};
    if (t[k].n) { qsort(t[k].u, t[k].n, sizeof(*t[k].u), by_count); fit(q->f->heap, t[k].u, t[k].n, x->numbers, x->move, LAYOUTS, top, 0, &none, &q->s.y[k]); }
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

// ---- entries: what a line can be. Every slot has a table of them, with a prefix code: which widths (or as bytes), and the slot of the next line.
// Or no line: go to another slot, or anything else (an older move, a record)

enum { FIELDS, BYTES, GO, OTHER };
enum { GROUPS = 4, MOST_ENTRIES = 31, NOWHERE = SLOTS, ONE = 16 };    // ONE: a bit, in the costs here
typedef struct { uint64_t w; uint32_t use; uint8_t kind, next, pred, bits, layout, len; uint16_t code; } Entry;      // layout: for lines that are no moves, + 1
typedef struct { Entry e[MOST_ENTRIES + 1]; int n, numbers; uint32_t lines; uint16_t shape; } Book;
typedef struct { uint32_t go[SLOTS + 1][SLOTS + 1]; } Goes;          // what it costs to get from a slot to another one

static int entry_size(int numbers) { return (5 * numbers + 14) / 8; }
static int log_cost(double p) { int k = 0; while (p < 1) { p *= 2; k++; } return (k * ONE) - (int)((p - 1) * ONE); }     // about: -log2(p)

// a group of entries after another: of 2^e entries each, its code is a 1 for each group before, a 0 (not in the last one), and e bits
static int by_use(const void *a, const void *b) { const Entry *x = a, *y = b; return x->use != y->use ? (x->use > y->use ? -1 : 1) : memcmp(x, y, sizeof(*x)); }
static void give_codes(Book *b, int most) {
  qsort(b->e, (size_t)b->n, sizeof(Entry), by_use);
  uint64_t sum[MOST_ENTRIES + 2] = {0}, least = UINT64_MAX; int best[GROUPS] = {0}, groups = 0;
  for (int i = 0; i < b->n; i++) sum[i + 1] = sum[i] + b->e[i].use * 64ull + 1;
  for (int c = 0; c < 625; c++) {
    const int e[GROUPS] = { c % 5, c / 5 % 5, c / 25 % 5, c / 125 }; int at = 0; uint64_t cost = 0;
    for (int g = 0; g < GROUPS; g++) {
      const int to = at + (1 << e[g]), last = to >= b->n;
      if (to > most || (g == GROUPS - 1 && !last)) break;
      cost += (sum[last ? b->n : to] - sum[at]) * (unsigned)(g + !last + e[g]);
      if (cost >= least) break;
      if (last) { if (g || e[0]) { least = cost; memcpy(best, e, sizeof(best)); groups = g + 1; } break; }
      at = to;
    }
  }
  Entry other = {0}; for (int i = 0; i < b->n; i++) if (b->e[i].kind == OTHER) other = b->e[i];
  b->shape = 0;
  for (int g = 0, i = 0; g < groups; g++) {
    const int last = g == groups - 1;
    b->shape |= (uint16_t)((best[g] | last << 3) << 4 * g);
    for (int k = 0; k < 1 << best[g]; k++, i++) {
      if (i >= b->n) b->e[i] = other;
      b->e[i].len = (uint8_t)(g + !last + best[g]); b->e[i].code = (uint16_t)(((1 << g) - 1) | k << (g + !last));
    }
    if (last) b->n = i;
  }
}

#define LESS 4
#define LAST_ALL 0
#define LINE_BITS 250      // as text
typedef struct { Widths *u; size_t n; int numbers, move, most; const Layouts *y; uint32_t other, lines; int slot; } Use;    // the lines of a template. Widths.k: next slot, the layout + 1 << 8
#define SOME 1200          // different lines
#define TRIED 300          // entries to begin with
#define ROWS (TRIED + SLOTS + 2)
#define NEVER_TAKEN 40000u
// What each line costs with each entry, without the entry's code; for each line the cheapest, its cost, and that of the next one
typedef struct { uint16_t row[ROWS][SOME], least[SOME], second[SOME], at[SOME], other[SOME]; Entry e[ROWS]; uint64_t loss[ROWS]; Widths some[SOME]; int n; } Work;

static void price_row(const Use *t, const Goes *g, const Entry *e, uint16_t *row) {
  const uint32_t *go = g->go[e->next];
  if (e->kind >= GO) { for (size_t i = 0; i < t->n; i++) row[i] = NEVER_TAKEN; return; }
  const int pred = t->move < DRIVER ? e->pred : 0;
  for (size_t i = 0; i < t->n; i++) {
    const Widths *l = &t->u[i]; const uint32_t to = go[l->k & 0xFF];
    row[i] = (uint16_t)(e->kind == BYTES ? to + l->bytes * 8 * ONE : e->layout == (int)(l->k >> 8) && in_layout(l->w[pred], e->w) ? to + e->bits * ONE : NEVER_TAKEN);
  }
}
static void take_cheapest(Work *y, size_t n, int without) {
  for (size_t i = 0; i < n; i++) { y->least[i] = y->second[i] = LINE_BITS * ONE; y->at[i] = ROWS; }
  for (int h = 0; h < y->n; h++) {
    if (h == without) continue;
    const uint16_t *row = y->row[h], len = y->e[h].len;
    uint16_t *a = y->least, *b = y->second, *at = y->at;
    for (size_t i = 0; i < n; i++) {
      const uint16_t c = (uint16_t)(row[i] + len), was = a[i], less = c < was, next = c < b[i] ? c : b[i];
      b[i] = less ? was : next; a[i] = less ? c : was; at[i] = less ? (uint16_t)h : at[i];
    }
  }
}
static uint64_t count_uses(const Use *t, Work *y) {
  uint64_t sum = 0;
  take_cheapest(y, t->n, -1);
  for (int h = 0; h < y->n; h++) { if (y->e[h].kind < GO) y->e[h].use = 0; y->loss[h] = 0; }
  for (size_t i = 0; i < t->n; i++) {
    const uint64_t count = t->u[i].count; const int h = y->at[i];
    sum += y->least[i] * count;
    if (h < ROWS) { y->e[h].use += (uint32_t)count; y->loss[h] += (uint64_t)(y->second[i] - y->least[i]) * count; }
  }
  return sum;
}
static void guess_lengths(Work *y) { double all = 0; for (int h = 0; h < y->n; h++) all += y->e[h].use + .1; for (int h = 0; h < y->n; h++) y->e[h].len = (uint8_t)smaller(255, log_cost((y->e[h].use + .1) / all)); }
static void move_entry(Work *y, size_t n, int to, int from) { if (to == from) return; y->e[to] = y->e[from]; y->loss[to] = y->loss[from]; memcpy(y->row[to], y->row[from], n * sizeof(uint16_t)); }
static void add_entry(const Use *t, const Goes *g, Work *y, Entry e) {
  for (int h = 0; h < y->n; h++) { const Entry *x = &y->e[h]; if (x->kind == e.kind && x->next == e.next && x->pred == e.pred && x->w == e.w && x->layout == e.layout) { y->e[h].use += e.use; return; } }
  if (y->n == ROWS) return;
  price_row(t, g, &e, y->row[y->n]); y->e[y->n++] = e;
}

// before: the entries of the last time, to begin with; or NULL
static void fit_book(Use *t, const Goes *g, const uint32_t *go_use, Book *b, const Book *before, uint32_t (*goes)[SLOTS + 1], Work *y, int last) {
  Use all = *t;
  if (t->n > SOME) {
    Widths *some = y->some;
    memcpy(some, t->u, SOME / 2 * sizeof(Widths)); size_t m = SOME / 2; const size_t rest = t->n - SOME / 2;
    for (size_t i = 0; i < SOME / 2; i++) {
      const size_t from = SOME / 2 + rest * i / (SOME / 2), to = SOME / 2 + rest * (i + 1) / (SOME / 2); if (from == to) continue;
      Widths w = t->u[from + i * 7919 % (to - from)]; w.count = 0; for (size_t k = from; k < to; k++) w.count += t->u[k].count;
      some[m++] = w;
    }
    t->u = some; t->n = m;
  }
  const size_t n = t->n;
  uint32_t nexts[SLOTS + 1] = {0}; for (size_t i = 0; i < n; i++) nexts[t->u[i].k & 0xFF] += t->u[i].count;
  const int first = best_of(nexts, SLOTS), keep = t->numbers ? 1 : 0;     // the first entries always stay
  y->n = 0;
  add_entry(t, g, y, (Entry){ .kind = OTHER, .use = t->other + 1 });
  if (t->numbers) add_entry(t, g, y, (Entry){ .kind = BYTES, .next = (uint8_t)first, .use = 1 });
  for (int k = 0; k < SLOTS; k++) if (go_use && go_use[k] > 20 && go_use[k] > t->lines / 200) add_entry(t, g, y, (Entry){ .kind = GO, .next = (uint8_t)k, .use = go_use[k] });
  if (before) for (int h = 0; h < before->n; h++) if (before->e[h].kind < GO) { Entry e = before->e[h]; e.use = 1; if (e.layout && t->move >= DRIVER) e.w = ~HIGH; add_entry(t, g, y, e); }
  const int tried = before ? y->n + TRIED / 4 : TRIED;
  for (size_t i = 0; i < n && y->n < tried; i++) for (int p = 0; p < (t->move < DRIVER ? 2 : 1); p++) {
    const Widths *l = &t->u[i]; const int layout = (int)(l->k >> 8); int next = l->k & 0xFF; if (next == NOWHERE) next = first;
    Entry e = { .next = (uint8_t)next, .pred = (uint8_t)p, .use = l->count, .layout = (uint8_t)layout };
    if (t->numbers && t->move >= DRIVER) { if (!layout) e.kind = BYTES; else { e.w = ~HIGH; e.bits = (uint8_t)(t->y->bits[layout - 1] - SELECT); } }
    else { int wide = 0; e.w = l->w[p]; for (int j = 0; j < t->numbers; j++) { const int w = e.w >> 8 * j & 0xFF; wide |= w > WIDEST; e.bits += (uint8_t)w; } if (wide) { if (p) continue; e.kind = BYTES; e.w = 0; e.bits = 0; } }
    if (e.kind == BYTES) e.pred = 0;
    add_entry(t, g, y, e);
  }
  const uint64_t price = (uint64_t)entry_size(t->numbers) * 8 * ONE;
  for (;;) {
    guess_lengths(y); count_uses(t, y);
    int gone = 0, k = 0;
    for (int h = 0; h < y->n; h++) if (h <= keep || y->e[h].kind >= GO || (y->e[h].use && (gone < 0 || y->loss[h] > price))) move_entry(y, n, k++, h); else if (y->e[h].use) gone = -1; else gone += gone >= 0;
    y->n = k;
    if (!gone && y->n <= t->most) break;
    if (y->n <= t->most) continue;
    for (int less = (y->n - t->most + LESS - 1) / LESS; less; less--) {
      int m = -1; uint64_t most = 0;
      for (int h = keep + 1; h < y->n; h++) { const uint64_t c = y->e[h].kind == GO ? y->e[h].use * 5ull * ONE : y->loss[h]; if (m < 0 || c < most) { m = h; most = c; } }
      if (m < 0) break;
      move_entry(y, n, m, --y->n);
    }
  }
  if (t->move < DRIVER) for (int round = 0; round < 2; round++) {          // a bit wider or narrower
    for (int h = 0; h < y->n; h++) if (y->e[h].kind == FIELDS) {
      take_cheapest(y, n, h);
      uint64_t now = UINT64_MAX;
      for (int d = 0; d <= 2 * t->numbers; d++) {          // as it is, and then each number
        const Entry was = y->e[h]; uint64_t c = 0;
        if (d) {
          const int j = (d - 1) / 2, more = d & 1 ? 1 : -1, w = (int)(was.w >> 8 * j & 0xFF) + more; if (w < 0 || w > WIDEST) continue;
          y->e[h].w = put_width(was.w, j, (uint64_t)w); y->e[h].bits = (uint8_t)(was.bits + more);
        }
        uint16_t *row = d ? y->other : y->row[h]; if (d) price_row(t, g, &y->e[h], row);
        for (size_t i = 0; i < n; i++) { const uint16_t a = (uint16_t)(row[i] + was.len); c += (uint64_t)(a < y->least[i] ? a : y->least[i]) * t->u[i].count; }
        if (c < now) { now = c; if (d) memcpy(y->row[h], row, n * sizeof(*row)); } else y->e[h] = was;
      }
    }
    count_uses(t, y); guess_lengths(y);
  }
  // the codes, as they will be; and with them which lines take which
  b->numbers = t->numbers; b->lines = t->lines;
  for (int round = 0; round < 3; round++) {
    count_uses(t, y);
    if (LAST_ALL && round == 2 && last && all.n > n) for (int h = 0; h < y->n; h++) if (y->e[h].kind < GO) y->e[h].use = 0;
    if (LAST_ALL && round == 2 && last && all.n > n) for (size_t i = 0; i < all.n; i++) {
      const Use one = { .u = all.u + i, .n = 1, .move = t->move }; uint32_t least = LINE_BITS * ONE; int at = -1;
      for (int h = 0; h < y->n; h++) { uint16_t c; if (y->e[h].kind >= GO) continue; price_row(&one, g, &y->e[h], &c); if (c + y->e[h].len < least) { least = c + y->e[h].len; at = h; } }
      if (at >= 0) y->e[at].use += all.u[i].count;
    }
    if (round == 2) for (size_t i = 0; i < n; i++) { const int h = y->at[i], next = t->u[i].k & 0xFF; if (h < ROWS && y->e[h].next != next && next != NOWHERE) goes[y->e[h].next][next] += t->u[i].count; }
    int k = 0; for (int h = 0; h < y->n; h++) if (y->e[h].kind != FIELDS || y->e[h].use) move_entry(y, n, k++, h);
    b->n = y->n = k; memcpy(b->e, y->e, (size_t)k * sizeof(Entry)); give_codes(b, t->most);
    if (round == 2) break;
    // in the order of the codes; what fills up a group is the entry OTHER again
    for (int h = 0; h < k; h++) for (int a = 0; a < b->n; a++) { const Entry *x = &b->e[a], *z = &y->e[h]; if (x->kind == z->kind && x->next == z->next && x->w == z->w && x->pred == z->pred && x->layout == z->layout) { y->e[h].len = (uint8_t)(x->len * ONE); break; } }
  }
  *t = all;
}

// What every line is, and which slot comes after it: the tables for each definition. before: those of the last time, or NULL
static Book *refit(const Plan *p, const File *f, const Layouts *lay, const Book *before, int32_t step, int rounds) {
  size_t n = 0; int at[SLOTS]; for (int k = 0; k < SLOTS; k++) at[k] = -1;
  for (size_t i = 0; i < p->n; i++) n += p->e[i].kind == E_DEFINE;
  Book *b = get(f->heap, n + 1, sizeof(*b)); Use *t = get(f->heap, n + 1, sizeof(*t)); Table *c = get(f->heap, n + 1, sizeof(*c));
  uint8_t *next = get(f->heap, p->n + 1, 1); next[p->n] = NOWHERE;
  for (size_t i = p->n; i--;) next[i] = p->e[i].kind == E_LINE ? p->e[i].slot : next[i + 1];
  Move m; start_moves(&m); m.slope = p->slope; n = 0;
  for (size_t i = 0; i < p->n; i++) {
    const Event *e = &p->e[i]; const Text *x = &f->text[e->text];
    if (e->kind != E_LINE && next[i] < SLOTS && at[next[i]] >= 0) t[at[next[i]]].other++;
    if (e->kind == E_DEFINE) {
      defined(&m, x->move, p->slope);
      const Layouts *y = &lay[e->text]; const int words = p->sets && e->text >= f->texts ? SET_WORDS : entry_words(x, x->numbers ? y->n : 0);
      t[n] = (Use){ .numbers = x->numbers, .move = x->move, .y = y, .slot = e->slot, .most = smaller(MOST_ENTRIES, 4 * words / entry_size(x->numbers)) }; at[e->slot] = (int)n++;
    }
    if (e->kind != E_LINE || at[e->slot] < 0) continue;
    const int32_t *d = p->d + e->at; Use *u = &t[at[e->slot]]; Look k = {0}; Widths w = { .count = 1 };
    if (step && e->line % step >= SAMPLE_PIECE) { if (x->move != NO_MOVE) { look(&m, d, x->move, &k); go_on(&m, &k, d, x->move); } continue; }      // not in the sample
    if (e->k) { u->other++; m.back = e->k; }
    if (x->numbers) {
      look(&m, d, x->move, &k); look_back(&m, d, x->move, &k); line_widths(d, x->numbers, x->move, &k, &w); go_on(&m, &k, d, x->move);
      if (x->move >= DRIVER) { const int h = lay[e->text].n ? pick_layout(&lay[e->text], &w, x->numbers, x->move, d, p->v + e->at) : -1; const uint32_t bytes = w.bytes; w = (Widths){ .count = 1, .k = (uint64_t)(h + 1) << 8, .bytes = bytes }; }
    }
    w.k |= next[i + 1]; u->lines++;
    count_widths(f->heap, &c[at[e->slot]], &w);
  }
  for (size_t i = 0; i < n; i++) { if (c[i].n) qsort(c[i].u, c[i].n, sizeof(Widths), by_count); t[i].u = c[i].u; t[i].n = c[i].n; }
  Work *y = get(f->heap, 1, sizeof(*y));
  Goes g; uint32_t used[SLOTS + 1][SLOTS + 1], total[SLOTS] = {0}; memset(used, 0, sizeof(used));
  for (size_t i = 0; i < n; i++) total[t[i].slot] += t[i].lines;
  for (int a = 0; a <= SLOTS; a++) for (int z = 0; z <= SLOTS; z++) g.go[a][z] = a == z || z == SLOTS ? 0 : 8 * ONE;
  for (int round = 0; round < rounds; round++) {
    uint32_t goes[SLOTS + 1][SLOTS + 1]; memset(goes, 0, sizeof(goes)); uint32_t big[SLOTS] = {0}; const Goes old = g;
    for (size_t i = 0; i < n; i++) {
      const int s = t[i].slot; uint32_t mine[SLOTS];
      for (int k = 0; k < SLOTS; k++) mine[k] = total[s] ? (uint32_t)((uint64_t)used[s][k] * t[i].lines / total[s]) : 0;
      fit_book(&t[i], &old, round ? mine : NULL, &b[i], round ? &b[i] : before ? &before[i] : NULL, goes, y, round == rounds - 1);
      if (t[i].lines <= big[s]) continue;
      big[s] = t[i].lines; int other = 0; for (int h = 0; h < b[i].n; h++) if (b[i].e[h].kind == OTHER && (!other || b[i].e[h].len < other)) other = b[i].e[h].len;
      for (int k = 0; k < SLOTS; k++) if (k != s) { g.go[s][k] = (uint32_t)(other + 6) * ONE; for (int h = 0; h < b[i].n; h++) if (b[i].e[h].kind == GO && b[i].e[h].next == k) g.go[s][k] = b[i].e[h].len * (uint32_t)ONE; }
    }
    memcpy(used, goes, sizeof(used));
  }
  release(y);
  for (size_t i = 0; i < n; i++) { release(c[i].u); release(c[i].at); }
  release(c); release(t); release(next);
  return b;
}


// D and the set of every move, and the layouts of the moves: from pieces of the file, first with a rough price. lay has how many a text may have
#define FITS_1 2
#define FITS_2 2
static void take_path(const Search *q, Plan *p, const File *f) {       // what it chose goes into the plan
  uint16_t back = 4;
  for (size_t i = 0; i < q->n; i++) {
    const Way *o = &q->way[i]; Event *e = &p->e[o->event];
    if (p->sets && e->text == p->varied) { e->slot = (uint8_t)(SLOTS - p->sets + o->set); e->text = f->texts + o->set; }
    if (o->back != back) e->k = back = o->back;
  }
}
static void leave_path(const Search *q, Plan *p, const File *f) {
  for (size_t i = 0; i < q->n; i++) {
    Event *e = &p->e[q->way[i].event]; e->k = 0;
    if (p->sets && e->text >= f->texts) { e->slot = (uint8_t)(SLOTS - p->sets); e->text = p->varied; }
  }
}
// The entries of each text that is a move, from its definition with the most lines: once for all next slots
static void price_entries(Search *q, const Plan *p, const File *f, const Book *b) {
  uint32_t *most = get(f->heap, f->texts + SETS, sizeof(*most));
  for (size_t i = 0; i < p->n; i++) {
    const Event *e = &p->e[i];
    if (e->kind != E_DEFINE) continue;
    const Book *y = b++; const int set = e->text >= f->texts ? e->text - f->texts : 0; const int32_t text = e->text < f->texts ? e->text : p->varied;
    if (f->text[text].move >= DRIVER || y->lines <= most[e->text]) continue;
    most[e->text] = y->lines;
    if (!q->fits[text]) { q->fits[text] = get(f->heap, 1, sizeof(Fits)); no_layouts(q->fits[text]); }
    Fits *a = q->fits[text]; const uint64_t mine = 0xFFFFull << ROOM * set;
    for (int j = 0; j < NUMBERS; j++) for (int w = 0; w < 32; w++) a->fits[j][w] &= ~mine;
    a->older &= ~mine; memset(a->bits[set], NO_ROOM, ROOM + 1); a->bytes[set] = 10;
    Entry x[MOST_ENTRIES]; int n = 0;
    for (int h = 0; h < y->n; h++) {
      const Entry *u = &y->e[h]; int k = 0;
      if (u->kind == BYTES && u->len < a->bytes[set]) a->bytes[set] = u->len;
      if (u->kind != FIELDS) continue;
      const int c = u->len + u->bits;
      while (k < n && (x[k].w != u->w || x[k].pred != u->pred)) k++;
      if (k < n && x[k].bits <= c) { x[k].use += u->use; continue; }
      const uint32_t use = k < n ? x[k].use : 0;
      if (k == n) n++;
      for (; k && x[k - 1].bits > c; k--) x[k] = x[k - 1];
      x[k] = *u; x[k].bits = (uint8_t)c; x[k].use += use;
    }
    while (n > ROOM) { int k = 0; for (int h = 1; h < n; h++) if (x[h].use < x[k].use) k = h; n--; memmove(x + k, x + k + 1, (size_t)(n - k) * sizeof(*x)); }
    for (int h = 0; h < n && h < ROOM; h++) add_layout(a, set, h, x[h].w, x[h].pred, x[h].bits);
  }
  release(most);
}

static Book *find_path(Plan *p, const File *f, Layouts *lay) {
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
    if (varied || lay[i].n) { q.fits[i] = get(f->heap, 1, sizeof(Fits)); no_layouts(q.fits[i]); add_layouts(q.fits[i], 0, &lay[i]); }
  }
  if (p->sets) find_sets(&q, r, n);
  if (p->sets) memcpy(lay + f->texts, q.s.y, sizeof(q.s.y));
  // the entries for the sample, and with their prices the path of all
  for (int a = 0; a < n; a++) best_path(&q, r[a].from, r[a].to, 0);
  take_path(&q, p, f);
  const int part = f->lines > SAMPLE_LINES;
  Book *some = refit(p, f, lay, NULL, part ? step : 0, FITS_1);
  leave_path(&q, p, f); price_entries(&q, p, f, some);
  for (size_t i = 0; i < q.n; i += STRETCH) best_path(&q, i, i + STRETCH < q.n ? i + STRETCH : q.n, 0);
  take_path(&q, p, f);
  Book *b = refit(p, f, lay, some, 0, FITS_2);
  release(some); release(r);
  release(q.way); release(q.old); release(q.trace); release(q.fits);
  return b;
}

// The bits for all E with this driver. more: the bytes that its own numbers take more, with always the same unit
static uint64_t e_bits(const Plan *p, const File *f, int32_t driver, int32_t slope, int32_t *slopes, size_t *n, int64_t *more) {
  Move m; start_moves(&m); m.slope = slope;
  uint64_t bits = 0;
  int64_t last_v = 0, last_f = -1, v = 0;
  *more = 0;
  for (size_t i = 0; i < p->n; i++) {
    const Event *e = &p->e[i];
    if (e->kind == E_DEFINE && e->text == driver) {}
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
  int64_t last = 0;
  for (size_t i = 0; i < p->n; i++) {                        // its differences again, in this unit
    const Event *e = &p->e[i];
    if (e->text != driver) continue;
    if (e->kind != E_LINE) continue;
    const Number *n = &f->number[f->line[e->line].first];
    const int64_t v = value(n) * power[x->decimals - n->decimals];
    p->d[e->at] = (int32_t)(v - last); last = v;
  }
}

// ---- the records. Everything above only proposes: which template goes where, which slot a line uses, how far back the older move is. What is
// written comes from here, and from what Marlin has in its memory at that point: a copy of it is here. A proposal that is not possible there is
// left out, and its lines go as text: so a wrong plan makes the file bigger, and never wrong

enum { W_AT = 1, SLOPE_AT = 2, STEP_AT = 3, PLACE_AT = 4, CONST_AT = 20 };       // words; PLACE_AT: 16 bits for each slot, from 0 on
enum { NOTHING_0 = 1, AS_BYTES = 2, FIRST_CONST = 3 };       // in an entry, instead of 32 - a width
enum { MORE_END = 0, MORE_WRITE = 1, MORE_TEXT = 2, MORE_TEXT_8 = 3 };
enum { MOST_BYTES = 31 };
typedef struct {                                             // a slot, as Marlin has it
  int32_t text; const Layouts *y; const Book *b; int place, to;       // text: -1: nothing is there
  uint8_t format[NUMBERS], want[NUMBERS], xye[NUMBERS], behind[NUMBERS];       // want: what the format has to be before its next line
  uint16_t at[NUMBERS], info[NUMBERS];                       // at: the word where the number is, or, if xye: which of X, Y, E; info: the words of its numbers
  int cut;                                                   // Text.kept: the byte of the memory behind the digits of E that are text
  uint8_t go[SLOTS + 1];                                     // bits to get to another slot
  uint8_t order[MOST_ENTRIES + 1]; int lines;                // its entries that are lines, the cheapest first
} Slot_out;
typedef struct {
  const File *f; const uint8_t *in; size_t n, at; int32_t line;      // the next line, and where it starts
  uint8_t *out, *o; size_t cap; uint64_t bits; int nbits;    // lowest bits first
  size_t text, text_n;                                       // text that waits: where in the input
  Slot_out t[SLOTS]; Move m; const Constants *pool;
  uint32_t mem[WORDS], xye[3]; int now;                      // Marlin's memory; X, Y, E; the slot where it is, from 1 on, or 0
} Out;

static inline void write_bits(Out *b, uint32_t v, int n) {   // n < 32; may write 8 bytes. No branches: how full it is is a surprise
  b->bits |= (uint64_t)(v & ((1u << n) - 1)) << b->nbits;
  b->nbits += n;
  store_8(b->o, b->bits);
  b->o += b->nbits >> 3; b->bits >>= b->nbits & ~7; b->nbits &= 7;
}
static void make_space(Out *b, size_t need) {
  const size_t have = (size_t)(b->o - b->out);
  if (b->cap - have >= need) return;
  uint8_t *p = realloc(b->out, b->cap = 2 * b->cap + need);
  if (!p) { free(b->out); longjmp(b->f->heap->none_left, 1); }
  b->out = p; b->o = p + have;
}
static uint8_t byte_at(const Out *b, int at) { return (uint8_t)(b->mem[at >> 2] >> 8 * (at & 3)); }
static int place_of(const Out *b, int slot) { return byte_at(b, 4 * PLACE_AT + 2 * slot) | byte_at(b, 4 * PLACE_AT + 2 * slot + 1) << 8; }

static const Entry *find_entry(const Book *y, int kind, int next) { const Entry *e = NULL; for (int h = 0; h < y->n; h++) if (y->e[h].kind == kind && (kind != GO || y->e[h].next == next) && (!e || y->e[h].len < e->len)) e = &y->e[h]; return e; }
// Anything that is no line. 0: another slot, 1: an older move, 3: more
static void escape(Out *b, unsigned code) {
  make_space(b, 200);
  if (place_of(b, b->now)) { const Entry *e = find_entry(b->t[b->now - 1].b, OTHER, 0); write_bits(b, e->code, e->len); }      // in an empty slot there is nothing else
  write_bits(b, code, code ? 2 : 1);
}
static void go_to(Out *b, int slot) {
  if (b->now == slot + 1) return;
  const Entry *e = place_of(b, b->now) ? find_entry(b->t[b->now - 1].b, GO, slot) : NULL;
  if (e) { make_space(b, 16); write_bits(b, e->code, e->len); } else { escape(b, 0); write_bits(b, (uint32_t)slot + 1, 5); }
  b->now = slot + 1;
}
static void put_waiting(Out *b) {
  for (; b->text_n;) {
    const uint8_t *s = b->in + b->text; size_t k = b->text_n < MOST_BYTES ? b->text_n : MOST_BYTES; uint8_t high = 0;
    for (size_t i = 0; i < k; i++) high |= s[i] & 0x80;
    escape(b, 3); write_bits(b, high ? MORE_TEXT_8 : MORE_TEXT, 2); write_bits(b, (uint32_t)k, 5);
    for (size_t i = 0; i < k; i++) write_bits(b, s[i], high ? 8 : 7);
    b->text += k; b->text_n -= k;
  }
}
// Bytes of Marlin's memory become these, if they are not
static void put_memory(Out *b, int at, const uint8_t *v, int n) {
  while (n) {
    if (byte_at(b, at) == *v) { at++; v++; n--; continue; }
    int k = 0, same = 0;
    while (k < n && k < MOST_BYTES && same < 4) { same = byte_at(b, at + k) == v[k] ? same + 1 : 0; k++; }
    k -= same;
    escape(b, 3); write_bits(b, MORE_WRITE, 2); write_bits(b, (uint32_t)at, 11); write_bits(b, (uint32_t)k, 5);
    for (int i = 0; i < k; i++) {
      const int a = at + i;
      write_bits(b, v[i], 8);
      b->mem[a >> 2] = (b->mem[a >> 2] & ~(0xFFu << 8 * (a & 3))) | (uint32_t)v[i] << 8 * (a & 3);
    }
    at += k; v += k; n -= k;
  }
}
static void put_words(Out *b, int at, const uint32_t *w, int n) {
  uint8_t v[512];
  for (int i = 0; i < 4 * n; i++) v[i] = (uint8_t)(w[i >> 2] >> 8 * (i & 3));
  put_memory(b, 4 * at, v, 4 * n);
}
static void put_place(Out *b, int slot, int place) { const uint8_t v[2] = { (uint8_t)place, (uint8_t)(place >> 8) }; put_memory(b, 4 * PLACE_AT + 2 * slot, v, 2); }

static size_t line_size(const Out *b) {
  const uint8_t *nl = b->f->line[b->line].len < 1000 ? NULL : memchr(b->in + b->at, '\n', b->n - b->at);
  return nl ? (size_t)(nl - b->in) + 1 - b->at : b->f->line[b->line].len < 1000 ? b->f->line[b->line].len : b->n - b->at;
}
static void put_text_line(Out *b) {
  const size_t n = line_size(b);
  if (!b->text_n) b->text = b->at;
  b->text_n += n; b->at += n; b->line++;
}

// A number in a template. f: its format; at: as in Slot_out; behind: the bytes of text after it
static uint32_t number_code(uint8_t f, int kept, int xye, unsigned at, unsigned behind) {
  const unsigned decimals = f & 0x0F;
  const unsigned fewest = kept ? kept : !(f & NO_ZERO && decimals);
  return behind | (8 - decimals - fewest) << 4 | fewest << 7 | (f & TRIM ? 1u << 12 : 0) | (!xye || f & FRESH ? 1u << 13 : 0) | (f & FRESH ? 1u << 14 : 0) | at << 16;
}

// bits 0-4: next slot, 5-6: predictor, or 3: no line; then 5 bits for each number. Returns 0 if it is not possible
static int entry_word(const Out *b, const Entry *e, int32_t text, int numbers, const Layouts *y, int slot, uint32_t *word) {
  *word = (uint32_t)(e->kind == OTHER ? slot + 1 : e->next + 1) | (e->kind >= GO ? 3u << 5 : 0);
  if (e->kind >= GO) return e->kind == OTHER || e->next != slot;
  if (e->kind == FIELDS) *word |= (uint32_t)(e->layout ? y->pred[e->layout - 1] : e->pred) << 5;
  for (int j = 0; j < numbers; j++) {
    const int w = e->kind == BYTES ? -1 : e->layout ? y->w[e->layout - 1][j] : (int)(e->w >> 8 * j & 0xFF);
    int c = w < 0 ? AS_BYTES : !w ? NOTHING_0 : 32 - w;
    if (w >= 32) { const int k = const_at(b->pool, text, const_code(y->c[w - 32], y->abs >> (w - 32) & 1)); if (k < 0) return 0; c = FIRST_CONST + k; } else if (w > WIDEST) return 0;
    *word |= (uint32_t)c << (7 + 5 * j);
  }
  return 1;
}

static void put_template(Out *b, int slot, int32_t text, const Layouts *y, const Book *a, const uint8_t *format, int place, int words, int32_t slope, const Number *first) {
  const Text *x = &b->f->text[text];
  uint32_t w[128] = {0};
  const int size_e = entry_size(x->numbers), head = (a->n * size_e + 3) / 4;
  int n = head + 1;
  place += FIRST;
  if (x->len > TEXT_SIZE || !good_text(x) || a->n < 2 || head > words || head + 1 + x->numbers * 2 + text_words(x) > 100) return;
  for (int h = 0; h < a->n; h++) {
    uint32_t v; if (!entry_word(b, &a->e[h], text, x->numbers, y, slot, &v)) return;
    for (int k = 0; k < size_e; k++) { const int at = 4 * head - (h + 1) * size_e + k; w[at >> 2] |= (v >> 8 * k & 0xFF) << 8 * (at & 3); }
  }
  const int pieces = n; n += x->numbers + text_words(x);
  Slot_out u = { .text = text, .y = y, .b = a, .place = place };
  for (int j = 0; j < x->numbers; j++) {
    int64_t v = 0;
    if ((format[j] & 0x0F) > 7) return;
    if (format[j] & SHARED) { const uint8_t c = x->letter[j]; u.at[j] = c == 'X' ? 0 : c == 'Y' ? 1 : 2; u.xye[j] = 1; }
    else if (x->move == DRIVER) u.at[j] = W_AT;
    else { if (!fits(&first[j], format[j], &v)) v = 0; u.at[j] = (uint16_t)(place + n); w[n++] = (uint32_t)v; }
  }
  unsigned size[NUMBERS + 1] = {0};
  for (int i = 0, j = 0, k = 4 * pieces; i < x->len; i++) {
    if (x->text[i] == HOLE) { if (i && x->text[i - 1] & 0x80) u.cut = 4 * place + k; k = (k + 3) & ~3; u.info[j++] = (uint16_t)(k >> 2); k += 4; continue; }
    size[j]++; w[k >> 2] |= (uint32_t)x->text[i] << 8 * (k & 3); k++;
  }
  for (int j = 0; j < x->numbers; j++) { w[u.info[j]] = number_code(format[j], u.xye[j] && u.at[j] == 2 ? x->kept : 0, u.xye[j], u.at[j], u.behind[j] = (uint8_t)size[j + 1]); u.info[j] = (uint16_t)(u.info[j] + place); }
  w[head] = (uint32_t)x->numbers << 7 | size[0] << 10 | (uint32_t)a->shape << 16;
  if (x->move >= DRIVER) w[head] |= (uint32_t)b->pool->of[text] * (MOST_CONSTS / 4) << 1;     // where its constants are
  if (x->move == DRIVER) w[head] |= 1 << 6;
  else if (x->move != NO_MOVE) { if ((x->move & 7) > 3) return; w[head] |= 1 | (uint32_t)(x->move & 7) << 1 | (uint32_t)(x->move >> 3) << 3; }
  if (place + n > b->f->heap->words) return;
  memcpy(u.format, format, NUMBERS); memcpy(u.want, format, NUMBERS); u.to = place + n;
  put_waiting(b);
  // no slot may lead into what is written here
  for (int i = 0; i < SLOTS; i++) if (b->t[i].text >= 0 && ((b->t[i].place < u.to && b->t[i].to > place) || i == slot)) { put_place(b, i + 1, 0); b->t[i].text = -1; }
  put_words(b, place, w, n);
  if (x->move == DRIVER) { const uint32_t v = (uint32_t)slope; put_words(b, SLOPE_AT, &v, 1); }
  int l = 31; for (int h = 0; h < a->n; h++) if (a->e[h].kind == OTHER && a->e[h].len < l) l = a->e[h].len;
  for (int k = 0; k < SLOTS; k++) { const Entry *e = find_entry(a, GO, k); u.go[k] = (uint8_t)(k == slot ? 0 : e ? e->len : l + 6); }
  for (int h = 0; h < a->n; h++) if (a->e[h].kind < GO) {
    int k = u.lines++; const int c = a->e[h].len + a->e[h].bits;
    for (; k && a->e[u.order[k - 1]].len + a->e[u.order[k - 1]].bits > c; k--) u.order[k] = u.order[k - 1];
    u.order[k] = (uint8_t)h;
  }
  // the place comes last: in this slot itself the next bits mean something else from then on
  b->t[slot] = u; put_place(b, slot + 1, place + head);
  defined(&b->m, x->move, slope);
}

// The next line with the template in this slot, if Marlin prints it like that; else as text. back: the older move is from now on so many back, 0: as it was
static void put_next(Out *b, int slot, unsigned back, int next) {
  const Line *l = &b->f->line[b->line];
  Slot_out *u = &b->t[slot];
  const Text *x = &b->f->text[u->text < 0 ? 0 : u->text];
  const Number *number = b->f->number + l->first;
  int64_t v[NUMBERS]; int32_t d[NUMBERS + 1] = {0}, is[NUMBERS + 1] = {0};
  if (u->text < 0 || u->text != l->text) { put_text_line(b); return; }
  for (int j = 0; j < x->numbers; j++) if ((u->want[j] ^ u->format[j]) & SHARED || !fits(&number[j], u->want[j], &v[j])) { put_text_line(b); return; }
  // from 2^30 on a difference of a template's own number would be taken for a value
  for (int j = 0; j < x->numbers; j++) if (!u->xye[j] && !(u->want[j] & FRESH)) { const int32_t z = (int32_t)((uint32_t)v[j] - b->mem[u->at[j]]); if (z >= 1 << 30 || z < -(1 << 30)) { put_text_line(b); return; } }
  put_waiting(b);
  for (int j = 0; j < x->numbers; j++) if (u->want[j] != u->format[j]) { const uint32_t c = number_code(u->format[j] = u->want[j], u->xye[j] && u->at[j] == 2 ? x->kept : 0, u->xye[j], u->at[j], u->behind[j]); put_words(b, u->info[j], &c, 1); }
  if (x->kept) {
    const Number *e = &number[find_e(x)];
    int at = u->cut;
    for (int64_t z = value(e) / power[e->decimals + x->kept]; z; z /= 10) { const uint8_t c = (uint8_t)('0' + z % 10); put_memory(b, --at, &c, 1); }
  }
  go_to(b, slot);
  if (back && back <= PAST && back != b->m.back) { escape(b, 1); write_bits(b, back - 1, 11); b->m.back = back; }
  for (int j = 0; j < x->numbers; j++) d[j] = u->format[j] & FRESH ? (int32_t)v[j] : (int32_t)((uint32_t)v[j] - (u->xye[j] ? b->xye[u->at[j]] : b->mem[u->at[j]]));

  for (int j = 0; j < x->numbers; j++) is[j] = llabs(v[j]) < 1 << 30 ? (int32_t)v[j] : INT32_MIN;

  Look k = {0}; Widths w = {0}; const Layouts *y = u->y; const Book *a = u->b;
  int layout = 0, best = 1 << 30; const Entry *e = NULL;
  if (x->numbers) {
    look(&b->m, d, x->move, &k); look_back(&b->m, d, x->move, &k); line_widths(d, x->numbers, x->move, &k, &w);
    if (x->move >= DRIVER && y->n) layout = pick_layout(y, &w, x->numbers, x->move, d, is) + 1;
  }
  for (int h = 0; h < u->lines; h++) {
    const Entry *q = &a->e[u->order[h]];
    if (q->len + q->bits >= best) break;
    if ((q->kind == FIELDS && (q->layout != layout || (x->numbers && x->move >= DRIVER && !layout) || !in_layout(w.w[q->pred], q->w)))) continue;
    const int c = q->len + (q->kind == BYTES ? (int)w.bytes * 8 : q->bits) + (next == NOWHERE || next == q->next ? 0 : b->t[q->next].text < 0 ? 6 : b->t[q->next].go[next]);
    if (c < best) { best = c; e = q; }
  }
  if (!e) { put_text_line(b); return; }
  make_space(b, 64);
  for (int j = 0; j < x->numbers; j++) if (!(u->format[j] & FRESH)) { if (u->xye[j]) b->xye[u->at[j]] = (uint32_t)v[j]; else b->mem[u->at[j]] = (uint32_t)v[j]; }
  b->at += line_size(b); b->line++; b->now = e->next + 1;
  write_bits(b, e->code, e->len);
  if (!x->numbers) return;
  int32_t rest[NUMBERS + 1];
  memcpy(rest, d, sizeof(rest));
  if (has_e(x->move)) rest[x->move >> 3] = minus(rest[x->move >> 3], k.e);
  if (e->kind == FIELDS) {
    const int pred = layout ? y->pred[layout - 1] : e->pred;
    if (pred) { int32_t *xy = rest + (x->move == DRIVER ? 0 : x->move & 7); xy[0] = k.x[pred]; if (x->move != DRIVER) xy[1] = k.y[1]; }
    for (int j = 0; j < x->numbers; j++) { const int z = layout ? y->w[layout - 1][j] : (int)(e->w >> 8 * j & 0xFF); if (z && z < 32) write_bits(b, (uint32_t)rest[j], z); }
  }
  else for (int j = 0; j < x->numbers; j++) {
    int64_t z = rest[j], half = 64;
    int n = 1;
    while (z < -half || z >= half) { half <<= 7; n++; }
    for (z += half; n--; z >>= 7) write_bits(b, (uint32_t)((z & 0x7F) | (n ? 0x80 : 0)), 8);
  }
  go_on(&b->m, &k, d, x->move);
  if (x->move == DRIVER) b->mem[STEP_AT] = (uint32_t)d[0];
}

static uint8_t *put_records(const Plan *p, const File *f, const Layouts *lay, const Book *book, const Constants *pool, const uint8_t *in, size_t n, size_t *size) {
  Out *b = get(f->heap, 1, sizeof(*b));
  uint8_t *next = get(f->heap, p->n + 1, 1); next[p->n] = NOWHERE;
  for (size_t i = p->n; i--;) next[i] = p->e[i].kind == E_LINE ? p->e[i].slot : next[i + 1];
  b->f = f; b->in = in; b->n = n; b->pool = pool;
  start_moves(&b->m);
  for (int k = 0; k < SLOTS; k++) b->t[k].text = -1;
  make_space(b, n / 8 + 64);
  write_bits(b, FORMAT, 8);
  put_words(b, CONST_AT, (const uint32_t*)pool->c, LISTS * MOST_CONSTS);
  for (size_t i = 0; i < p->n; i++) {
    const Event *e = &p->e[i];
    const int32_t text = e->text < f->texts ? e->text : p->varied;     // one of the sets
    if (e->kind == E_DEFINE) {
      const Text *x = &f->text[text]; const Book *a = book++;
      size_t k = i; while (k + 1 < p->n && p->e[k].kind != E_LINE && p->e[k].kind != E_TEXT) k++;      // the line that it is made for
      if (p->e[k].kind == E_LINE || p->e[k].kind == E_TEXT) put_template(b, e->slot, text, &lay[e->text], a, e->format, e->place, e->text < f->texts ? entry_words(x, x->numbers ? lay[text].n : 0) : SET_WORDS, p->slope, f->number + f->line[p->e[k].line].first);
    }
    else if (e->kind == E_FORMAT) { for (int k = 0; k < SLOTS; k++) if (k == e->slot || (text == p->varied && b->t[k].text == text)) b->t[k].want[e->k] = e->format[0]; }
    else if ((size_t)e->line < f->lines) {
      while (b->line < e->line) put_text_line(b);            // every line is written, and in its order
      if (b->line == e->line && e->kind == E_LINE) put_next(b, e->slot, e->k, next[i + 1]);
      else if (b->line == e->line) put_text_line(b);
    }
  }
  while ((size_t)b->line < f->lines) put_text_line(b);
  put_waiting(b);
  escape(b, 3); write_bits(b, MORE_END, 2); write_bits(b, 0, -b->nbits & 7);
  *size = (size_t)(b->o - b->out);
  uint8_t *out = b->out;
  release(next); release(b);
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
  Constants pool = { .of = get(heap, (size_t)f.texts + 1, 1) };
  fit_others(&p, &g, lay, &pool);
  for (int32_t i = 0; i < f.texts; i++) if (lay[i].n && can_vary(&f.text[i]) && (q.varied < 0 || f.text[i].count > f.text[q.varied].count)) q.varied = i;
  if (q.varied >= 0) {
    f.text = g.text = bigger(heap, f.text, f.texts, f.texts + SETS, sizeof(Text));
    for (int k = 0; k < SETS; k++) f.text[f.texts + k] = f.text[q.varied];
    q.sets = how_many_sets(&g, lay, some, q.varied);
  }
  release(p.d); release(p.v); release(p.e);
  make_plan(&q, &f, lay, relative);
  const Book *b = find_path(&q, &f, lay);
  return put_records(&q, &f, lay, b, &pool, in, n, size);
}

uint8_t *gcode_delta_encode(const uint8_t *in, size_t n, int low_ram, size_t *size) {
  if (n > SIZE_MAX / 9) return NULL;                         // 32 bits cannot count the bits of more
  Heap heap;
  heap.blocks.next = NULL;
  heap.window = low_ram ? PAST_LOW_RAM : PAST; heap.words = low_ram ? WORDS_LOW_RAM : WORDS;
  uint8_t *out = encode(&heap, in, n, size);
  while (heap.blocks.next) release(heap.blocks.next + 1);
  return out;
}

// ---- the decoder, written from the description of the format and not from Marlin's code: it has to find the errors here

static uint32_t peek(const uint8_t *in, size_t n, size_t bit) {        // 32 bits; 0 behind the end
  uint64_t v = 0;
  for (size_t k = bit >> 3, j = 0; j < 5 && k < n; k++, j++) v |= (uint64_t)in[k] << 8 * j;
  return (uint32_t)(v >> (bit & 7));
}
static size_t print_number(int32_t number, uint8_t c, uint8_t *to) {
  uint8_t d[24]; int k = 0, decimals = c & 7, least = c >> 3 & 3, last = 0; size_t n = 0;
  for (uint32_t u = number < 0 ? 0u - (uint32_t)number : (uint32_t)number; u || k < decimals + least; u /= 10) d[k++] = (uint8_t)('0' + u % 10);
  if (c & 0x20) while (last < decimals && d[last] == '0') last++;
  if (number < 0) to[n++] = '-';
  const size_t start = n;
  while (k > decimals) to[n++] = d[--k];
  if (k > last) to[n++] = '.';
  while (k > last) to[n++] = d[--k];
  if (n == start && decimals) to[n++] = '0';
  return n;
}
// Decode in[0..n): into out[0..size), or only compare with text[0..size) if there is no out
static size_t decode(const uint8_t *in, size_t n, uint8_t *out, const uint8_t *text, size_t size, int low_ram) {
  const uint32_t words = low_ram ? WORDS_LOW_RAM : WORDS, window = low_ram ? PAST_LOW_RAM : PAST;
  const size_t BAD = (size_t)-1, end = 8 * n;
  uint8_t m[4 * WORDS] = {0}; uint32_t at = 0; int32_t xye[4] = {0};
  int16_t (*past)[2] = calloc(PAST, sizeof(*past));
  uint32_t back = 4, moves = 0, base = 0, then = 0;
  size_t bit = 8, done = 0, r = BAD;
  if (!n || in[0] != FORMAT || !past) goto stop;
#define WORD(i) ((uint32_t)m[4 * (i)] | (uint32_t)m[4 * (i) + 1] << 8 | (uint32_t)m[4 * (i) + 2] << 16 | (uint32_t)m[4 * (i) + 3] << 24)
#define SET(i, v) do { const uint32_t v_ = (v); for (int q_ = 0; q_ < 4; q_++) m[4 * (i) + q_] = (uint8_t)(v_ >> 8 * q_); } while (0)
#define TAKE(bits) (bit += (bits), peek(in, n, bit - (bits)) & ((1u << (bits)) - 1))
  for (;;) {
    uint8_t line[400]; size_t len = 0;
    if (bit >= end) goto stop;
    const uint32_t place = m[4 * PLACE_AT + 2 * at] | (uint32_t)m[4 * PLACE_AT + 2 * at + 1] << 8;
    if (place >= words) goto stop;
    const uint32_t head = WORD(place), numbers = head >> 7 & 7;
    uint32_t entry = at | 3 << 5;                            // in an empty slot: the escape
    if (head) {
      const size_t was = bit;
      uint32_t k = 0, g = head >> 16;
      while (g && !(g & 8) && TAKE(1)) { k += 1u << (g & 7); g >>= 4; }
      if (!g || numbers > NUMBERS) goto stop;
      k += TAKE(g & 7); if (k > 31) goto stop;
      if (bit == was) goto stop;                             // a code without bits
      const uint32_t bytes = (5 * numbers + 14) / 8, from = 4 * place - (k + 1) * bytes;
      if ((k + 1) * bytes > 4 * place) goto stop;
      entry = 0; for (uint32_t i = 0; i < bytes; i++) entry |= (uint32_t)m[from + i] << 8 * i;
    }
    if ((entry >> 5 & 3) == 3) {
      if ((entry & 31) != at) { at = entry & 31; continue; }
      if (!TAKE(1)) at = TAKE(5);
      else if (!TAKE(1)) { back = TAKE(11) + 1; if (back > window) goto stop; }
      else {
        const uint32_t kind = TAKE(2);
        if (!kind) { r = bit <= end ? done : BAD; goto stop; }
        if (kind == 1) { const uint32_t to = TAKE(11), k = TAKE(5); if (to + k > 4 * words) goto stop; for (uint32_t i = 0; i < k; i++) m[to + i] = (uint8_t)TAKE(8); }
        else for (uint32_t k = TAKE(5); k--;) line[len++] = (uint8_t)TAKE(kind == 2 ? 7 : 8);
      }
    }
    else {
      int32_t d[16] = {0};
      const uint32_t pred = entry >> 5 & 3;
      for (uint32_t j = 0; j < numbers; j++) {
        const uint32_t c = entry >> (7 + 5 * j) & 31;
        if (c >= 15) { const int32_t sign = (int32_t)(1u << (31 - c)); d[j] = (int32_t)(TAKE(32 - c) ^ (uint32_t)sign) - sign; }
        else if (c >= FIRST_CONST) d[j] = (int32_t)WORD(CONST_AT + 4 * (head >> 1 & 31) + c - FIRST_CONST);
        else if (c == AS_BYTES) {
          int64_t sum = 0, unit = 1; uint32_t v;
          do { if (unit >> 35) goto stop; v = TAKE(8); sum += (v & 127) * unit; unit *= 128; } while (v & 128);
          d[j] = (int32_t)(sum - unit / 2);
        }
      }
      if (head & 1) {
        int32_t *x = &d[head >> 1 & 3];
        if (pred > 1 || (head >> 1 & 3) + 1 >= numbers || ((head >> 3 & 7) != 7 && (head >> 3 & 7) >= numbers)) goto stop;
        if (pred) {
          const int16_t *old = past[(moves % PAST + PAST - back) % PAST];
          const int turned = abs(old[1]) > abs(old[0]), longer = old[turned], other = old[!turned];
          const int32_t first = x[0]; int32_t second = x[1];
          if (longer) second = plus(second, (int32_t)((uint32_t)first * (uint32_t)other) / longer);
          x[turned] = plus(first, longer); x[!turned] = plus(second, other);
        }
        past[moves % PAST][0] = (int16_t)x[0]; past[moves++ % PAST][1] = (int16_t)x[1];
        if ((head >> 3 & 7) != 7) {
          int32_t *e = &d[head >> 3 & 7]; uint32_t shift;
          const uint32_t length = get_length(x[0], x[1], &shift), factor = base + (uint32_t)((int32_t)((WORD(W_AT) - then) * WORD(SLOPE_AT)) >> 16);
          const int32_t off = *e, now = *e = plus(off, (int32_t)(((length * factor >> shift) + 2048) >> 12));
          if (off < -8 || off > 7) {
            base = !now ? 0 : now > 0 && shift < 10 ? ((uint32_t)now << 12 << shift) / length : factor;
            then = WORD(W_AT);
          }
        }
      }
      else if (head >> 6 & 1) { if (numbers != 1) goto stop; if (pred) d[0] = pred == 1 ? minus(d[0], (int32_t)WORD(STEP_AT)) : plus(d[0], (int32_t)WORD(STEP_AT)); SET(STEP_AT, (uint32_t)d[0]); }
      uint32_t word = place + 1;
      for (uint32_t k = 0, left = head >> 10 & 63;; k++) {
        if (4 * word + left > 4 * words) goto stop;
        memcpy(line + len, m + 4 * word, left); len += left; word += (left + 3) / 4;
        if (k == numbers) break;
        if (word >= words) goto stop;
        const uint32_t c = WORD(word), i = c >> 16 & 511, whole = c >> 7 & 3, point = (c >> 4 & 7) + whole; int32_t v = d[k];
        if (point > 8 || point < 1 || (point == 8 && !whole) || (!(c >> 13 & 1) && i > 2)) goto stop;
        if (!(c >> 13 & 1)) v = xye[i & 3] = plus(v, xye[i & 3]);
        else if (!(c >> 14 & 1)) { if (i >= words) goto stop; if (((uint32_t)v ^ (uint32_t)v << 1) >> 31) v ^= INT32_MIN; else v = plus(v, (int32_t)WORD(i)); SET(i, (uint32_t)v); }
        len += print_number(v, (uint8_t)((8 - (c >> 4 & 7) - (c >> 7 & 3)) | (c >> 7 & 3) << 3 | (c >> 12 & 1) << 5), line + len);
        left = c & 15; word++;
      }
      at = entry & 31;
    }
    if (len > size - done) goto stop;
    if (out) memcpy(out + done, line, len); else if (memcmp(text + done, line, len)) goto stop;
    done += len;
  }
stop:
  free(past);
  return r;
}

size_t gcode_delta_decode(const uint8_t *in, size_t n, uint8_t *out, size_t cap) { return decode(in, n, out, NULL, cap, 0); }
int gcode_delta_check(const uint8_t *in, size_t n, const uint8_t *text, size_t size, int low_ram) { return decode(in, n, NULL, text, size, low_ram) == size; }
