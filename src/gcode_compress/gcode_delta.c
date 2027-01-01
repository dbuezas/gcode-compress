#include "gcode_delta.h"

#include <setjmp.h>
#include <stdlib.h>
#include <string.h>
#ifdef _MSC_VER
  #include <intrin.h>
#endif

#define CLONES 1           // the most templates that get a second slot
#define MOST_CONSTS 13
enum { BACK = 0xE8, START = 0xE6, NOTHING = 0xFF, NEW_TEMPLATE = 0xE0, NEW_FORMAT = 0xE1, TEXT = 0xE2, BASE64 = 0xE3, FRONT = 0xE4 };  // records
enum { TRIM = 0x10, NO_ZERO = 0x20, SHARED = 0x40, FRESH = 0x80 };                          // format bits, here; format_byte() is what is sent
#define SLOTS 32
#define NUMBERS 6          // the most numbers in a template
#define TEXT_SIZE 48       // the longest template, with its '\n'
#define RECORD 64          // the longest record, without TEXT
#define LONGEST 88         // the most bytes of a line that Marlin has room for
#define DIGITS 10          // the most digits in a number
#define HOLE 0x01          // a number's place in a template
#define PLACES 272         // Marlin's memory for templates, in 4 bytes
#define RECENT 16          // A trimmed format keeps the most decimals of this many lines
#define SELECT 3           // bits: which layout
#define LAYOUTS 7
#define CELLS 24           // the most widths of a template: they take room from the others
#define WIDEST 17          // the most bits in a field
#define NONE 7             // no number
#define NO_MOVE 0xFF
#define PAST 1024          // the moves that Marlin keeps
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

// ---- memory: when there is none left, everything is freed, and gcode_delta_encode() returns NULL

typedef struct Block { struct Block *next, *before; } Block;    // in front of what get() gives
typedef struct { jmp_buf none_left; Block blocks; uint8_t *best; } Heap;   // best: the smallest output so far

static void release(void *p) {
  if (!p) return;
  Block *b = (Block*)p - 1;
  b->before->next = b->next; if (b->next) b->next->before = b->before;
  free(b);
}
static void *get(Heap *h, size_t n) {                           // all 0
  Block *b = calloc(1, sizeof(Block) + n);
  if (!b) longjmp(h->none_left, 1);
  b->before = &h->blocks; b->next = h->blocks.next;
  if (b->next) b->next->before = b;
  h->blocks.next = b;
  return b + 1;
}
static void *bigger(Heap *h, void *p, size_t old, size_t n) {
  void *q = get(h, n);
  if (p) memcpy(q, p, old);
  release(p);
  return q;
}

// ---- the lines: their templates and numbers

typedef struct { int64_t v; uint8_t decimals, flags; } Number;   // 170.34: 17034, 2
enum { NEGATIVE = 1, WHOLE_0 = 2, NO_WHOLE = 4, LAST_0 = 8 };     // "-", "0.5", ".5", "1.50"
typedef struct { int32_t text, next; uint32_t first; uint16_t len; uint8_t no_template; } Line;    // which text, -1: none; the next line with it; its numbers
// a number that is one of a few spellings, again and again, becomes part of its template's text
#define BAKE_MOST 16       // the most spellings; 0: off
#define BAKE_USES 16       // lines per spelling, at least, on average
typedef struct { uint64_t key[BAKE_MOST + 1]; uint32_t uses; uint8_t n; } Spellings;  // n > BAKE_MOST: too many
typedef struct {
  const uint8_t *line;                                          // the first line with this text
  uint32_t hash, count; int32_t last;
  uint8_t decimals;                                             // the most of its first number
  uint8_t text[TEXT_SIZE], len, numbers, letter[NUMBERS], move; // move: number X, number E << 3; Y is behind X
  uint8_t bake;                                                 // a bit for each number that goes into the text
  Spellings *spellings;                                         // of each number; from line BAKE_USES on
  int32_t first;                                                // its first line
} Text;
typedef struct { Line *line; size_t lines; Number *number; size_t numbers, cap; Text *text; int32_t texts; Heap *heap; } File;

static int is_digit(uint8_t c) { return (uint8_t)(c - '0') < 10; }

// The line s[0..len), with its '\n'. Returns 0 when it can only go as text.
static int read_line(const uint8_t *s, size_t len, Text *t, Number *number) {
  size_t i = 0;
  t->len = t->numbers = 0;
  if (s[len - 1] != '\n') return 0;
  const int numbered = s[0] == 'N';  // a line number, N1234, is a number, not text
  if (s[0] >= 'A' && s[0] <= 'Z' && !numbered)  // "G1", "M104": part of the template
    do { if (t->len == TEXT_SIZE) goto as_text; t->text[t->len++] = s[i++]; } while (is_digit(s[i]));
  while (i < len) {
    if (t->len == TEXT_SIZE || s[i] == HOLE) goto as_text;
    // after a line number, the digits of a G or M word are text, as in the first word
    if (numbered && is_digit(s[i]) && t->len && (t->text[t->len - 1] == 'G' || t->text[t->len - 1] == 'M') && (t->len == 1 || t->text[t->len - 2] == ' ')) {
      do { if (t->len == TEXT_SIZE) goto as_text; t->text[t->len++] = s[i++]; } while (is_digit(s[i]));
      continue;
    }
    size_t k = i + (s[i] == '-');
    if (!is_digit(s[k]) && !(s[k] == '.' && is_digit(s[k + 1]))) { t->text[t->len++] = s[i++]; continue; }
    if (t->numbers == NUMBERS) goto as_text;
    const size_t whole = k;
    int64_t v = 0;
    while (is_digit(s[k]) && k - whole <= DIGITS) v = v * 10 + (s[k++] - '0');
    const size_t whole_digits = k - whole;
    size_t decimals = 0;
    if (s[k] == '.' && is_digit(s[k + 1]))
      for (k++; is_digit(s[k]) && decimals <= DIGITS; decimals++) v = v * 10 + (s[k++] - '0');
    // too long, "007" or "-0"
    if (whole_digits + decimals > DIGITS || decimals > 9 || v > MOST || (whole_digits > 1 && s[whole] == '0') || (!v && s[i] == '-')) goto as_text;
    t->letter[t->numbers] = t->len ? t->text[t->len - 1] : 0;
    Number *n = &number[t->numbers++];
    n->v = s[i] == '-' ? -v : v;
    n->decimals = (uint8_t)decimals;
    n->flags = (whole_digits ? 0 : NO_WHOLE) | (whole_digits == 1 && s[whole] == '0' ? WHOLE_0 : 0) | (decimals && s[k - 1] == '0' ? LAST_0 : 0);
    t->text[t->len++] = HOLE;
    i = k;
  }
  if (t->numbers && 7 + t->len + t->numbers <= RECORD && t->len + 11 * t->numbers <= LONGEST) return 1;
as_text:
  t->numbers = 0;
  if (len > TEXT_SIZE || memchr(s, HOLE, len)) return 0;
  memcpy(t->text, s, t->len = (uint8_t)len);
  return 1;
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
  release(x->at); x->at = get(f->heap, (x->size *= 4) * sizeof(*x->at));
  f->text = bigger(f->heap, f->text, f->texts * sizeof(Text), x->size / 2 * sizeof(Text));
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
  t->hash = h; t->count = 0; t->decimals = 0; t->last = -1; t->move = find_move(t); t->bake = 0; t->spellings = NULL;
  x->at[at] = ++f->texts;
  return f->texts - 1;
}

// all that is in a number's spelling
static uint64_t spelling(const Number *n) { return (uint64_t)n->v << 16 | n->decimals << 8 | n->flags; }
static void count_spellings(Text *t, const Number *n) {
  for (int j = 0; j < t->numbers; j++) {
    Spellings *s = &t->spellings[j];
    s->uses++;
    if (s->n > BAKE_MOST) continue;
    const uint64_t key = spelling(&n[j]);
    int k = 0; while (k < s->n && s->key[k] != key) k++;
    if (k == s->n) { s->key[k] = key; s->n++; }
  }
}
static int spell(const Number *n, uint8_t *to) {
  uint8_t d[24]; int k = 0, len = 0;
  for (int64_t v = n->v < 0 ? -n->v : n->v; v; v /= 10) d[k++] = '0' + v % 10;
  while (k < n->decimals) d[k++] = '0';
  if (n->v < 0) to[len++] = '-';
  if (k == n->decimals && !(n->flags & NO_WHOLE)) to[len++] = '0';
  while (k > n->decimals) to[len++] = d[--k];
  if (n->decimals) { to[len++] = '.'; while (k) to[len++] = d[--k]; }
  return len;
}

// put the chosen numbers of this line into its template's text
static void bake(File *f, Texts *x, Line *l) {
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
      else { t->letter[numbers] = o->letter[h]; keep[numbers++] = n[h]; }
      h++;
    }
    if (len + size > TEXT_SIZE) return;                        // too long: this line stays as it is
    memcpy(t->text + len, d, size); len += size;
  }
  t->len = (uint8_t)len; t->numbers = (uint8_t)numbers;
  memcpy(n, keep, numbers * sizeof(*n));
  l->text = find_text(f, x);
}

static void read_file(File *f, const uint8_t *in, size_t n) {
  size_t cap = 1;
  for (const uint8_t *p = in, *end = in + n; p < end && (p = memchr(p, '\n', end - p)); p++) cap++;
  f->line = get(f->heap, (cap + 1) * sizeof(Line));
  f->cap = 3 * cap + NUMBERS;
  f->number = get(f->heap, f->cap * sizeof(Number));
  Texts x = { NULL, 1024 };
  f->text = get(f->heap, x.size / 2 * sizeof(Text));
  f->lines = f->numbers = 0; f->texts = 0;
  x.at = get(f->heap, x.size * sizeof(*x.at));
  for (size_t i = 0; i < n;) {
    const uint8_t *nl = memchr(in + i, '\n', n - i);
    const size_t len = nl ? (size_t)(nl - in) + 1 - i : n - i;
    if (f->numbers + NUMBERS > f->cap) { f->number = bigger(f->heap, f->number, f->cap * sizeof(Number), 2 * f->cap * sizeof(Number)); f->cap *= 2; }
    more_room(f, &x);
    Line *l = &f->line[f->lines];
    Text *t = &f->text[f->texts];                                      // the next free one
    l->text = -1; l->next = NEVER; l->first = (uint32_t)f->numbers;
    l->len = (uint16_t)(len < 1000 ? len : 1000);
    if (read_line(in + i, len, t, f->number + f->numbers)) {
      l->text = find_text(f, &x);
      t = &f->text[l->text];
      f->numbers += t->numbers;
      t->count++;
      if (t->numbers) {
        if (t->count == 1) t->first = (int32_t)f->lines;
        else f->line[t->last].next = (int32_t)f->lines;
        t->last = (int32_t)f->lines;
        // fewer lines than BAKE_USES never go into the text: no memory for them
        if (t->count == BAKE_USES) {
          t->spellings = get(f->heap, t->numbers * sizeof(Spellings));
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
      if (s->n <= BAKE_MOST && s->uses >= (uint32_t)s->n * BAKE_USES) t->bake |= 1 << j;
    }
    release(t->spellings); t->spellings = NULL;
  }
  for (int32_t k = 0; k < f->texts; k++) { f->text[k].count = 0; f->text[k].last = -1; }
  for (size_t i = 0; i < f->lines; i++) {
    Line *l = &f->line[i];
    l->next = NEVER;
    if (l->text < 0) continue;
    if (f->text[l->text].bake) bake(f, &x, l);
    Text *t = &f->text[l->text];
    t->count++;
    if (t->numbers && f->number[l->first].decimals > t->decimals) t->decimals = f->number[l->first].decimals;
    if (t->last >= 0) f->line[t->last].next = (int32_t)i;
    t->last = (int32_t)i;
  }
  release(x.at);
}

// ---- formats

// Does Marlin print n in this format as it was written?
static int fits(const Number *n, uint8_t format, int64_t *v) {
  const int decimals = format & 0x0F;
  if (n->decimals > decimals) return 0;
  if (format & TRIM ? n->flags & LAST_0 : n->decimals != decimals) return 0;
  if (n->flags & NO_WHOLE ? !(format & NO_ZERO) : n->flags & WHOLE_0 && n->decimals && format & NO_ZERO) return 0;
  if (!(format & TRIM) && !decimals && format & NO_ZERO) return 0;
  int64_t x = n->v;
  for (int k = decimals - n->decimals; k > 0 && x <= MOST && x >= -MOST; k--) x *= 10;
  *v = x;
  return x <= MOST && x >= -MOST;
}

// The number and format for n: the format it has if that prints the same, else a new one. want: the most decimals of
// this number in the last RECENT lines, this one included. A trimmed format with more goes down to want: one "X10.12345"
// must not make every later X difference 100 times bigger. scale: the decimals its shared number has now, or -1.
static int choose(const Number *n, uint8_t now, int scale, uint8_t want, int64_t *v, uint8_t *format) {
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

static int width_of(int64_t v) {  // of a signed field: 0 to WIDEST, 31: too big
  const uint32_t u = (uint32_t)(v ^ v >> 63);
  if (v >= 1 << (WIDEST - 1) || v < -(1 << (WIDEST - 1))) return 31;
  return v ? u ? 1 + bits_of(u) : 1 : 0;
}
static int value_size(int64_t v) {
  int k = 1;
  for (int64_t half = 64; v < -half || v >= half; half <<= 7) k++;
  return k;
}

// ---- what the lines become, before the records are written

enum { E_LINE, E_DEFINE, E_FORMAT, E_TEXT, E_TOP, E_BACK };           // E_TOP: the first two digits of E
typedef struct {
  uint8_t kind, slot, k, format[NUMBERS]; uint16_t place;
  int32_t line;         // or, for E_LINE
  uint32_t at;          // where its differences are
  int32_t text;
} Event;
typedef struct { Event *e; size_t n, cap; int32_t *d, *v; size_t nd; Heap *heap; int32_t driver, slope; } Plan;

typedef struct {
  int32_t text;                           // -1: this slot is free
  int from, to;                           // its place in Marlin's memory, in 4 bytes
  int32_t next;                           // the line that needs it again
  int64_t last[NUMBERS];
  uint8_t format[NUMBERS];
  uint8_t decimals[NUMBERS][RECENT - 1];  // the decimals as written in its last lines, newest first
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
static double worth(const Template *t, int32_t now) { return t->text < 0 || t->next == NEVER ? 0 : (double)t->cost / (t->next - now + 1); }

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
  int s = 6 + x->len + x->numbers + y->n * layout_size(x->numbers);
  s += 4 * y->nc;
  return s;
}

static Event *add_event(Plan *p, int kind, int slot, int32_t line, int32_t text) {
  if (p->n == p->cap) { p->e = bigger(p->heap, p->e, p->n * sizeof(Event), (p->cap * 2 + 4096) * sizeof(Event)); p->cap = p->cap * 2 + 4096; }
  Event *e = &p->e[p->n++];
  e->kind = (uint8_t)kind; e->slot = (uint8_t)slot; e->line = line; e->text = text;
  return e;
}

typedef struct { int64_t v; uint8_t decimals[RECENT - 1], scale; } Register;  // X, Y, E of all moves
static int register_of(uint8_t letter) { return letter == 'X' ? 0 : letter == 'Y' ? 1 : 2; }

static int may_drive(const Text *x) { return x->numbers == 1 && x->letter[0] == ':' && x->text[0] == ';' && x->len <= 32; }

// Which lines go in which slot, and the differences. relative: for each line, whether E starts at 0
static void make_plan(Plan *p, const File *f, const Layouts *lay, const uint8_t *relative) {
  Template t[SLOTS];
  Register reg[3];
  int8_t *slot_of = get(f->heap, f->texts + 1);
  memset(slot_of, -1, f->texts + 1);
  memset(t, 0, sizeof(t));
  memset(reg, 0, sizeof(reg));
  for (int j = 0; j < SLOTS; j++) t[j].text = t[j].since = -1;
  p->n = p->nd = 0;
  if (!p->d) p->d = get(f->heap, (f->numbers + 1) * sizeof(*p->d));
  if (!p->v) p->v = get(f->heap, (f->numbers + 1) * sizeof(*p->v));    // the numbers themselves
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
      int64_t v[NUMBERS];
      uint8_t format[NUMBERS];
      int ok = 1;
      for (int j = 0; j < x->numbers && ok; j++) {
        const uint8_t c = x->letter[j];
        const int shared = x->text[0] == 'G' && (c == 'X' || c == 'Y' || c == 'E') && !memchr(x->letter, c, j);
        const int fresh = c == 'E' && (x->move != NO_MOVE || shared) && relative[k];  // retractions too
        Register *r = &reg[register_of(c)];
        const uint8_t *before = shared ? r->decimals : known ? t[slot].decimals[j] : NULL;
        uint8_t want = n[j].decimals, now = known ? t[slot].format[j] : shared ? r->scale | TRIM : 0;
        if (before) for (int i = 0; i < RECENT - 1; i++) if (before[i] > want) want = before[i];
        if (x->move == DRIVER) want = x->decimals;           // always the same unit
        ok = choose(&n[j], now & (0x0F | TRIM | NO_ZERO), shared ? r->scale : -1, want, &v[j], &format[j]);
        format[j] |= (shared ? SHARED : 0) | (fresh ? FRESH : 0);
      }
      int place = 0;
      if (ok && !known) {
        const Layouts *y = x->numbers ? &lay[l->text] : NULL;
        slot = make_room(t, room(x, y ? y->n + y->nc : 0, format), k, l->next, l->len, &place);
        if (slot >= 0) {
          Template *u = &t[slot];
          for (int j = 0; j < SLOTS; j++) if (t[j].text < 0 || j == slot) judge(&t[j], f, k);
          u->since = k; u->cost = define_bytes(x, y); u->gain = -u->cost;
          u->text = l->text; slot_of[l->text] = (int8_t)slot;
          memset(u->decimals, 0, sizeof(u->decimals));
          memset(u->last, 0, sizeof(u->last));
          memcpy(u->format, format, NUMBERS);
          Event *e = add_event(p, E_DEFINE, slot, k, l->text);
          e->place = (uint16_t)place;
          memcpy(e->format, format, NUMBERS);
        }
      }
      if (slot >= 0) t[slot].next = l->next;
      if (!ok) slot = -1;
      int64_t *last[NUMBERS], d;
      int top = -1;
      for (int j = 0; j < x->numbers && slot >= 0; j++) {
        last[j] = format[j] & SHARED ? &reg[register_of(x->letter[j])].v : &t[slot].last[j];
        int64_t old = *last[j];
        if (format[j] & SHARED && register_of(x->letter[j]) == 2 && old >= 0 && v[j] >= 0 && (v[j] - old > BIGGEST || old - v[j] > BIGGEST)) {
          top = (int)(v[j] / TOP_UNIT);
          old = top * TOP_UNIT + old % TOP_UNIT;
        }
        d = old < 0 ? old - v[j] : v[j] - old;               // more digits, or fewer: Marlin keeps the sign apart
        if (d > BIGGEST || d < -BIGGEST) slot = -1;
        else { p->d[p->nd + j] = (int32_t)d; p->v[p->nd + j] = v[j] < 1 << 30 && v[j] > -(1 << 30) ? (int32_t)v[j] : INT32_MIN; }
      }
      if (slot >= 0) {
        for (int j = 0; j < x->numbers; j++) {
          Register *r = format[j] & SHARED ? &reg[register_of(x->letter[j])] : NULL;
          uint8_t *decimals = r ? r->decimals : t[slot].decimals[j];
          if (format[j] != t[slot].format[j]) { Event *e = add_event(p, E_FORMAT, slot, k, l->text); e->k = (uint8_t)j; e->format[0] = t[slot].format[j] = format[j]; }
          *last[j] = format[j] & FRESH ? 0 : v[j];
          if (r) r->scale = format[j] & 0x0F;
          memmove(decimals + 1, decimals, RECENT - 2);
          decimals[0] = n[j].decimals;
        }
        if (top >= 0) add_event(p, E_TOP, slot, k, l->text)->k = (uint8_t)top;
        add_event(p, E_LINE, slot, k, l->text)->at = (uint32_t)p->nd;
        if (t[slot].gain < 1000) {
          t[slot].gain += l->len;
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
  int32_t dx, dy; uint32_t factor;
  int16_t past[PAST][2]; uint32_t past_at, back;
  uint32_t drive, step, drive_then, base; int32_t slope;
} Move;

static int32_t plus(int32_t a, int32_t b) { return (int32_t)((uint32_t)a + (uint32_t)b); }      // in 32 bits, more is cut off
static int32_t minus(int32_t a, int32_t b) { return (int32_t)((uint32_t)a - (uint32_t)b); }

enum { PREDICTORS = 3 };                                     // none; the last move; an older one
typedef struct { int32_t dx, dy, e, x[PREDICTORS], y[PREDICTORS]; uint32_t l, shift; } Look;   // a line: its move, the E that the factor gives; x, y: what each predictor says

static void start_moves(Move *m) { memset(m, 0, sizeof(*m)); m->back = 4; }

static inline void look(const Move *m, const int32_t *d, uint8_t move, Look *k) {
  memset(k, 0, sizeof(*k));
  if (move == NO_MOVE) return;
  if (move == DRIVER) { k->x[1] = (int32_t)m->step; k->x[2] = minus(0, m->step); return; }
  k->dx = d[move & 7]; k->dy = d[(move & 7) + 1];
  k->x[1] = m->dx; k->y[1] = m->dy;
  { const int16_t *b = m->past[(m->past_at - m->back) % PAST]; k->x[2] = b[0]; k->y[2] = b[1]; }
  if (!has_e(move)) return;
  k->l = get_length(k->dx, k->dy, &k->shift);
  k->e = (int32_t)(((k->l * m->factor >> k->shift) + 2048) >> 12);
}
static inline void go_on(Move *m, const Look *k, const int32_t *d, uint8_t move) {
  if (move == NO_MOVE) return;
  if (move == DRIVER) {
    m->step = (uint32_t)d[0]; m->drive += m->step;
    m->factor = m->base + (uint32_t)((int32_t)((m->drive - m->drive_then) * (uint32_t)m->slope) >> 16);
    return;
  }
  m->dx = k->dx; m->dy = k->dy;
  m->past[m->past_at][0] = (int16_t)k->dx; m->past[m->past_at][1] = (int16_t)k->dy; m->past_at = (m->past_at + 1) % PAST;
  if (!has_e(move)) return;
  const int32_t e = d[move >> 3];
  if ((uint32_t)minus(e, k->e) + 8 < 16) return;
  if (e > 0 && k->shift < 10) m->factor = ((uint32_t)e << 12 << k->shift) / k->l;
  if (!e) m->factor = 0;                                     // or an E that stays the same is never predicted again
  m->base = m->factor; m->drive_then = m->drive;
}
static void defined(Move *m, uint8_t move, int32_t slope) { if (move == DRIVER) { m->drive = m->step = 0; m->slope = slope; } }

// One line for fit(): the width of every number, 8 bits each; then with E predicted, and X and Y with predictors 1 and 2
// k: for every number 4 bits: which of its frequent differences this is, and 4 bits: which of its frequent values (0: none)
typedef struct { uint64_t w, k; uint8_t bytes, e, x[2], y[2], none[2]; uint32_t count; } Widths;
#define HIGH 0x8080808080808080ull
static int in_layout(uint64_t w, uint64_t layout) { return (((layout | HIGH) - w) & HIGH) == HIGH; }
static uint64_t put_width(uint64_t w, int j, uint64_t v) { return (w & ~(0xFFull << 8 * j)) | v << 8 * j; }

typedef struct { uint64_t w, k, mask; uint8_t bits, pred; } Candidate;                 // k, mask: the constants
#define FREQUENT 6
typedef struct { int32_t v[NUMBERS][2][FREQUENT]; uint8_t n[NUMBERS][2]; } Frequent;     // the most frequent differences [0] and values [1]

static int predictors(uint8_t move) { return move == NO_MOVE ? 1 : PREDICTORS; }
static uint64_t with(const Widths *u, int pred, int move) {
  uint64_t w = u->w;
  if (has_e(move)) w = put_width(w, move >> 3, u->e);
  if (pred && move == DRIVER) return put_width(w, 0, u->x[pred - 1]);
  if (pred) { w = put_width(w, move & 7, u->x[pred - 1]); w = put_width(w, (move & 7) + 1, u->y[pred - 1]); }
  return w;
}

static int by_count(const void *a, const void *b) {
  const Widths *x = a, *y = b;
  return x->count != y->count ? (x->count > y->count ? -1 : 1) : memcmp(x, y, 24);
}

#define FREE_FIELD 0x7F                                       // in Candidate.w: a constant

#define EACH 200
#define AGAIN 3
#define SIZE_POOL 8192
typedef struct { Candidate *c; size_t n, cap; uint32_t *hash; } Pool;
static void add_candidate(Pool *p, Candidate c, int numbers) {  // once
  if (p->n == p->cap) return;
  uint32_t h = (uint32_t)(((c.w ^ c.k * 0x9E3779B97F4A7C15ull ^ c.mask * 77 ^ c.pred) * 0xC2B2AE3D27D4EB4Full) >> 40) & (4 * SIZE_POOL - 1);
  for (; p->hash[h]; h = (h + 1) & (4 * SIZE_POOL - 1)) { const Candidate *o = &p->c[p->hash[h] - 1]; if (o->w == c.w && o->k == c.k && o->mask == c.mask && o->pred == c.pred) return; }
  int s = SELECT; for (int j = 0; j < numbers; j++) { const int w = c.w >> 8 * j & 0xFF; s += w == FREE_FIELD ? 0 : w; }
  c.bits = (uint8_t)s;
  p->c[p->n++] = c; p->hash[h] = (uint32_t)p->n;
}
// The same, if its numbers are not too wide
static void add_line(Pool *p, Candidate c, int numbers) {
  for (int j = 0; j < numbers; j++) { const int w = c.w >> 8 * j & 0xFF; if (w != FREE_FIELD && w > WIDEST) return; }
  add_candidate(p, c, numbers);
}

typedef struct { const uint64_t *w, *k; const uint32_t *count; const uint8_t *cost; size_t m; } Lines;
static uint64_t gain_of(const Lines *l, const Candidate *c) {
  const uint64_t *w = l->w + c->pred * l->m, layout = c->w | HIGH, k = c->k, mask = c->mask;
  const int bits = c->bits;
  uint64_t s = 0;
  if (mask) for (size_t i = 0; i < l->m; i++) { const int save = l->cost[i] - bits; s += save > 0 && ((layout - w[i]) & HIGH) == HIGH && !((l->k[i] ^ k) & mask) ? (uint64_t)save * l->count[i] : 0; }
  else for (size_t i = 0; i < l->m; i++) { const int save = l->cost[i] - bits; s += (uint64_t)((save > 0 && ((layout - w[i]) & HIGH) == HIGH) ? save : 0) * l->count[i]; }
  return s;
}
static void take(const Lines *l, const Candidate *c, uint8_t *cost) {
  const uint64_t *w = l->w + c->pred * l->m;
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

// u: sorted by count. top: how many different lines count. word: what 4 bytes of Marlin's memory are worth, in bytes
static void fit(Heap *heap, Widths *u, size_t m, int numbers, int move, int spare, int cells, const Frequent *fr, int word, size_t top, Layouts *best) {
  best->n = best->nc = 0; best->abs = 0;
  if (m > top) {                                             // of the rare rest only some, counted more often
    const size_t some = top / 2;
    const uint32_t step = (uint32_t)((m - some) / (top - some) + 1);
    size_t to = some;
    for (size_t i = some + step / 2; i < m; i += step) { u[to] = u[i]; u[to++].count *= step; }
    m = to;
  }
  Pool p = { get(heap, SIZE_POOL * sizeof(Candidate)), 0, SIZE_POOL, get(heap, 4 * SIZE_POOL * sizeof(uint32_t)) };
  const int np = predictors((uint8_t)move);
  uint64_t *eff = get(heap, m * (np + 1) * sizeof(*eff)), *ks = eff + np * m;   // the widths with every predictor; the constants
  uint32_t *count = get(heap, m * sizeof(*count));
  uint8_t *cost = get(heap, 2 * m), *others = cost + m;
  const Lines l = { eff, ks, count, cost, m };
  for (size_t i = 0; i < m; i++) { count[i] = u[i].count; ks[i] = u[i].k; }
  for (int pred = 0; pred < np; pred++) {
    for (size_t i = 0; i < m; i++) eff[pred * m + i] = with(&u[i], pred, move);
    for (size_t i = 0, from = p.n; i < m && p.n < from + EACH; i++) add_line(&p, (Candidate){ .w = eff[pred * m + i], .pred = (uint8_t)pred }, numbers);
  }
  if (fr) for (size_t i = 0; i < m && i < 60 && p.n < SIZE_POOL - 1000; i++) {   // the constants of the most frequent lines
    int kinds = 1; for (int j = 0; j < numbers; j++) kinds *= 3;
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
  uint64_t plain = 0, *most_gain = get(heap, (p.n + 1) * sizeof(*most_gain));
  for (size_t i = 0; i < m; i++) { plain += (uint64_t)u[i].bytes * 8 * u[i].count; const int c = u[i].bytes * 8 + SELECT; cost[i] = (uint8_t)(c > 255 ? 255 : c); }
  Candidate taken[LAYOUTS];
  int have = 0, used = 0;                                   // used: bytes in the record
  int64_t head = 0;
  for (size_t c = 0; c < p.n; c++) most_gain[c] = gain_of(&l, &p.c[c]);
  for (; have < LAYOUTS && (have + 1) * numbers <= cells && used + layout_size(numbers) <= spare; have++) {   // always the one that saves the most, with those before
    int64_t most = 0; size_t pick = 0; int pick_bytes = 0;
    // gains only get smaller: look at one again only if what it saved before is more than the best one now
    for (size_t c = 0; c < p.n; c++) {
      if ((int64_t)most_gain[c] <= most) continue;
      if (have) most_gain[c] = gain_of(&l, &p.c[c]);
      if ((int64_t)most_gain[c] <= most) continue;
      Layouts y = *best; int bytes = layout_size(numbers);
      if (p.c[c].mask) for (int j = 0; j < numbers; j++) if (p.c[c].mask >> 8 * j & 0xFF) const_of(&y, fr, &p.c[c], j, &bytes);
      if (used + bytes > spare) continue;
      const int64_t g = (int64_t)most_gain[c] - 8 * (bytes + 1 + word * (1 + y.nc - best->nc));
      if (g > most) { most = g; pick = c; pick_bytes = bytes; }
    }
    if (!most) break;
    const Candidate *c = &p.c[pick];
    int none = 0;
    for (int j = 0; j < numbers; j++) if (c->mask >> 8 * j & 0xFF) const_of(best, fr, c, j, &none);
    used += pick_bytes; head += 8 * pick_bytes;
    taken[have] = *c;
    take(&l, c, cost);
  }
  best->n = (uint8_t)have;
  if (have) for (int again = 0, better = 1; better && again < AGAIN; again++) {  // each one a bit wider or narrower, with the others as they are
    better = 0;
    for (int h = 0; h < have; h++) {
      for (size_t i = 0; i < m; i++) { const int c = u[i].bytes * 8 + SELECT; others[i] = (uint8_t)(c > 255 ? 255 : c); }
      for (int g = 0; g < have; g++) if (g != h) take(&l, &taken[g], others);
      const Lines o = { eff, ks, count, others, m };
      uint64_t now = gain_of(&o, &taken[h]);
      for (int more = 1; more;) {
        more = 0;
        const Candidate c = taken[h];
        for (int x = 0; x < numbers; x++) for (int y = x; y < numbers; y++) for (int dx = -2; dx <= 2; dx++) for (int dy = -2; dy <= 2; dy++) {
          if (x == y && dy) continue;
          const int wx = (int)(c.w >> 8 * x & 0xFF), wy = (int)(c.w >> 8 * y & 0xFF);
          if ((dx && wx == FREE_FIELD) || (dy && wy == FREE_FIELD) || !(dx | dy)) continue;
          if (wx != FREE_FIELD && (wx + dx < 0 || wx + dx > WIDEST)) continue;
          if (wy != FREE_FIELD && (wy + dy < 0 || wy + dy > WIDEST)) continue;
          Candidate q = c; q.w += (uint64_t)(int64_t)dx * (1ull << 8 * x) + (uint64_t)(int64_t)dy * (1ull << 8 * y); q.bits = (uint8_t)(c.bits + dx + dy);
          const uint64_t g = gain_of(&o, &q);
          if (g > now) { now = g; taken[h] = q; more = better = 1; }
        }
      }
    }
  }
  for (size_t i = 0; i < m; i++) { const int c = u[i].bytes * 8 + SELECT; cost[i] = (uint8_t)(c > 255 ? 255 : c); }
  for (int h = 0; h < have; h++) take(&l, &taken[h], cost);
  uint64_t now = (uint64_t)head + 32;
  for (size_t i = 0; i < m; i++) now += (uint64_t)cost[i] * u[i].count;
  if (now >= plain) best->n = best->nc = 0;
  for (int h = 0; h < best->n; h++) {
    const Candidate *c = &taken[h]; int none = 0;
    best->pred[h] = c->pred; best->bits[h] = c->bits; best->fast[h] = c->w;
    for (int j = 0; j < numbers; j++) best->w[h][j] = (uint8_t)(c->mask >> 8 * j & 0xFF ? 32 + (unsigned)const_of(best, fr, c, j, &none) : c->w >> 8 * j & 0xFF);
    for (int j = 0; j < numbers; j++) if (best->w[h][j] == 31) best->w[h][j] = 0;
  }
  release(most_gain); release(cost); release(count); release(eff); release(p.hash); release(p.c);
}

// The layout for a line, or -1: as bytes. d, v: its differences and numbers, for the constants
static int pick_layout(const Layouts *y, const Widths *w, int numbers, int move, const int32_t *d, const int32_t *v, int *bits) {
  int best = -1, size = w->bytes * 8 + SELECT + 1;
  for (int h = 0; h < y->n; h++) {
    if (y->bits[h] >= size || !in_layout(with(w, y->pred[h], move), y->fast[h])) continue;
    int ok = 1;
    if (d && move == NO_MOVE) for (int j = 0; j < numbers && ok; j++) {
      const int k = y->w[h][j];
      if (!k) ok = !d[j]; else if (k >= 32) ok = (y->abs >> (k - 32) & 1 ? v[j] : d[j]) == y->c[k - 32];
    }
    if (ok) { best = h; size = y->bits[h]; }
  }
  *bits = best < 0 ? size - 1 : size;
  return best;
}

static void line_widths(const int32_t *d, int numbers, int move, const Look *k, Widths *w) {
  memset(w, 0, sizeof(*w));
  w->count = 1;
  for (int j = 0; j < numbers; j++) { w->w |= (uint64_t)width_of(d[j]) << 8 * j; w->bytes += (uint8_t)value_size(d[j]); }
  if (has_e(move)) w->e = (uint8_t)width_of(minus(d[move >> 3], k->e));
  for (int p = 1; p < predictors(move); p++) {
    if (move == DRIVER) { w->x[p - 1] = (uint8_t)width_of(minus(d[0], k->x[p])); continue; }
    w->x[p - 1] = (uint8_t)width_of(minus(d[move & 7], k->x[p]));
    w->y[p - 1] = (uint8_t)width_of(minus(d[(move & 7) + 1], k->y[p]));
  }
}

// The different lines of a text, counted. u stays in order, so that its numbers can be kept
#define HASH_WIDTHS(w_) ((uint32_t)(((w_)->w * 0x9E3779B97F4A7C15ull ^ ((w_)->k * 31 + more_of(w_)) * 0xC2B2AE3D27D4EB4Full) >> 32))
static uint64_t more_of(const Widths *w) { uint64_t m; memcpy(&m, &w->bytes, 8); return m; }     // bytes to y
static int by_value(const void *a, const void *b) { const int32_t x = *(const int32_t*)a, y = *(const int32_t*)b; return (x > y) - (x < y); }
typedef struct { Widths *u; uint32_t n, *at, size; } Table;
static uint32_t count_widths(Heap *heap, Table *t, const Widths *w) {
  if (2 * t->n >= t->size) {
    const uint32_t size = t->size ? 4 * t->size : 64;
    t->u = bigger(heap, t->u, t->n * sizeof(Widths), size / 2 * sizeof(Widths));
    release(t->at); t->at = get(heap, size * sizeof(*t->at)); t->size = size;
    for (uint32_t i = 0; i < t->n; i++) { uint32_t h = HASH_WIDTHS(&t->u[i]) & (size - 1); while (t->at[h]) h = (h + 1) & (size - 1); t->at[h] = i + 1; }
  }
  uint32_t h = HASH_WIDTHS(w) & (t->size - 1);
  for (; t->at[h]; h = (h + 1) & (t->size - 1)) {
    Widths *o = &t->u[t->at[h] - 1];
    if (!memcmp(o, w, 24)) { o->count += w->count; return t->at[h] - 1; }
  }
  t->u[t->n] = *w; t->at[h] = ++t->n;
  return t->n - 1;
}


// the differences and values that come often, for the texts that are no moves
static Frequent *find_frequent(const Plan *p, const File *f) {
  enum { SAMPLE = 4096 };
  Frequent *fr = get(f->heap, (f->texts + 1) * sizeof(*fr));
  uint32_t *first = get(f->heap, (f->texts + 1) * sizeof(*first)), *seen = get(f->heap, (f->texts + 1) * sizeof(*seen));
  uint32_t total = 0;
  for (int32_t i = 0; i < f->texts; i++) { first[i] = total; if (f->text[i].move == NO_MOVE && f->text[i].numbers && f->text[i].count >= 4) total += f->text[i].count < SAMPLE ? f->text[i].count : SAMPLE; }
  first[f->texts] = total;
  uint32_t *at = get(f->heap, (total + 1) * sizeof(*at));
  for (size_t i = 0; i < p->n; i++) {
    const Event *e = &p->e[i];
    if (e->kind != E_LINE) continue;
    const uint32_t room = first[e->text + 1] - first[e->text];
    if (!room) continue;
    const uint32_t step = (f->text[e->text].count + room - 1) / room, k = seen[e->text]++;
    if (k % step == 0 && k / step < room) at[first[e->text] + k / step] = e->at + 1;
  }
  int32_t *v = get(f->heap, SAMPLE * sizeof(*v));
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

typedef struct { Table *t; uint32_t *row; Frequent *fr; } Study;                       // row: for each event, which of the different lines of its text

static void study(const Plan *p, const File *f, Study *s) {
  s->t = get(f->heap, (f->texts + 1) * sizeof(*s->t));
  s->row = get(f->heap, (p->n + 1) * sizeof(*s->row));
  s->fr = find_frequent(p, f);
  Move m; start_moves(&m);
  for (size_t i = 0; i < p->n; i++) {
    const Event *e = &p->e[i];
    if (e->kind == E_DEFINE) defined(&m, f->text[e->text].move, p->slope);
    if (e->kind == E_BACK) m.back = e->at;
    if (e->kind != E_LINE) continue;
    const Text *x = &f->text[e->text];
    if (!x->numbers) continue;
    const int32_t *d = p->d + e->at;
    Look k; Widths w;
    look(&m, d, x->move, &k);
    line_widths(d, x->numbers, x->move, &k, &w);
    go_on(&m, &k, d, x->move);
    if (x->move == NO_MOVE) for (int j = 0; j < x->numbers; j++) {
      const Frequent *q = &s->fr[e->text];
      for (int a = 0; a < 2; a++) for (int g = 0; g < q->n[j][a]; g++) if (q->v[j][a][g] == (a ? p->v : p->d)[e->at + j]) { w.k |= (uint64_t)(g + 1) << (8 * j + 4 * a); break; }
    }
    s->row[i] = count_widths(f->heap, &s->t[e->text], &w);
  }
}

static int spare_of(const Text *x) { return RECORD - 8 - x->len - x->numbers - (x->move == DRIVER ? 3 : 0); }   // bytes for layouts and constants

// The best layouts for text i, by its lines or by `count` of each of them
static void fit_text(const File *f, const Study *s, int32_t i, const uint32_t *count, int constants, int word, size_t top, Layouts *lay) {
  const Table *t = &s->t[i];
  const Text *x = &f->text[i];
  uint32_t n = 0, lines = 0;
  lay->n = lay->nc = 0;
  Widths *u = get(f->heap, (t->n + 1) * sizeof(*u));
  for (uint32_t k = 0; k < t->n; k++) { u[n] = t->u[k]; if (count) u[n].count = count[k]; if (u[n].count) lines += u[n++].count; }
  if (lines >= 4) { qsort(u, n, sizeof(*u), by_count); fit(f->heap, u, n, x->numbers, x->move, spare_of(x), CELLS, s->fr && constants ? &s->fr[i] : NULL, word, top, lay); }
  release(u);
}

// clones. A template of which all numbers are shared may be in two slots, each with its own follower and layouts. Which
// line goes to which: by the cheapest way through all lines (Viterbi). Adds texts to the file, and gives the lines to them.
enum { CLONED = CLONES };
typedef struct { int32_t text; uint32_t *cost[2], *count[2]; Layouts lay[2]; } Pair;    // cost: bits of each different line

static void line_costs(const File *f, const Study *s, Pair *q) {
  const Text *x = &f->text[q->text];
  if (x->numbers) for (int c = 0; c < 2; c++) for (uint32_t k = 0; k < s->t[q->text].n; k++) { int bits; pick_layout(&q->lay[c], &s->t[q->text].u[k], x->numbers, x->move, NULL, NULL, &bits); q->cost[c][k] = (uint32_t)bits; }
}

// Returns how many texts were cloned
static int split(const Plan *p, File *f, const Study *s, Layouts *lay, int most) {
  Pair q[CLONED + 1]; int nq = 0;
  size_t lines = 0;
  uint32_t *count = get(f->heap, (f->texts + 1) * sizeof(*count));
  int8_t *which = get(f->heap, f->texts + 1); memset(which, -1, f->texts + 1);
  uint8_t *mine = get(f->heap, p->n + 1);                    // for each event: the second one?
  for (size_t i = 0; i < p->n; i++) if (p->e[i].kind == E_LINE) { lines++; count[p->e[i].text]++; }
  while (nq < most) {
    int32_t b = -1;
    for (int32_t i = 0; i < f->texts; i++) {
      const Text *x = &f->text[i];
      int own = 0;
      for (int j = 0; j < x->numbers; j++) { const uint8_t c = x->letter[j]; own |= !(x->text[0] == 'G' && (c == 'X' || c == 'Y' || c == 'E') && !memchr(x->letter, c, j)); }
      if (!own && (!x->numbers || x->move != NO_MOVE) && which[i] < 0 && count[i] >= 100 && count[i] * 50ull > lines && (b < 0 || count[i] > count[b])) b = i;
    }
    if (b < 0) break;
    const uint32_t n = s->t[b].n + 1;
    memset(&q[nq], 0, sizeof(q[0]));
    q[nq].text = b; which[b] = (int8_t)nq;
    for (int c = 0; c < 2; c++) { q[nq].cost[c] = get(f->heap, n * sizeof(uint32_t)); q[nq].count[c] = get(f->heap, n * sizeof(uint32_t)); }
    nq++;
  }
  release(count);
  if (!nq) { release(which); release(mine); return 0; }
  // the start: by what comes after the line
  const int32_t texts = f->texts;
  for (int j = 0; j < nq; j++) {
    uint32_t *after = get(f->heap, (texts + 1) * sizeof(*after));
    int32_t first = 0, next = -1;
    for (size_t i = 0; i + 1 < p->n; i++) if (p->e[i].kind == E_LINE && p->e[i].text == q[j].text && p->e[i + 1].kind == E_LINE) after[p->e[i + 1].text]++;
    for (int32_t i = 1; i < texts; i++) if (after[i] > after[first]) first = i;
    for (int32_t i = 0; i < texts; i++) if (i != first && after[i] && (next < 0 || after[i] > after[next])) next = i;
    for (size_t i = 0; i + 1 < p->n; i++) if (p->e[i].kind == E_LINE && p->e[i].text == q[j].text) mine[i] = p->e[i + 1].kind == E_LINE && p->e[i + 1].text == next;
    release(after);
  }
  // state: text * 2 + which one
  int32_t *follower = get(f->heap, 2 * texts * sizeof(*follower));
  uint32_t *pairs = get(f->heap, 2 * texts * (2 * CLONED + 1) * sizeof(*pairs)), *best = get(f->heap, 2 * texts * sizeof(*best));
  uint8_t *from = get(f->heap, p->n + 1);
#define SAME 2             // bits: the next line of a run
#define OTHER 8            // and of a new one
#define ROUNDS 2
  for (int round = 0; ; round++) {
    for (int j = 0; j < nq; j++) for (int c = 0; c < 2; c++) memset(q[j].count[c], 0, s->t[q[j].text].n * sizeof(uint32_t));
    for (size_t i = 0; i < p->n; i++) if (p->e[i].kind == E_LINE && which[p->e[i].text] >= 0 && f->text[p->e[i].text].numbers) q[which[p->e[i].text]].count[mine[i]][s->row[i]]++;
    for (int j = 0; j < nq; j++) {
      if (f->text[q[j].text].numbers) for (int c = 0; c < 2; c++) fit_text(f, s, q[j].text, q[j].count[c], 0, 0, round == ROUNDS ? 2000 : 300, &q[j].lay[c]);
      line_costs(f, s, &q[j]);
    }
    // followers: of a state, the one that comes most often. A hash of pairs
    {
      enum { H = 4096 };
      typedef struct { int32_t a, b; uint32_t n; } Next;
      Next *h = get(f->heap, H * sizeof(*h)); int full = 0;
      memset(best, 0, 2 * texts * sizeof(*best));
      for (int32_t i = 0; i < 2 * texts; i++) follower[i] = i;
      for (size_t i = 1; i < p->n && full < H / 2; i++) if (p->e[i].kind == E_LINE && p->e[i - 1].kind == E_LINE) {
        const int32_t a = p->e[i - 1].text * 2 + mine[i - 1], b = p->e[i].text * 2 + mine[i];
        uint32_t k = ((uint32_t)a * 0x9E3779B1u ^ (uint32_t)b * 0x85EBCA77u) >> 20;
        while (h[k].n && (h[k].a != a || h[k].b != b)) k = (k + 1) & (H - 1);
        if (!h[k].n) { h[k].a = a; h[k].b = b; full++; }
        if (++h[k].n > best[a]) { best[a] = h[k].n; follower[a] = b; }
      }
      release(h);
    }
    if (round == ROUNDS) break;
    uint64_t sum[2] = { 0, 1ull << 60 };
    int32_t last = -1;                                       // the text of the line before, -1: no line
    for (size_t i = 0; i < p->n; i++) {
      const Event *e = &p->e[i];
      if (e->kind != E_LINE) { from[i] = sum[1] < sum[0]; if (sum[1] < sum[0]) sum[0] = sum[1]; sum[1] = 1ull << 60; last = -1; continue; }
      const int j = which[e->text];
      uint64_t to[2] = { 1ull << 60, 1ull << 60 }; uint8_t w = 0;
      for (int c = 0; c <= (j >= 0); c++) {
        const uint64_t a = sum[0] + (last >= 0 && follower[2 * last] == 2 * e->text + c ? SAME : OTHER), b = sum[1] + (last >= 0 && follower[2 * last + 1] == 2 * e->text + c ? SAME : OTHER);
        if (b < a) w |= (uint8_t)(1 << c);
        to[c] = (b < a ? b : a) + (j >= 0 && f->text[e->text].numbers ? q[j].cost[c][s->row[i]] : 0);
      }
      from[i] = w; sum[0] = to[0]; sum[1] = to[1]; last = e->text;
    }
    int c = sum[1] < sum[0];
    for (size_t i = p->n; i--;) { mine[i] = (uint8_t)c; c = from[i] >> c & 1; }
  }
  release(from); release(best); release(pairs);
  release(follower);
  // the new texts
  f->text = bigger(f->heap, f->text, texts * sizeof(Text), (texts + nq + 1) * sizeof(Text));
  for (int j = 0; j < nq; j++) { f->text[texts + j] = f->text[q[j].text]; lay[q[j].text] = q[j].lay[0]; lay[texts + j] = q[j].lay[1]; }
  for (size_t i = 0; i < p->n; i++) if (p->e[i].kind == E_LINE && mine[i]) f->line[p->e[i].line].text = texts + which[p->e[i].text];
  f->texts += nq;
  for (int j = 0; j < nq; j++) for (int c = 0; c < 2; c++) { release(q[j].cost[c]); release(q[j].count[c]); }
  release(which); release(mine);
  return nq;
}

// The next line of the same text, for every line
static void link_lines(File *f) {
  int32_t *next = get(f->heap, (f->texts + 1) * sizeof(*next));
  for (int32_t i = 0; i < f->texts; i++) { next[i] = NEVER; f->text[i].count = 0; }
  for (size_t i = f->lines; i--;) { Line *l = &f->line[i]; if (l->text < 0) continue; l->next = next[l->text]; next[l->text] = (int32_t)i; f->text[l->text].count++; }
  release(next);
}


// Does a number in a comment (";WIDTH:0.45") say how far E goes? Then factor = its value * slope + something, and
// Marlin keeps the factor right without learning it again. Sets that text's move to DRIVER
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
      int64_t now = number->v;
      for (int j = number->decimals; j < f->text[driver].decimals; j++) now *= 10;
      const int32_t change = (int32_t)(now - v);
      Look k; look(&m, &change, DRIVER, &k); go_on(&m, &k, &change, DRIVER);
      *more += value_size(change) - value_size(d[0]);
      v = now;
      continue;
    }
    const uint8_t move = f->text[e->text].move;
    if (!has_e(move)) continue;
    Look k; look(&m, d, move, &k); go_on(&m, &k, d, move);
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
static int find_driver(Plan *p, File *f) {
  p->driver = -1; p->slope = 0;
  int32_t *slopes = get(f->heap, (p->n + 1) * sizeof(*slopes));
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
    if (b + 64 < none && b < best) { best = b; p->driver = c; p->slope = slopes[n / 2]; }
  }
  release(slopes);
  if (p->driver < 0) return 0;
  f->text[p->driver].move = DRIVER;
  return 1;
}

// ---- the records

static int value64(uint8_t c) {
  return c >= 'A' && c <= 'Z' ? c - 'A' : c >= 'a' && c <= 'z' ? c - 'a' + 26 : is_digit(c) ? c - '0' + 52 : c == '+' ? 62 : c == '/' ? 63 : -1;
}

typedef struct { uint8_t *o; uint64_t bits; int n; } Bits;                             // lowest bits first
static void write_bits(Bits *b, uint32_t v, int n) {
  b->bits |= (uint64_t)(n < 32 ? v & ((1u << n) - 1) : v) << b->n;
  for (b->n += n; b->n >= 8; b->n -= 8) { *b->o++ = (uint8_t)b->bits; b->bits >>= 8; }
}
static void fill_byte(Bits *b) { if (b->n) { *b->o++ = (uint8_t)b->bits; b->bits = 0; b->n = 0; } }
static uint8_t *put_const(uint8_t *o, int32_t v, int abs) {
  for (int k = 0; k < 32; k += 8) *o++ = (uint8_t)(((uint32_t)v << 1 | (uint32_t)abs) >> k);
  return o;
}

static void put_line(Bits *o, const int32_t *d, const int32_t *v, const Text *x, const Layouts *y, Move *m) {
  Look k; Widths w;
  int h = -1, bits;
  if (!x->numbers) return;
  look(m, d, x->move, &k);
  if (y->n) {
    line_widths(d, x->numbers, x->move, &k, &w);
    h = pick_layout(y, &w, x->numbers, x->move, d, v, &bits);
    write_bits(o, (uint32_t)(h < 0 ? LAYOUTS : h), SELECT);
    if (h >= 0) {
      int32_t rest[NUMBERS];
      const int pred = y->pred[h];
      memcpy(rest, d, x->numbers * sizeof(*d));
      if (has_e(x->move)) rest[x->move >> 3] = minus(rest[x->move >> 3], k.e);
      if (pred && x->move == DRIVER) rest[0] = minus(rest[0], k.x[pred]);
      else if (pred) { int32_t *xy = rest + (x->move & 7); xy[0] = minus(xy[0], k.x[pred]); xy[1] = minus(xy[1], k.y[pred]); }
      for (int j = 0; j < x->numbers; j++) if (y->w[h][j] && y->w[h][j] < 32) write_bits(o, (uint32_t)rest[j], y->w[h][j]);
    }
  }
  go_on(m, &k, d, x->move);
  if (h < 0) for (int j = 0; j < x->numbers; j++) {
    int64_t u = d[j], half = 64;
    int b = 1;
    while (u < -half || u >= half) { half <<= 7; b++; }
    for (u += half; b--; u >>= 7) write_bits(o, (uint32_t)((u & 0x7F) | (b ? 0x80 : 0)), 8);
  }
}

// bits 0-3: digits before the '.', TRIM, NO_ZERO, 6: FRESH, 7: not SHARED
static uint8_t format_byte(uint8_t f) {
  const int decimals = f & 0x0F;
  return (uint8_t)((DIGITS - decimals) | (decimals ? f & (TRIM | NO_ZERO) : 0) | (f & FRESH ? 0x40 : 0) | (f & SHARED ? 0 : 0x80));
}

static int best_of(const uint32_t *c, int n) { int b = 0; for (int j = 1; j < n; j++) if (c[j] > c[b]) b = j; return b; }

// A line as what is not the same as in the last one. Returns its size, 0: it can not go that way
typedef struct { uint8_t line[64]; } Front;
static int put_front(uint8_t *to, Front *f, const uint8_t *s, int len, int keep, int more) {   // more: the line goes on
  int body = len - 1, k = 0, flags = 0;
  if (more) { flags = 0xC0; body = len; }
  else if (len > LONGEST || len < 1 || s[body] != '\n') return 0;
  for (int j = 0; j < len && !more; j++) if (s[j] >= 0x80) flags = 0x40;
  if (flags == 0x40) body = len;
  else if (!more) {
    if (body && s[body - 1] == '\r') { body--; flags = 0x80; }
    if (!body) { body = len; flags = 0; }                    // nothing else: the end itself
  }
  while (k < 63 && k < body - 1 && f->line[k] == s[k]) k++;
  if (body - k > RECORD - 6) return 0;
  *to = (uint8_t)(k | flags);
  memcpy(to + 1, s + k, body - k);
  if (flags != 0x40) to[body - k] |= 0x80;
  for (int j = k; j < body && j < keep; j++) if (s[j] != HOLE) f->line[j] = s[j];
  return 1 + body - k;
}

static void start(Bits *b, uint8_t kind) { write_bits(b, kind, 8); fill_byte(b); }     // of a record: what follows is at whole bytes

static uint8_t *put_records(const Plan *p, const File *f, const Layouts *lay, const uint8_t *in, size_t n, size_t *size) {
  size_t most = 2 * n + 16;                                  // texts, and a line: a byte, layout, up to 5 bytes for a number
  for (size_t i = 0; i < p->n; i++) most += p->e[i].kind == E_DEFINE ? RECORD : p->e[i].kind == E_FORMAT ? 4 : 2;
  // follow: for every definition, the slot that comes most often after it
  uint8_t *follow = get(f->heap, p->n + 1);
  uint8_t * const out = malloc(most + 5 * p->nd);            // for the caller: not in the heap
  if (!out) longjmp(f->heap->none_left, 1);
  {
    uint32_t c[SLOTS][SLOTS] = {{0}};
    size_t def[SLOTS]; memset(def, 0xFF, sizeof(def));
    for (size_t i = 0; i < p->n; i++) {
      const Event *e = &p->e[i];
      if (e->kind == E_DEFINE) {
        if (def[e->slot] != (size_t)-1) follow[def[e->slot]] = (uint8_t)best_of(c[e->slot], SLOTS);
        def[e->slot] = i; memset(c[e->slot], 0, sizeof(c[0]));
      }
      else if (i && e->kind == E_LINE && e[-1].kind == E_LINE) c[e[-1].slot][e->slot]++;
    }
    for (int s = 0; s < SLOTS; s++) if (def[s] != (size_t)-1) follow[def[s]] = (uint8_t)best_of(c[s], SLOTS);
  }
  Front front = {{0}};
  Bits b = { out, 0, 0 };
  uint8_t *text = NULL, *lines = NULL, *lines64 = NULL;  // the size of the open TEXT, FRONT or BASE64
  int now[SLOTS] = {0};
  Move m; start_moves(&m);
  size_t at = 0; int32_t line = 0;                           // where that line starts in the input
  write_bits(&b, START, 8);
  for (size_t i = 0; i < p->n; i++) {
    const Event *e = &p->e[i];
    if (e->kind == E_LINE) {
      int r = 1;
      while (r < 256 && i + r < p->n && e[r].kind == E_LINE && e[r].slot == now[e[r - 1].slot]) r++;
      write_bits(&b, (uint32_t)((r > 6 ? 6 : r - 1) << 5 | e->slot), 8);
      if (r > 6) write_bits(&b, (uint32_t)r, 8);
      for (int k = 0; k < r; k++) put_line(&b, p->d + e[k].at, p->v + e[k].at, &f->text[e[k].text], &lay[e[k].text], &m);
      i += r - 1; text = lines = lines64 = NULL;
      continue;
    }
    if (e->kind != E_TEXT) text = lines = lines64 = NULL;
    if (e->kind == E_FORMAT) { start(&b, NEW_FORMAT); *b.o++ = (uint8_t)(e->slot | e->k << 5); *b.o++ = format_byte(e->format[0]); continue; }
    if (e->kind == E_BACK) { start(&b, (uint8_t)(BACK | (e->at - 1) >> 8)); *b.o++ = (uint8_t)(e->at - 1); m.back = e->at; continue; }
    if (e->kind == E_TOP) { start(&b, NEW_FORMAT); *b.o++ = 0xE0; *b.o++ = e->k; continue; }
    if (e->kind == E_DEFINE) {
      const Text *x = &f->text[e->text];
      const Layouts *y = &lay[e->text];
      const int layouts = x->numbers ? y->n : 0;
      now[e->slot] = follow[i];
      start(&b, NEW_TEMPLATE); *b.o++ = (uint8_t)(e->slot | layouts << 5); *b.o++ = (uint8_t)e->place; *b.o++ = (uint8_t)(follow[i] | (x->move != NO_MOVE) << 5 | (layouts && y->nc) << 6 | (e->place >> 8) << 7);
      b.o += put_front(b.o, &front, x->text, x->len, 0, 0);
      for (int j = 0; j < x->numbers; j++) *b.o++ = format_byte(e->format[j]);
      if (layouts && y->nc) *b.o++ = y->nc;
      if (x->move == DRIVER) for (int k = 0; k < 32; k += 8) *b.o++ = (uint8_t)((uint32_t)p->slope >> k);
      else if (x->move != NO_MOVE) *b.o++ = x->move;
      defined(&m, x->move, p->slope);
      for (int h = 0; h < layouts; h++) {
        uint32_t word = y->pred[h];
        for (int j = 0; j < x->numbers; j++) {
          const int w = y->w[h][j];
          word |= (uint32_t)(!w ? 14 : w >= 32 ? w - 31 : 32 - w) << (2 + 5 * j);
        }
        for (int k = 0; k < layout_size(x->numbers); k++) *b.o++ = (uint8_t)(word >> 8 * k);
      }
      for (int k = 0; k < y->nc && layouts; k++) b.o = put_const(b.o, y->c[k], y->abs >> k & 1);
      continue;
    }
    for (; line < e->line; line++) at = (size_t)((const uint8_t*)memchr(in + at, '\n', n - at) - in) + 1;
    const uint8_t *s = in + at, *nl = memchr(s, '\n', n - at);
    const size_t len = nl ? (size_t)(nl - s) + 1 : n - at;
    size_t m64 = 0;
    if (nl && len > 20 && s[0] == ';' && s[1] == ' ') {
      const size_t eol = 1 + (s[len - 2] == '\r');
      m64 = len - 2 - eol;
      if (m64 > 80) m64 = 0;
      for (size_t j = 0; j < m64; j++) if (value64(s[2 + j]) < 0) { m64 = 0; break; }
    }
    if (m64) {
      const uint8_t chars = (uint8_t)(m64 | (s[len - 2] == '\r' ? 0x80 : 0));
      if (!lines64 || lines64[1] != chars || *lines64 == 255) { start(&b, BASE64); lines64 = b.o; *b.o++ = 0; *b.o++ = chars; }
      ++*lines64;
      uint32_t bits = 0; int have = 0;
      for (size_t j = 0; j < m64; j++) { bits = bits << 6 | (uint32_t)value64(s[2 + j]); have += 6; if (have >= 8) { have -= 8; *b.o++ = (uint8_t)(bits >> have); } }
      if (have) *b.o++ = (uint8_t)(bits << (8 - have));
      text = lines = NULL;
      continue;
    }
    lines64 = NULL;
    uint8_t to[RECORD + 2]; const Front was = front;
    const int k = put_front(to, &front, s, (int)(len < 1000 ? len : 1000), sizeof(front.line), 0), open = !lines || *lines == 255;
    if (k && k + 2 * open <= (int)len + 2 * !text) {
      if (open) { start(&b, FRONT); lines = b.o; *b.o++ = 0; }
      ++*lines; memcpy(b.o, to, k); b.o += k; text = NULL;
      continue;
    }
    front = was;
    int plain = nl != NULL && len < 5000;                    // a long line: in pieces
    for (size_t j = 0; j < len && plain; j++) plain = s[j] < 0x80;
    if (plain) {
      for (size_t j = 0; j < len;) {
        const int left = (int)(len - j), more = left > RECORD - 6;
        if (!lines || *lines == 255) { start(&b, FRONT); lines = b.o; *b.o++ = 0; }
        ++*lines;
        b.o += put_front(b.o, &front, s + j, more ? RECORD - 6 : left, sizeof(front.line), more);
        j += more ? RECORD - 6 : (size_t)left;
      }
      text = NULL;
      continue;
    }
    lines = NULL;
    for (size_t j = 0; j < len;) {
      if (!text || *text == RECORD - 4) { start(&b, TEXT); text = b.o; *b.o++ = 0; }
      size_t q = RECORD - 4u - *text; if (q > len - j) q = len - j;
      memcpy(b.o, s + j, q); *text += (uint8_t)q; b.o += q; j += q;
    }
  }
  release(follow);
  if (b.n) { write_bits(&b, NOTHING, 8 - b.n); }
  *size = (size_t)(b.o - out);
  return out;
}

// Is E relative? By the numbers, and not by M82 and M83: it only has to predict well, and files may say it wrong. E that often
// goes down is relative. For each line; groups of up to 200 moves
static uint8_t *find_relative(const File *f) {
  uint8_t *relative = get(f->heap, f->lines + 1);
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
    int64_t e = n->v;
    for (int k = n->decimals; k < 6; k++) e *= 10;
    if (e > 0) { if (e < last) down++; else up++; last = e; }
  }
  return relative;
}

// ---- the ring: how many moves back predictor 2 looks, for every move. A search over time: each state is a distance D, and a change of
// D costs HINT bits. The candidates for D come from hashes of the old moves: by where they started, and by their vector and the
// one before. Then BACK records go in front of the moves where D changes.
// How hard it looks. states; new D for each move; old moves looked at for each hash; cells around the move;
// the bits that a new D must be able to save in this move
typedef struct { int beam, found, looks, cells, worth; } Effort;
#define BEAM 6             // the most states
#define FOUND 4            // the most new D
static const Effort hard = { BEAM, FOUND, 8, 4, 1 }, quick = { 3, 2, 4, 1, 12 };
#define HINT 26            // what a change of D costs: the record, and the run that it cuts
#define HSIZE 65536
typedef struct { uint32_t event; int32_t dx, dy, x, y; } Mv;
typedef struct { uint32_t cost; uint16_t back, from; } State;
typedef struct { uint16_t back, from; } Step;

static uint32_t cell_hash(int32_t x, int32_t y) { return ((uint32_t)x * 73856093u ^ (uint32_t)y * 19349663u) >> 16 & (HSIZE - 1); }
static uint32_t vector_hash(const Mv *m, const Mv *before) {
  return ((uint32_t)(m->dx >> 5) * 2654435761u ^ (uint32_t)(m->dy >> 5) * 19349663u ^ (uint32_t)(before->dx >> 5) * 73856093u ^ (uint32_t)(before->dy >> 5) * 83492791u) >> 16 & (HSIZE - 1);
}

// What a move costs: `plain` without the ring, and with a D whose vector is off by wx, wy bits: n layouts that would
// take it, worked out once, so that each D is only a few comparisons. n = 255: there are no layouts yet
typedef struct { int32_t dx, dy; uint8_t plain, least, n, wx[LAYOUTS], wy[LAYOUTS], bits[LAYOUTS]; } Cost;
static void costs(Cost *c, const Mv *m, const Widths *w, const Text *x, const Layouts *lay) {
  const int X = x->move & 7;
  c->dx = m->dx; c->dy = m->dy; c->n = 0;
  const uint64_t u = with(w, 0, x->move);          // E predicted
  int best = w->bytes * 8 + (lay && lay->n ? SELECT : 0), least;
  if (lay) {
    for (int k = 0; k < lay->n; k++) if (lay->pred[k] != 2 && lay->bits[k] < best && in_layout(with(w, lay->pred[k], x->move), lay->fast[k])) best = lay->bits[k];
    least = best;
    for (int k = 0; k < lay->n; k++) {
      if (lay->pred[k] != 2 || lay->bits[k] >= best || !in_layout(put_width(put_width(u, X, 0), X + 1, 0), lay->fast[k])) continue;
      c->wx[c->n] = lay->w[k][X]; c->wy[c->n] = lay->w[k][X + 1]; c->bits[c->n++] = lay->bits[k];
      if (lay->bits[k] < least) least = lay->bits[k];
    }
  }
  else {
    int fixed = SELECT;
    for (int pred = 0; pred < 2; pred++) {
      const uint64_t v = with(w, pred, x->move);
      int bits = SELECT;
      for (int j = 0; j < x->numbers; j++) bits += v >> 8 * j & 0xFF;
      if (bits < best) best = bits;
    }
    for (int j = 0; j < x->numbers; j++) if (j != X && j != X + 1) fixed += u >> 8 * j & 0xFF;
    c->n = 255; c->wx[0] = (uint8_t)fixed;
    least = fixed + 4 < best ? fixed + 4 : best;
  }
  c->plain = (uint8_t)best; c->least = (uint8_t)least;
}
static inline int back_cost(const Cost *c, const Mv *m, size_t i, uint32_t d) {
  if (!c->n) return c->plain;
  int32_t hx = 0, hy = 0;
  if (d <= i) { hx = (int16_t)m[i - d].dx; hy = (int16_t)m[i - d].dy; }
  const int wx = width_of((int64_t)c->dx - hx), wy = width_of((int64_t)c->dy - hy);
  int best = c->plain;
  if (c->n == 255) { const int b = c->wx[0] + wx + wy; return b < best ? b : best; }
  for (int k = 0; k < c->n; k++) if (wx <= c->wx[k] && wy <= c->wy[k] && c->bits[k] < best) best = c->bits[k];
  return best;
}

typedef struct { uint32_t d, score, far; } Found;
static void found(Found *c, int *nc, const Mv *m, size_t i, uint32_t j, int most) {
  const uint32_t d = (uint32_t)(i - j);
  for (int k = 0; k < *nc; k++) if (c[k].d == d) return;
  const uint32_t score = (uint32_t)(width_of((int64_t)m[i].dx - (int16_t)m[j].dx) + width_of((int64_t)m[i].dy - (int16_t)m[j].dy));
  const uint32_t far = (uint32_t)llabs((int64_t)m[j].x - m[i].x) + (uint32_t)llabs((int64_t)m[j].y - m[i].y);
  int at = *nc;
  if (at == most) {
    at = 0;
    for (int k = 1; k < most; k++) if (c[k].score > c[at].score || (c[k].score == c[at].score && c[k].far > c[at].far)) at = k;
    if (score > c[at].score || (score == c[at].score && far >= c[at].far)) return;
  }
  else (*nc)++;
  c[at] = (Found){ d, score, far };
}

static uint32_t now_best(const State *s, int n) { uint32_t b = s[0].cost; for (int k = 1; k < n; k++) if (s[k].cost < b) b = s[k].cost; return b; }

// The first time without layouts, and *by_line gets D for each line. The second time only what that has here and just ahead is tried
static void choose_back(Plan *p, const File *f, const Layouts *lay, uint16_t **by_line, const Effort *effort) {
  const int beam = effort->beam;
  const uint16_t *first = lay ? *by_line : NULL;
  const size_t window = PAST;
  size_t moves = 0;
  for (size_t i = 0; i < p->n; i++) moves += p->e[i].kind == E_LINE && f->text[p->e[i].text].move < DRIVER;
  Mv *m = get(f->heap, (moves + 1) * sizeof(*m));
  int32_t *head = get(f->heap, 2 * HSIZE * sizeof(*head)), *head2 = head + HSIZE;     // of moves, + 1
  int32_t *next = get(f->heap, 2 * (moves + 1) * sizeof(*next)), *next2 = next + moves + 1;
  Step *s = get(f->heap, (moves + 1) * beam * sizeof(*s));
  State before[BEAM] = {{0}};                            // of the move before, sorted: the best first
  int nb = 0;
  size_t n = moves, i = 0;
  Move move; start_moves(&move);
  uint32_t x = 0, y = 0;
  if (first) {                                           // what is ahead is looked at: the list first
    size_t k = 0;
    for (size_t j = 0; j < p->n; j++) if (p->e[j].kind == E_LINE && f->text[p->e[j].text].move < DRIVER) m[k++].event = (uint32_t)j;
  }
  for (size_t j = 0; j < p->n; j++) {
    const Event *e = &p->e[j];
    if (e->kind == E_DEFINE) defined(&move, f->text[e->text].move, p->slope);
    if (e->kind != E_LINE) continue;
    const int32_t text = e->text;
    const Text *t = &f->text[text];
    if (t->move == NO_MOVE) continue;
    const int32_t *d = p->d + e->at;
    Look look_; Widths w;
    look(&move, d, t->move, &look_);
    go_on(&move, &look_, d, t->move);
    if (t->move == DRIVER) continue;
    line_widths(d, t->numbers, t->move, &look_, &w);
    m[i].event = (uint32_t)j; m[i].dx = look_.dx; m[i].dy = look_.dy; m[i].x = (int32_t)x; m[i].y = (int32_t)y;
    x += (uint32_t)look_.dx; y += (uint32_t)look_.dy;
    Cost c1;
    costs(&c1, &m[i], &w, t, lay ? &lay[text] : NULL);
    const int32_t cx = m[i].x >> 10, cy = m[i].y >> 10;
    State now[BEAM + FOUND + 2]; int nn = 0;
    if (!i) now[nn++] = (State){ 0, 4, 0 };
    int reached = 0;                                     // a state that no other D can beat here
    for (int a = 0; a < nb; a++) {
      const int k = back_cost(&c1, m, i, before[a].back);
      reached |= k <= c1.least && before[a].cost < before[0].cost + HINT;
      now[nn++] = (State){ before[a].cost + (uint32_t)k, before[a].back, (uint16_t)a };
    }
    if (!reached && c1.n && c1.least + effort->worth <= c1.plain && (!nb || now_best(now, nn) >= before[0].cost + c1.least + effort->worth)) {
      Found c[FOUND]; int nc = 0;
      if (first) {
        static const uint8_t ahead[4] = { 0, 1, 3, 8 };
        for (int a = 0; a < 4 && a < FOUND; a++)
          if (i + ahead[a] < n) { const uint32_t d = first[p->e[m[i + ahead[a]].event].line]; if (d && (!nc || c[nc - 1].d != d)) c[nc++].d = d; }
      }
      else {
        const int sx = m[i].x >> 9 & 1 ? 1 : -1, sy = m[i].y >> 9 & 1 ? 1 : -1;     // the 4 nearest cells
        for (int a = 0; a < effort->cells; a++) {
          int looked = 0;
          for (int32_t j = head[cell_hash(cx + (a & 1 ? sx : 0), cy + (a & 2 ? sy : 0))] - 1; j >= 0 && i - (size_t)j <= window && looked < effort->looks; j = next[j] - 1, looked++) found(c, &nc, m, i, (uint32_t)j, effort->found);
        }
        int looked = 0;
        if (i) for (int32_t j = head2[vector_hash(&m[i], &m[i - 1])] - 1; j >= 0 && i - (size_t)j <= window && looked < effort->looks; j = next2[j] - 1, looked++) found(c, &nc, m, i, (uint32_t)j, effort->found);
      }
      for (int a = 0; a < nc + 2; a++) {                 // and one more or less than the best D: the layers differ a little
        const uint32_t d = a < nc ? c[a].d : nb ? before[0].back + (a == nc ? 1u : -1u) : 0;
        if (!d || d > window || d > i) continue;
        int k = 0; while (k < nn && now[k].back != d) k++;
        const uint32_t total = (nb ? before[0].cost : 0) + HINT + (uint32_t)back_cost(&c1, m, i, d);
        if (k == nn) now[nn++] = (State){ total, (uint16_t)d, 0 };
        else if (total < now[k].cost) { now[k].cost = total; now[k].from = 0; }
      }
    }
    const int keep = nn < beam ? nn : beam;
    for (int a = 0; a < keep; a++) {
      int best = a; for (int b = a + 1; b < nn; b++) if (now[b].cost < now[best].cost) best = b;
      const State o = now[a]; now[a] = now[best]; now[best] = o;
      before[a] = now[a]; s[i * beam + (size_t)a] = (Step){ now[a].back, now[a].from };
    }
    nb = keep;
    const uint32_t h = cell_hash(cx, cy); next[i] = head[h]; head[h] = (int32_t)i + 1;
    if (i) { const uint32_t h2 = vector_hash(&m[i], &m[i - 1]); next2[i] = head2[h2]; head2[h2] = (int32_t)i + 1; }
    i++;
  }
  // back through the states, then the events again, with the changes of D
  uint16_t *back = get(f->heap, (n + 1) * sizeof(*back));
  for (size_t i = n, at = 0; i--;) { back[i] = s[i * beam + at].back; at = s[i * beam + at].from; }
  if (!lay) {
    *by_line = get(f->heap, (f->lines + 1) * sizeof(**by_line));
    for (size_t i = 0; i < n; i++) (*by_line)[p->e[m[i].event].line] = back[i];
  }
  Event *out = get(f->heap, (p->n + n + 1) * sizeof(*out));
  size_t o = 0, at = 0; uint32_t d = 4;
  for (size_t i = 0; i < p->n; i++) {
    if (at < n && m[at].event == i) {
      if (back[at] != d) { d = back[at]; out[o].kind = E_BACK; out[o++].at = d; }
      at++;
    }
    out[o++] = p->e[i];
  }
  release(p->e); p->e = out; p->n = p->cap = o;
  release(back); release(s); release(next); release(head); release(m);
}

#define TOP 2000           // how many different lines of a template count

// Do all templates have a place in Marlin's memory at the same time?
static int all_fit(const File *f, const Layouts *lay) {
  int slots = 0, words = 0;
  for (int32_t i = 0; i < f->texts; i++) {
    const Text *x = &f->text[i];
    if (x->count < 2) continue;
    uint8_t format[NUMBERS];
    for (int j = 0; j < x->numbers; j++) { const uint8_t c = x->letter[j]; format[j] = x->text[0] == 'G' && (c == 'X' || c == 'Y' || c == 'E') && !memchr(x->letter, c, j) ? SHARED : 0; }
    slots++; words += room(x, x->numbers ? lay[i].n + lay[i].nc : 0, format);
  }
  return slots <= SLOTS && words <= PLACES;
}

#define SAMPLE_LINES 40000   // what encode() looks at to choose the layouts
#define SAMPLE_PIECE 1000    // in pieces of this many lines
#define FAST_TOP 1000
// The layouts come from a sample of the lines, then once through the file
static uint8_t *encode(Heap *heap, const uint8_t *in, size_t n, size_t *size) {
  if (setjmp(heap->none_left)) return NULL;
  File f = {0}, g;
  Plan p = {0}, q = {0};
  f.heap = p.heap = q.heap = heap;
  read_file(&f, in, n);
  const uint8_t *relative = find_relative(&f), *some = relative;
  g = f;
  g.text = get(heap, (f.texts + 1) * sizeof(Text)); memcpy(g.text, f.text, f.texts * sizeof(Text));
  if (f.lines > SAMPLE_LINES + SAMPLE_LINES / 4) {
    const size_t pieces = SAMPLE_LINES / SAMPLE_PIECE, step = (f.lines - SAMPLE_PIECE) / (pieces - 1);
    uint8_t *r = get(heap, SAMPLE_LINES + 1);
    g.line = get(heap, (SAMPLE_LINES + 1) * sizeof(Line)); g.lines = 0;
    for (size_t k = 0; k < pieces; k++) {
      memcpy(g.line + g.lines, f.line + k * step, SAMPLE_PIECE * sizeof(Line)); memcpy(r + g.lines, relative + k * step, SAMPLE_PIECE);
      g.lines += SAMPLE_PIECE;
    }
    some = r;
    link_lines(&g);
  }
  Layouts *lay = get(heap, (f.texts + 1) * sizeof(*lay));
  make_plan(&p, &g, lay, some);
 
  if (find_driver(&p, &g)) { make_plan(&p, &g, lay, some); f.text[p.driver].move = DRIVER; }
 
  q.driver = p.driver; q.slope = p.slope;
  uint16_t *by_line = NULL;
  choose_back(&p, &g, NULL, &by_line, &hard);
 
  Study s;
  study(&p, &g, &s);
  for (int32_t i = 0; i < g.texts; i++) if (s.t[i].n) fit_text(&g, &s, i, NULL, 1, 0, FAST_TOP, &lay[i]);
 
  release(p.d); release(p.v); release(p.e);
  make_plan(&q, &f, lay, relative);
  release(by_line); by_line = NULL;
  choose_back(&q, &f, lay, &by_line, &quick);
 
  uint8_t *o = put_records(&q, &f, lay, in, n, size);
  return o;
}

static uint8_t *encode_best(Heap *heap, const uint8_t *in, size_t n, size_t *size) {
  if (setjmp(heap->none_left)) { free(heap->best); return NULL; }
  File f = {0};
  Plan p = {0};
  f.heap = p.heap = heap;
  read_file(&f, in, n);
  const uint8_t *relative = find_relative(&f);
  const int32_t texts = f.texts;
  Layouts *lay = get(heap, (texts + CLONED + 1) * sizeof(*lay)), *one = get(heap, (texts + 1) * sizeof(*one));
  make_plan(&p, &f, lay, relative);      // without layouts, to see the differences
  if (find_driver(&p, &f)) make_plan(&p, &f, lay, relative);
  uint16_t *by_line = NULL;
  choose_back(&p, &f, NULL, &by_line, &hard);
  Study s;
  study(&p, &f, &s);
  Plan q = p; q.e = NULL; q.n = q.cap = 0; q.d = q.v = NULL;             // the plan with layouts: p still has the lines as they were
  int32_t *was = get(heap, (f.lines + 1) * sizeof(*was));
  for (size_t i = 0; i < f.lines; i++) was[i] = f.line[i].text;
  // When not all templates have a place at the same time, more of something may push out another: try, and take the smallest
  static const struct { uint8_t clones, word, constants; } way[] = { { 1, 0, 1 }, { 0, 50, 1 }, { 0, 12, 1 } };
  for (int w = 0; w < (int)(sizeof(way) / sizeof(way[0])); w++) {
    if (!w || way[w].word != way[w - 1].word || way[w].constants != way[w - 1].constants)
      for (int32_t i = 0; i < texts; i++) if (s.t[i].n) fit_text(&f, &s, i, NULL, way[w].constants, way[w].word, TOP, &one[i]);
    memcpy(lay, one, texts * sizeof(*lay));
    if (w) { for (size_t i = 0; i < f.lines; i++) f.line[i].text = was[i]; f.texts = texts; }
    if (way[w].clones) split(&p, &f, &s, lay, way[w].clones);
    link_lines(&f);
    make_plan(&q, &f, lay, relative);
    choose_back(&q, &f, lay, &by_line, &hard);
    size_t z;
    uint8_t *o = put_records(&q, &f, lay, in, n, &z);
    if (heap->best && *size <= z) free(o); else { free(heap->best); heap->best = o; *size = z; }
    if (all_fit(&f, lay) || (w == 1 && n > 1000000) || n > 4000000) break;   // time
  }
  return heap->best;
}

uint8_t *gcode_delta_encode(const uint8_t *in, size_t n, int best, size_t *size) {
  Heap *heap = calloc(1, sizeof(*heap));
  if (!heap) return NULL;
  uint8_t *out = best ? encode_best(heap, in, n, size) : encode(heap, in, n, size);
  while (heap->blocks.next) release(heap->blocks.next + 1);
  free(heap);
  return out;
}

// ---- the decoder, written from the description of the format and not from Marlin's code: it has to find the errors here

typedef struct {
  int from, to;                          // its place in Marlin's memory
  uint8_t used, follower, layouts, len, numbers, move, pred[LAYOUTS], constants, text[TEXT_SIZE], format[NUMBERS], w[LAYOUTS][NUMBERS], shared[NUMBERS];   // w: as in Layouts
  int32_t c[13];
  int64_t last[NUMBERS];
} Slot;

static int format_ok(uint8_t f) { return (f & 0x0F) >= 1 && (f & 0x0F) <= (f & 0x10 ? DIGITS - 1 : DIGITS); }

static size_t print_number(int64_t v, uint8_t format, uint8_t *to) {
  uint8_t digit[DIGITS];
  const int point = format & 0x0F, trim = format & 0x10, no_zero = format & 0x20;
  int decimals = DIGITS - point, first = 0;
  size_t n = 0;
  if (v < 0) { to[n++] = '-'; v = -v; }
  for (int k = DIGITS; k--; v /= 10) digit[k] = (uint8_t)('0' + v % 10);
  while (first < point && digit[first] == '0') first++;
  if (first == point && !no_zero) first--;
  if (trim) while (decimals && digit[point + decimals - 1] == '0') decimals--;
  if (first == point && !decimals && trim) { to[n++] = '0'; return n; }
  while (first < point) to[n++] = digit[first++];
  if (decimals) { to[n++] = '.'; memcpy(to + n, digit + point, decimals); n += decimals; }
  return n;
}

// The text of a line as FRONT has it; own: without the end that was added. Returns where it ends in the input, 0: bad
static size_t read_front(const uint8_t *in, size_t i, size_t n, const uint8_t *line, uint8_t *to, int *size, int *own) {
  if (i == n) return 0;
  const uint8_t c = in[i++];
  int k = c & 63, new = 0;
  memcpy(to, line, k);
  for (;; new++) {
    if (i == n || new == RECORD - 6 || k == LONGEST + 5) return 0;
    uint8_t d = in[i++];
    const int last = c >> 6 == 1 ? d == '\n' : d >> 7;
    if (c >> 6 != 1) d &= 0x7F;
    to[k++] = d;
    if (last) break;
  }
  *own = k;
  if (to[k - 1] != '\n' && c < 0xC0) { if (c & 0x80) to[k++] = '\r'; to[k++] = '\n'; }
  *size = k;
  return i;
}

size_t gcode_delta_decode(const uint8_t *in, size_t n, uint8_t *out, size_t cap) {
  const size_t BAD = (size_t)-1;
  Slot t[SLOTS];
  int64_t xye[3] = {0};
  int32_t past[PAST][2];
  int back = 4; uint32_t moves = 0;
  memset(past, 0, sizeof(past));                   // the last moves, newest first
  uint32_t factor = 0, base = 0, drive = 0, drive_then = 0, step = 0, slope = 0;
  size_t i = 0, o = 0;
  uint8_t c, line[64] = {0};
  memset(t, 0, sizeof(t));
#define NEXT(c) do { if (i == n) return BAD; c = in[i++]; } while (0)
#define BITS(v, w) do { v = 0; for (int j_ = 0; j_ < (w); j_++, bit++) { if (bit >> 3 >= n) return BAD; v |= (uint32_t)(in[bit >> 3] >> (bit & 7) & 1) << j_; } } while (0)
#define PUT(c) do { if (o == cap) return BAD; out[o++] = (uint8_t)(c); } while (0)
  NEXT(c);
  if (c != START) return BAD;
  size_t bit = i * 8;                    // the lines are here; the other records at i, and that is a whole byte
  while (bit < n * 8) {
    uint32_t record;
    if (n * 8 - bit < 8) {                // the end
      const int left = (int)(n * 8 - bit);
      BITS(record, left);
      if (record != (1u << left) - 1) return BAD;
      break;
    }
    BITS(record, 8);
    i = (bit + 7) >> 3;
    if (record == NOTHING) { bit = (bit - 8) / 8 * 8 + 8; continue; }
    if (record == TEXT) {
      NEXT(c);
      if (c > n - i || c > cap - o || c > RECORD - 4) return BAD;
      memcpy(out + o, in + i, c);
      i += c; o += c;
    }
    else if (record == FRONT) {
      uint8_t lines;
      NEXT(lines);
      while (lines--) {
        uint8_t to[LONGEST + 8]; int size, own;
        i = read_front(in, i, n, line, to, &size, &own);
        if (!i || (size_t)size > cap - o) return BAD;
        memcpy(out + o, to, size); o += size;
        for (int k = 0; k < own && k < 64; k++) if (to[k] != HOLE) line[k] = to[k];
      }
    }
    else if (record == BASE64) {
      static const char digits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
      uint8_t size, lines;
      NEXT(lines); NEXT(size);
      if (!(size & 0x7F) || (lines && (size & 0x7F) > 80)) return BAD;   // 0: not from this encoder
     while (lines--) {
      uint32_t bits = 0;
      PUT(';'); PUT(' ');
      for (int k = 0, have = 0; k < (size & 0x7F); k++) {
        if (have < 6) { NEXT(c); bits = bits << 8 | c; have += 8; }
        have -= 6;
        PUT(digits[bits >> have & 63]);
      }
      if (size & 0x80) PUT('\r');
      PUT('\n');
     }
    }
    else if (record == NEW_FORMAT) {
      uint8_t s;
      NEXT(s); NEXT(c);
      if (s == 0xE0) {
        if (xye[2] < 0) return BAD;
        c &= 0x7F;
        xye[2] = xye[2] % TOP_UNIT + (c > 99 ? c - 100 : c) * TOP_UNIT;
        bit = i * 8;
        continue;
      }
      Slot *u = &t[s & 31];
      if (!u->used || s >> 5 >= u->numbers || !format_ok(c)) return BAD;
      u->format[s >> 5] = (uint8_t)((u->format[s >> 5] & 0x80) | (c & 0x7F));
    }
    else if (record == NEW_TEMPLATE) {
      Slot u;
      uint8_t s, place;
      int own = 0;
      memset(&u, 0, sizeof(u));
      NEXT(s); NEXT(place); NEXT(u.follower);
      u.layouts = s >> 5; s &= 31;
      const int is_move = u.follower >> 5 & 1, start = (int)i;
      int size, own_size;
      uint8_t text[LONGEST + 8];
      i = read_front(in, i, n, line, text, &size, &own_size);
      if (!i || size > TEXT_SIZE) return BAD;
      memcpy(u.text, text, size); u.len = (uint8_t)size;
      for (int k = 0; k < size; k++) if (text[k] == HOLE) {
        if (u.numbers == NUMBERS) return BAD;
        const uint8_t letter = k ? text[k - 1] : 0;
        u.shared[u.numbers++] = letter == 'X' ? 0 : letter == 'Y' ? 1 : 2;
      }
      if (u.len - u.numbers + 12 * u.numbers > LONGEST) return BAD;
      u.move = NO_MOVE;
      for (int k = 0; k < u.numbers; k++) { NEXT(c); if (!format_ok(c)) return BAD; u.format[k] = c; own += c >> 7; }
      if (u.follower & 0x40) { NEXT(u.constants); if (u.constants > 13) return BAD; }
      if (u.numbers) {
        if (is_move && u.numbers > 1 && u.constants) return BAD;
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
            if (w < 14 && (!w || w > u.constants)) return BAD;
            u.w[h][k] = (uint8_t)(w == 14 ? 0 : w < 14 ? 31 + w : 32 - w);
          }
        }
        for (int k = 0; k < u.constants; k++) {
          uint32_t v = 0;
          for (int j = 0; j < 32; j += 8) { NEXT(c); v |= (uint32_t)c << j; }
          u.c[k] = (int32_t)v;
        }
        if (i - start + 5 > RECORD) return BAD;
      }
      u.from = place | (u.follower & 0x80) << 1;
      u.to = u.from + 1 + u.constants + u.layouts + u.numbers + (u.len - u.numbers + 3) / 4 + 4 * own;
      if (u.to > PLACES) return BAD;
      for (int k = 0; k < SLOTS; k++) if (t[k].from < u.to && t[k].to > u.from) t[k].used = 0;
      u.used = 1; u.follower &= 31;
      t[s] = u;
    }
    else if (record >= BACK && record < BACK + 4) { NEXT(c); back = (int)((record - BACK) << 8 | c) + 1; }
    else if (record >= 0xE0) return BAD;
    else {
     uint32_t v;
     int left = (record >> 5) + 1;
     if (left == 7) { BITS(v, 8); left = v ? (int)v : 256; }
     for (int s = record & 31; left--; s = t[s].follower) {
      Slot *u = &t[s];
      int64_t d[NUMBERS];
      int layout = -1;
      if (!u->used) return BAD;
      if (u->numbers && u->layouts) {
        BITS(v, SELECT);
        layout = v < u->layouts ? (int)v : -1;
      }
      if (layout >= 0) {
        for (int k = 0; k < u->numbers; k++) {
          const int w = u->w[layout][k];
          if (!w || w >= 32) {
            const int32_t constant = w ? u->c[w - 32] : 0;
            if (constant & 1) *(u->format[k] & 0x80 ? &u->last[k] : &xye[u->shared[k]]) = 0;
            d[k] = constant >> 1;
            continue;
          }
          BITS(v, w);
          d[k] = v >> (w - 1) ? (int32_t)v - (1 << w) : (int32_t)v;
        }
      }
      else for (int k = 0; k < u->numbers; k++) {
        int64_t sum = 0, unit = 1;
        do {
          if (unit == (int64_t)1 << 35) return BAD;
          BITS(v, 8);
          sum += (v & 0x7F) * unit; unit *= 128;
        } while (v & 0x80);
        d[k] = sum - unit / 2;
        if (d[k] < INT32_MIN || d[k] > INT32_MAX) return BAD;
      }
      if (u->move == DRIVER) {
        const int pred = layout >= 0 ? u->pred[layout] : 0;
        if (pred) d[0] = pred & 1 ? plus((int32_t)d[0], (int32_t)step) : minus((int32_t)d[0], (int32_t)step);
        step = (uint32_t)d[0]; drive += step;
        factor = base + (uint32_t)((int32_t)((drive - drive_then) * slope) >> 16);
      }
      else if (u->move != NO_MOVE) {
        int64_t *x = &d[u->move & 7], *y = x + 1;
        const int32_t *last = past[(moves - 1) % PAST];
        const int pred = layout >= 0 ? u->pred[layout] : 0;
        if (pred == 1) { *x = plus((int32_t)*x, last[0]); *y = plus((int32_t)*y, last[1]); }
        if (pred >= 2) { *x = plus((int32_t)*x, (int16_t)past[(moves - back) % PAST][0]); *y = plus((int32_t)*y, (int16_t)past[(moves - back) % PAST][1]); }
        const int32_t dx = (int32_t)*x, dy = (int32_t)*y;
        past[moves % PAST][0] = dx; past[moves++ % PAST][1] = dy;
       if (u->move >> 3 != NONE) {
        int64_t *e = &d[u->move >> 3];
        uint32_t shift;
        const uint32_t length = get_length(dx, dy, &shift);
        const int32_t guess = (int32_t)(((length * factor >> shift) + 2048) >> 12);
        if (layout >= 0) *e = plus((int32_t)*e, guess);
        const int32_t now = (int32_t)*e, off = minus(now, guess);
        if (!now && (off < -8 || off > 7)) factor = 0;
        if (now > 0 && (off < -8 || off > 7) && shift < 10) factor = ((uint32_t)now << 12 << shift) / length;
        if (off < -8 || off > 7) { base = factor; drive_then = drive; }
       }
      }
      for (int p = 0, k = 0; p < u->len; p++) {
        if (u->text[p] != HOLE) { PUT(u->text[p]); continue; }
        int64_t *last = u->format[k] & 0x80 ? &u->last[k] : &xye[u->shared[k]];
        if (d[k] > INT32_MAX - 9999) return BAD;                 // the encoder keeps to BIGGEST
        *last += *last < 0 ? -d[k] : d[k];
        if (*last > 9999999999 || *last < -9999999999) return BAD;
        uint8_t text[DIGITS + 3];
        const size_t len = print_number(*last, u->format[k], text);
        if (len > cap - o) return BAD;
        memcpy(out + o, text, len);
        o += len;
        if (u->format[k] & 0x40) *last = 0;
        k++;
      }
     }
     continue;
    }
    bit = i * 8;
  }
#undef NEXT
#undef PUT
  return o;
}
