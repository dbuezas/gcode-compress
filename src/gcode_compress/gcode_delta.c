#include "gcode_delta.h"

#include <setjmp.h>
#include <stdlib.h>
#include <string.h>
#ifdef _MSC_VER
  #include <intrin.h>
#endif

enum { START = 0xD3, NEW_TEMPLATE = 0xE0, NEW_FORMAT = 0xE1, TEXT = 0xE2, BASE64 = 0xE3 };  // records
enum { TRIM = 0x10, NO_ZERO = 0x20, SHARED = 0x40, FRESH = 0x80 };                          // format bits
#define SLOTS 32
#define NUMBERS 6          // the most numbers in a template
#define TEXT_SIZE 64       // the longest template, with its '\n'
#define RECORD 80          // the longest record, without TEXT
#define DIGITS 10          // the most digits in a number
#define HOLE 0x01          // a number's place in a template
#define PLACES 288         // Marlin's memory for templates, in 4 bytes
#define RECENT 8           // a trimmed format keeps the most decimals of this many lines
#define SELECT 3           // bits: which layout
#define LAYOUTS 7
#define CELLS 24           // the most widths of a template: they take room from the others
#define WIDEST 17          // the most bits in a field
#define NONE 7             // no number
#define NO_MOVE 0xFF
#define BIGGEST 2147480000ll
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
typedef struct { jmp_buf none_left; Block blocks; } Heap;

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
typedef struct { int32_t text, next; uint32_t first; } Line;    // which text, -1: none; the next line with it; its numbers
typedef struct {
  const uint8_t *line;                                          // the first line with this text
  uint32_t hash, count; int32_t last;
  uint8_t text[TEXT_SIZE], len, numbers, letter[NUMBERS], move; // move: number X, number E << 3; Y is behind X
} Text;
typedef struct { Line *line; size_t lines; Number *number; size_t numbers, cap; Text *text; int32_t texts; Heap *heap; } File;

static int is_digit(uint8_t c) { return (uint8_t)(c - '0') < 10; }

// The line s[0..len), with its '\n'. Returns 0 when it can only go as text.
static int read_line(const uint8_t *s, size_t len, Text *t, Number *number) {
  size_t i = 0;
  t->len = t->numbers = 0;
  if (s[len - 1] != '\n') return 0;
  if (s[0] >= 'A' && s[0] <= 'Z')  // "G1", "M104": part of the template
    do { if (t->len == TEXT_SIZE) goto as_text; t->text[t->len++] = s[i++]; } while (is_digit(s[i]));
  while (i < len) {
    if (t->len == TEXT_SIZE || s[i] == HOLE) goto as_text;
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
    if (whole_digits + decimals > DIGITS || decimals > 9 || v > BIGGEST || (whole_digits > 1 && s[whole] == '0') || (!v && s[i] == '-')) goto as_text;
    t->letter[t->numbers] = t->len ? t->text[t->len - 1] : 0;
    Number *n = &number[t->numbers++];
    n->v = s[i] == '-' ? -v : v;
    n->decimals = (uint8_t)decimals;
    n->flags = (whole_digits ? 0 : NO_WHOLE) | (whole_digits == 1 && s[whole] == '0' ? WHOLE_0 : 0) | (decimals && s[k - 1] == '0' ? LAST_0 : 0);
    t->text[t->len++] = HOLE;
    i = k;
  }
  if (t->numbers && 7 + t->len + t->numbers <= RECORD) return 1;
as_text:
  t->numbers = 0;
  if (len > TEXT_SIZE || memchr(s, HOLE, len)) return 0;
  memcpy(t->text, s, t->len = (uint8_t)len);
  return 1;
}

static uint8_t find_move(const Text *t) {
  if (t->text[0] != 'G' || (t->text[1] != '0' && t->text[1] != '1')) return NO_MOVE;
  int x = NONE, e = NONE;
  for (int j = 0; j < t->numbers; j++) {
    if (t->letter[j] == 'X' && j + 1 < t->numbers && t->letter[j + 1] == 'Y') x = j;
    if (t->letter[j] == 'E') e = j;
  }
  return x == NONE || e == NONE ? NO_MOVE : (uint8_t)(x | e << 3);
}

static void read_file(File *f, const uint8_t *in, size_t n) {
  size_t cap = 1, size = 1024;
  for (const uint8_t *p = in, *end = in + n; p < end && (p = memchr(p, '\n', end - p)); p++) cap++;
  f->line = get(f->heap, (cap + 1) * sizeof(Line));
  f->cap = 3 * cap + NUMBERS;
  f->number = get(f->heap, f->cap * sizeof(Number));
  f->text = get(f->heap, size / 2 * sizeof(Text));
  f->lines = f->numbers = 0; f->texts = 0;
  int32_t *table = get(f->heap, size * sizeof(*table));                 // of texts, + 1
  for (size_t i = 0; i < n;) {
    const uint8_t *nl = memchr(in + i, '\n', n - i);
    const size_t len = nl ? (size_t)(nl - in) + 1 - i : n - i;
    if (f->numbers + NUMBERS > f->cap) { f->number = bigger(f->heap, f->number, f->cap * sizeof(Number), 2 * f->cap * sizeof(Number)); f->cap *= 2; }
    if ((size_t)f->texts == size / 2) {
      release(table); table = get(f->heap, (size *= 4) * sizeof(*table));
      f->text = bigger(f->heap, f->text, f->texts * sizeof(Text), size / 2 * sizeof(Text));
      for (int32_t k = 0; k < f->texts; k++) { size_t h = f->text[k].hash & (size - 1); while (table[h]) h = (h + 1) & (size - 1); table[h] = k + 1; }
    }
    Line *l = &f->line[f->lines];
    Text *t = &f->text[f->texts];                                      // the next free one
    l->text = -1; l->next = NEVER; l->first = (uint32_t)f->numbers;
    if (read_line(in + i, len, t, f->number + f->numbers)) {
      uint32_t h = 2166136261u;
      for (int j = 0; j < t->len; j++) h = (h ^ t->text[j]) * 16777619u;
      h ^= h >> 15;
      size_t at = h & (size - 1);
      for (; table[at]; at = (at + 1) & (size - 1)) {
        const Text *o = &f->text[table[at] - 1];
        if (o->hash == h && o->len == t->len && !memcmp(o->text, t->text, t->len)) break;
      }
      f->numbers += t->numbers;
      if (!table[at]) { t->hash = h; t->count = 0; t->last = -1; t->move = find_move(t); table[at] = ++f->texts; }
      t = &f->text[l->text = table[at] - 1];
      t->count++;
      if (t->last >= 0) f->line[t->last].next = (int32_t)f->lines;
      t->last = (int32_t)f->lines;
    }
    f->lines++;
    i += len;
  }
  release(table);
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
  for (int k = decimals - n->decimals; k > 0; k--) x *= 10;
  *v = x;
  return x <= BIGGEST && x >= -BIGGEST;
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

typedef struct { uint8_t n, second, w[LAYOUTS][NUMBERS]; } Layouts;  // second: a bit for each layout

static int width_of(int64_t v) {  // of a signed field: 1 to WIDEST, 31: too big
  const uint32_t u = (uint32_t)(v ^ v >> 63);
  if (v >= 1 << (WIDEST - 1) || v < -(1 << (WIDEST - 1))) return 31;
  return u ? 1 + bits_of(u) : 1;
}
static int value_size(int64_t v) {
  int k = 1;
  for (int64_t half = 64; v < -half || v >= half; half <<= 7) k++;
  return k;
}
static int layout_bytes(const uint8_t *w, int n) { int s = SELECT; for (int j = 0; j < n; j++) s += w[j]; return (s + 7) / 8; }

// ---- what the lines become, before the records are written

enum { E_LINE, E_DEFINE, E_FORMAT, E_TEXT };
typedef struct {
  uint8_t kind, slot, place, k, format[NUMBERS];
  int32_t line;         // or, for E_LINE
  uint32_t at;          // where its differences are
  int32_t text;
} Event;
typedef struct { Event *e; size_t n, cap; int32_t *d; size_t nd; Heap *heap; } Plan;

typedef struct {
  int32_t text;                           // -1: this slot is free
  int from, to;                           // its place in Marlin's memory, in 4 bytes
  int32_t next;                           // the line that needs it again
  int64_t last[NUMBERS];
  uint8_t format[NUMBERS];
  uint8_t decimals[NUMBERS][RECENT - 1];  // the decimals as written in its last lines, newest first
} Template;

// What Marlin's memory needs for a template, in 4 bytes
static int room(const Text *t, int layouts, const uint8_t *format) {
  if (!t->numbers) return (4 + t->len + 3) / 4;
  int own = 0;
  for (int j = 0; j < t->numbers; j++) own += !(format[j] & SHARED);
  return (4 + 2 + t->numbers * layouts + 3) / 4 + t->numbers + (t->len - t->numbers + 3) / 4 + 4 * own;
}

// A place and a slot for a new template: free ones, or those of the templates that are needed again last. Returns
// the slot, or -1 when all others are needed before line `next`.
static int make_room(Template *t, int need, int32_t next, int *place) {
  int64_t best = -1;
  int free_slot = -1, last = 0;
  for (int i = 0; i < SLOTS; i++) {
    if (t[i].text < 0) free_slot = i;
    else if (t[i].next >= t[last].next || t[last].text < 0) last = i;
  }
  for (int i = 0; i <= 2 * SLOTS; i++) {  // at the start, or right behind or before another one
    const Template *by = &t[(i ? i - 1 : 0) / 2];
    const int from = !i ? 0 : i & 1 ? by->to : by->from - need;
    if ((i && by->text < 0) || from < 0 || from > 255 || from + need > PLACES) continue;
    int64_t soonest = (int64_t)NEVER + 1;
    int covers = 0;
    for (int j = 0; j < SLOTS; j++)
      if (t[j].text >= 0 && t[j].from < from + need && t[j].to > from) {
        covers = 1;
        if (t[j].next < soonest) soonest = t[j].next;
      }
    if (!covers && free_slot < 0) soonest = t[last].next;
    if (soonest > best) { best = soonest; *place = from; }
  }
  if (best <= next) return -1;
  for (int j = 0; j < SLOTS; j++)
    if (t[j].text >= 0 && t[j].from < *place + need && t[j].to > *place) { t[j].text = -1; free_slot = j; }
  if (free_slot < 0) free_slot = last;
  t[free_slot].from = *place;
  t[free_slot].to = *place + need;
  return free_slot;
}

static Event *add_event(Plan *p, int kind, int slot, int32_t line, int32_t text) {
  if (p->n == p->cap) { p->e = bigger(p->heap, p->e, p->n * sizeof(Event), (p->cap * 2 + 4096) * sizeof(Event)); p->cap = p->cap * 2 + 4096; }
  Event *e = &p->e[p->n++];
  e->kind = (uint8_t)kind; e->slot = (uint8_t)slot; e->line = line; e->text = text;
  return e;
}

typedef struct { int64_t v; uint8_t decimals[RECENT - 1], scale; } Register;  // X, Y, E of all moves
static int register_of(uint8_t letter) { return letter == 'X' ? 0 : letter == 'Y' ? 1 : 2; }

// Which lines go in which slot, and the differences. relative: for each line, whether E starts at 0
static void make_plan(Plan *p, const File *f, const Layouts *lay, const uint8_t *relative) {
  Template t[SLOTS];
  Register reg[3];
  int8_t *slot_of = get(f->heap, f->texts + 1);
  memset(slot_of, -1, f->texts + 1);
  memset(t, 0, sizeof(t));
  memset(reg, 0, sizeof(reg));
  for (int j = 0; j < SLOTS; j++) t[j].text = -1;
  p->n = p->nd = 0;
  if (!p->d) p->d = get(f->heap, (f->numbers + 1) * sizeof(*p->d));
  for (int32_t k = 0; k < (int32_t)f->lines; k++) {
    const Line *l = &f->line[k];
    int slot = -1;
    if (l->text >= 0) {
      const Text *x = &f->text[l->text];
      const Number *n = f->number + l->first;
      slot = slot_of[l->text];
      if (slot >= 0 && t[slot].text != l->text) slot = -1;
      const int known = slot >= 0;
      if (!known && l->next == NEVER) { add_event(p, E_TEXT, 0, k, 0); continue; }
      int64_t v[NUMBERS];
      uint8_t format[NUMBERS];
      int ok = 1;
      for (int j = 0; j < x->numbers && ok; j++) {
        const uint8_t c = x->letter[j];
        const int shared = x->text[0] == 'G' && (c == 'X' || c == 'Y' || c == 'E') && !memchr(x->letter, c, j);
        const int fresh = c == 'E' && x->move != NO_MOVE && relative[k];
        Register *r = &reg[register_of(c)];
        const uint8_t *before = shared ? r->decimals : known ? t[slot].decimals[j] : NULL;
        uint8_t want = n[j].decimals, now = known ? t[slot].format[j] : shared ? r->scale | TRIM : 0;
        if (before) for (int i = 0; i < RECENT - 1; i++) if (before[i] > want) want = before[i];
        ok = choose(&n[j], now & (0x0F | TRIM | NO_ZERO), shared ? r->scale : -1, want, &v[j], &format[j]);
        format[j] |= (shared ? SHARED : 0) | (fresh ? FRESH : 0);
      }
      int place = 0;
      if (ok && !known) {
        slot = make_room(t, room(x, x->numbers ? lay[l->text].n : 0, format), l->next, &place);
        if (slot >= 0) {
          Template *u = &t[slot];
          u->text = l->text; slot_of[l->text] = (int8_t)slot;
          memset(u->decimals, 0, sizeof(u->decimals));
          memset(u->last, 0, sizeof(u->last));
          memcpy(u->format, format, NUMBERS);
          Event *e = add_event(p, E_DEFINE, slot, k, l->text);
          e->place = (uint8_t)place;
          memcpy(e->format, format, NUMBERS);
        }
      }
      if (slot >= 0) t[slot].next = l->next;
      if (!ok) slot = -1;
      int64_t *last[NUMBERS], d;
      for (int j = 0; j < x->numbers && slot >= 0; j++) {
        last[j] = format[j] & SHARED ? &reg[register_of(x->letter[j])].v : &t[slot].last[j];
        const int64_t old = *last[j];
        d = old < 0 ? old - v[j] : v[j] - old;               // more digits, or fewer: Marlin keeps the sign apart
        if (d > BIGGEST || d < -BIGGEST) slot = -1;
        else p->d[p->nd + j] = (int32_t)d;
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
        add_event(p, E_LINE, slot, k, l->text)->at = (uint32_t)p->nd;
        p->nd += x->numbers;
      }
    }
    if (slot < 0) add_event(p, E_TEXT, 0, k, 0);
  }
  release(slot_of);
}

// ---- moves: E from the length

// for i = 32 to 127: sqrt(i << 25) rounded up, at most 65535; and in bits 16-31 what the next one is bigger
static const uint32_t root[96] = {
  0x1FD8000, 0x1F481FD, 0x1ED83F1, 0x1E685DE, 0x1E087C4, 0x1D989A4, 0x1D28B7D, 0x1CD8D4F, 0x1C78F1C, 0x1C290E3, 0x1BC92A5, 0x1B79461,
  0x1B39618, 0x1AD97CB, 0x1A99978, 0x1A49B21, 0x1A09CC5, 0x19B9E65, 0x198A000, 0x194A198, 0x18FA32C, 0x18CA4BB, 0x189A647, 0x184A7D0,
  0x182A954, 0x17EAAD6, 0x17AAC54, 0x178ADCE, 0x174AF46, 0x172B0BA, 0x16EB22C, 0x16BB39A, 0x169B505, 0x166B66E, 0x163B7D4, 0x161B937,
  0x15EBA98, 0x15BBBF6, 0x159BD51, 0x156BEAA, 0x155C000, 0x151C155, 0x150C2A6, 0x14DC3F6, 0x14CC543, 0x149C68F, 0x146C7D8, 0x145C91E,
  0x143CA63, 0x141CBA6, 0x13FCCE7, 0x13DCE26, 0x13BCF63, 0x139D09E, 0x137D1D7, 0x136D30E, 0x134D444, 0x132D578, 0x131D6AA, 0x12ED7DB,
  0x12DD909, 0x12CDA36, 0x12ADB62, 0x128DC8C, 0x127DDB4, 0x125DEDB, 0x124E000, 0x123E124, 0x121E247, 0x11FE368, 0x11EE487, 0x11DE5A5,
  0x11BE6C2, 0x11AE7DD, 0x119E8F7, 0x117EA10, 0x116EB27, 0x115EC3D, 0x114ED52, 0x112EE66, 0x111EF78, 0x110F089, 0x10EF199, 0x10EF2A7,
  0x10CF3B5, 0x10BF4C1, 0x10BF5CC, 0x108F6D7, 0x108F7DF, 0x107F8E7, 0x106F9EE, 0x104FAF4, 0x104FBF8, 0x102FCFC, 0x102FDFE, 0xFFFF00,
};

// The length of a move, sqrt(dx^2 + dy^2), as l / 2^shift, l < 2^16; 1 / 2^15 for no move. Marlin must get the same number
static uint32_t get_length(int32_t dx, int32_t dy, uint32_t *shift) {
  uint32_t s = ((uint32_t)dx * (uint32_t)dx + (uint32_t)dy * (uint32_t)dy) | 1;
  *shift = (uint32_t)(32 - bits_of(s)) >> 1;
  s <<= *shift * 2;
  const uint32_t t = root[(s >> 25) - 32];
  return (t & 0xFFFF) + (((t >> 16) * ((s >> 13) & 0xFFF)) >> 12);
}

typedef struct { int32_t dx, dy; uint32_t factor; } Move;                    // as in Marlin

static int32_t in_17_bits(int32_t v) { return (int32_t)((uint32_t)v << 15) >> 15; }
static int32_t small(int32_t v) { return width_of(v) > WIDEST ? 0 : v; }     // Marlin adds bigger ones at once, and goes on with 0

typedef struct { int32_t dx, dy, e; uint32_t l, shift; } Look;               // a line: its move, and the E that the factor gives
static inline void look(const Move *m, const int32_t *d, uint8_t move, Look *k) {
  k->dx = small(d[move & 7]); k->dy = small(d[(move & 7) + 1]);
  k->l = get_length(k->dx, k->dy, &k->shift);
  k->e = (int32_t)(k->l * m->factor >> k->shift >> 12);
}
static inline void go_on(Move *m, const Look *k, const int32_t *d, uint8_t move) {
  m->dx = k->dx; m->dy = k->dy;
  const int32_t e = small(d[move >> 3]);
  if (e > 0 && k->shift < 10 && (uint32_t)(in_17_bits(e - k->e) + 8) >= 16) m->factor = ((uint32_t)e << 12 << k->shift) / k->l;
}

// One line for find_layouts: the width of every number, 8 bits each; then with E predicted, X and Y second order
typedef struct { uint64_t w; uint8_t bytes, e, x, y; uint32_t count; } Widths;
#define HIGH 0x8080808080808080ull
static int in_layout(uint64_t w, uint64_t layout) { return (((layout | HIGH) - w) & HIGH) == HIGH; }
static uint64_t put_width(uint64_t w, int j, uint64_t v) { return (w & ~(0xFFull << 8 * j)) | v << 8 * j; }

typedef struct { uint64_t w; uint8_t bytes, second; } Candidate;

static uint64_t with(const Widths *u, int second, int move) {
  uint64_t w = u->w;
  if (move != NO_MOVE) w = put_width(w, move >> 3, u->e);
  if (second) { w = put_width(w, move & 7, u->x); w = put_width(w, (move & 7) + 1, u->y); }
  return w;
}

static int by_count(const void *a, const void *b) {
  const Widths *x = a, *y = b;
  return x->count != y->count ? (x->count > y->count ? -1 : 1) : memcmp(x, y, 12);
}

static void find_layouts(Heap *heap, Widths *u, size_t m, int numbers, int move, int spare, Layouts *best) {
  enum { SIZE = 8192, TOP = 2000 };
  best->n = best->second = 0;
  qsort(u, m, sizeof(*u), by_count);
  if (m > TOP) m = TOP;                                     // the rare rest hardly matters
  size_t nc = 0;
  Candidate *cand = get(heap, SIZE * sizeof(*cand));
  uint64_t *eff = get(heap, m * 2 * sizeof(*eff));       // the widths without and with second order
  for (int second = 0; second <= (move != NO_MOVE); second++) {
    for (size_t i = 0; i < m; i++) eff[second * m + i] = with(&u[i], second, move);
    if (numbers <= 3) {
      for (int x = 1; x <= WIDEST; x++) for (int y = numbers > 1; y <= (numbers > 1 ? WIDEST : 0); y++) for (int z = numbers > 2; z <= (numbers > 2 ? WIDEST : 0); z++)
        if (!((x + y + z + SELECT) & 7) && nc < SIZE) cand[nc++] = (Candidate){ x | y << 8 | z << 16, (uint8_t)((x + y + z + SELECT) / 8), (uint8_t)second };
    }
    else for (size_t i = 0, from = nc; i < m && nc < from + 800; i++)
      for (int first = 0; first < numbers; first += 2) {    // the widths of a line, and the spare bits to one number after another
        uint64_t w = eff[second * m + i]; int s = SELECT, ok = 1;
        for (int j = 0; j < numbers; j++) { const int k = w >> 8 * j & 0xFF; s += k; ok &= k <= WIDEST; }
        if (!ok) break;
        for (int j = first, tries = 0; s & 7 && tries < 64; j = (j + 1) % numbers, tries++) if ((w >> 8 * j & 0xFF) < WIDEST) { w += 1ull << 8 * j; s++; }
        size_t c = from; while (c < nc && cand[c].w != w) c++;
        if (c == nc && !(s & 7)) cand[nc++] = (Candidate){ w, (uint8_t)(s / 8), (uint8_t)second };
      }
  }
  int most = LAYOUTS, have = 0;
  while (most * numbers > spare) most--;
  uint8_t *cost = get(heap, m);
  uint64_t plain = 0, now = 0;
  for (size_t i = 0; i < m; i++) { plain += (uint64_t)u[i].bytes * u[i].count; cost[i] = u[i].bytes + 1; }
  for (; have < most; have++) {                             // always the one that saves the most, with those before
    uint64_t most_saved = (uint64_t)numbers + 1;
    const Candidate *pick = NULL;
    for (const Candidate *c = cand; c < cand + nc; c++) {
      const uint64_t *w = eff + c->second * m, layout = c->w;
      const int bytes = c->bytes;
      uint64_t s = 0;
      for (size_t i = 0; i < m; i++) { const int64_t save = cost[i] - bytes; s += save > 0 && in_layout(w[i], layout) ? (uint64_t)save * u[i].count : 0; }
      if (s > most_saved) { most_saved = s; pick = c; }
    }
    if (!pick) break;
    const uint64_t *w = eff + pick->second * m;
    for (size_t i = 0; i < m; i++) if (pick->bytes < cost[i] && in_layout(w[i], pick->w)) cost[i] = pick->bytes;
    for (int j = 0; j < numbers; j++) best->w[have][j] = (uint8_t)(pick->w >> 8 * j);
    best->second |= (uint8_t)(pick->second << have);
  }
  for (size_t i = 0; i < m; i++) now += (uint64_t)cost[i] * u[i].count;
  if (now + (uint64_t)(have * numbers) + 4 < plain) best->n = (uint8_t)have;
  release(cost); release(eff); release(cand);
}

// The layout for a line, or -1: as bytes
static int pick_layout(const Layouts *y, const Widths *w, int numbers, int move) {
  int best = -1, size = w->bytes + 1;
  for (int h = 0; h < y->n; h++) {
    uint64_t l = 0; for (int j = 0; j < numbers; j++) l |= (uint64_t)y->w[h][j] << 8 * j;
    const int b = layout_bytes(y->w[h], numbers);
    if (b < size + (best < 0) && in_layout(with(w, y->second >> h & 1, move), l)) { best = h; size = b; }
  }
  return best;
}

static void line_widths(const int32_t *d, int numbers, int move, const Look *k, const Move *m, Widths *w) {
  memset(w, 0, sizeof(*w));
  w->count = 1;
  for (int j = 0; j < numbers; j++) { w->w |= (uint64_t)width_of(d[j]) << 8 * j; w->bytes += (uint8_t)value_size(d[j]); }
  if (move == NO_MOVE) return;
  const int32_t e = d[move >> 3], r = in_17_bits(small(e) - k->e), x = d[move & 7], y = d[(move & 7) + 1];
  w->e = in_17_bits(r + k->e) == e ? (uint8_t)width_of(r) : 31;
  w->x = in_17_bits(x) == x ? (uint8_t)width_of(in_17_bits(small(x) - m->dx)) : 31;
  w->y = in_17_bits(y) == y ? (uint8_t)width_of(in_17_bits(small(y) - m->dy)) : 31;
}

typedef struct { Widths *u; uint32_t n, size; Heap *heap; } Table;                      // different ones, counted
static void count_widths(Table *t, const Widths *w) {
  if (2 * t->n >= t->size) {
    const uint32_t size = t->size ? 4 * t->size : 64;
    Table more = { get(t->heap, size * sizeof(Widths)), 0, size, t->heap };
    for (uint32_t i = 0; i < t->size; i++) if (t->u[i].count) count_widths(&more, &t->u[i]);
    release(t->u); *t = more;
  }
  uint64_t h = w->w * 0x9E3779B97F4A7C15ull ^ ((uint64_t)w->e << 16 | w->x << 8 | w->y) * 0xC2B2AE3D27D4EB4Full;
  uint32_t at = (uint32_t)(h >> 32) & (t->size - 1);
  while (t->u[at].count && (t->u[at].w != w->w || t->u[at].e != w->e || t->u[at].x != w->x || t->u[at].y != w->y)) at = (at + 1) & (t->size - 1);
  if (t->u[at].count) t->u[at].count += w->count; else { t->u[at] = *w; t->n++; }
}

// The best layouts for each text
static void all_layouts(const Plan *p, const File *f, Layouts *lay) {
  Table *t = get(f->heap, (f->texts + 1) * sizeof(*t));
  Move m = { 0, 0, 0 };
  for (size_t i = 0; i < p->n; i++) {
    const Event *e = &p->e[i];
    if (e->kind != E_LINE) continue;
    const Text *x = &f->text[e->text];
    if (!x->numbers) continue;
    const int32_t *d = p->d + e->at;
    Look k; Widths w;
    if (x->move != NO_MOVE) look(&m, d, x->move, &k);
    line_widths(d, x->numbers, x->move, &k, &m, &w);
    if (x->move != NO_MOVE) go_on(&m, &k, d, x->move);
    t[e->text].heap = f->heap;
    count_widths(&t[e->text], &w);
  }
  for (int32_t i = 0; i < f->texts; i++) {
    lay[i].n = 0;
    if (!t[i].n) continue;
    uint32_t n = 0;
    for (uint32_t k = 0; k < t[i].size; k++) if (t[i].u[k].count) t[i].u[n++] = t[i].u[k];
    if (f->text[i].count >= 8) {
      const int spare = RECORD - 7 - f->text[i].len - f->text[i].numbers;
      find_layouts(f->heap, t[i].u, n, f->text[i].numbers, f->text[i].move, spare < CELLS ? spare : CELLS, &lay[i]);
    }
    release(t[i].u);
  }
  release(t);
}

// ---- the records

static int value64(uint8_t c) {
  return c >= 'A' && c <= 'Z' ? c - 'A' : c >= 'a' && c <= 'z' ? c - 'a' + 26 : is_digit(c) ? c - '0' + 52 : c == '+' ? 62 : c == '/' ? 63 : -1;
}

static uint8_t *put_fields(uint8_t *o, const Layouts *y, int h, const int32_t *d, int numbers) {
  uint64_t bits = (uint64_t)h;
  int pos = SELECT;
  for (int j = 0; j < numbers; j++) {
    bits |= ((uint64_t)d[j] & ((1ull << y->w[h][j]) - 1)) << pos;
    for (pos += y->w[h][j]; pos >= 8; pos -= 8) { *o++ = (uint8_t)bits; bits >>= 8; }
  }
  if (pos) *o++ = (uint8_t)bits;
  return o;
}

static uint8_t *put_line(uint8_t *o, const int32_t *d, const Text *x, const Layouts *y, Move *m) {
  Look k; Widths w;
  int h = -1;
  if (x->move != NO_MOVE) look(m, d, x->move, &k);
  if (y->n) {
    line_widths(d, x->numbers, x->move, &k, m, &w);
    h = pick_layout(y, &w, x->numbers, x->move);
    if (h >= 0) {
      int32_t rest[NUMBERS];
      memcpy(rest, d, x->numbers * sizeof(*d));
      if (x->move != NO_MOVE) rest[x->move >> 3] = in_17_bits(rest[x->move >> 3] - k.e);
      if (y->second >> h & 1) { rest[x->move & 7] -= m->dx; rest[(x->move & 7) + 1] -= m->dy; }
      o = put_fields(o, y, h, rest, x->numbers);
    }
    else *o++ = LAYOUTS;
  }
  if (x->move != NO_MOVE) go_on(m, &k, d, x->move);
  if (h < 0) for (int j = 0; j < x->numbers; j++) {
    int64_t v = d[j], half = 64;
    int b = 1;
    while (v < -half || v >= half) { half <<= 7; b++; }
    for (v += half; b--; v >>= 7) *o++ = (uint8_t)((v & 0x7F) | (b ? 0x80 : 0));
  }
  return o;
}

static int best_of(const uint32_t *c, int n) { int b = 0; for (int j = 1; j < n; j++) if (c[j] > c[b]) b = j; return b; }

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
  uint8_t *o = out, *text = NULL;                            // text: the size of the open text record
  int now[SLOTS] = {0};
  Move m = { 0, 0, 0 };
  size_t at = 0; int32_t line = 0;                           // where that line starts in the input
  *o++ = START;
  for (size_t i = 0; i < p->n; i++) {
    const Event *e = &p->e[i];
    if (e->kind == E_LINE) {
      static const uint8_t runs[7] = { 1, 2, 3, 4, 6, 10, 24 };
      int r = 1, c = 6;
      while (r < 24 && i + r < p->n && e[r].kind == E_LINE && e[r].slot == now[e[r - 1].slot]) r++;
      while (runs[c] > r) c--;
      r = runs[c];
      *o++ = (uint8_t)(c << 5 | e->slot);
      for (int k = 0; k < r; k++) o = put_line(o, p->d + e[k].at, &f->text[e[k].text], &lay[e[k].text], &m);
      i += r - 1; text = NULL;
      continue;
    }
    if (e->kind != E_TEXT) text = NULL;
    if (e->kind == E_FORMAT) { *o++ = NEW_FORMAT; *o++ = e->slot; *o++ = e->k; *o++ = e->format[0]; continue; }
    if (e->kind == E_DEFINE) {
      const Text *x = &f->text[e->text];
      const Layouts *y = &lay[e->text];
      const int layouts = x->numbers ? y->n : 0;
      now[e->slot] = follow[i];
      *o++ = NEW_TEMPLATE; *o++ = e->slot; *o++ = e->place; *o++ = follow[i]; *o++ = (uint8_t)layouts;
      memcpy(o, x->text, x->len); o += x->len;
      if (x->numbers) { memcpy(o, e->format, x->numbers); o += x->numbers; *o++ = x->move; *o++ = y->second; }
      for (int h = 0; h < layouts; h++) { memcpy(o, y->w[h], x->numbers); o += x->numbers; }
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
      *o++ = BASE64; *o++ = (uint8_t)(m64 | (s[len - 2] == '\r' ? 0x80 : 0));
      uint32_t bits = 0; int have = 0;
      for (size_t j = 0; j < m64; j++) { bits = bits << 6 | (uint32_t)value64(s[2 + j]); have += 6; if (have >= 8) { have -= 8; *o++ = (uint8_t)(bits >> have); } }
      if (have) *o++ = (uint8_t)(bits << (8 - have));
      text = NULL;
    }
    else for (size_t j = 0; j < len;) {
      if (!text || *text == 255) { *o++ = TEXT; text = o; *o++ = 0; }
      size_t q = 255u - *text; if (q > len - j) q = len - j;
      memcpy(o, s + j, q); *text += (uint8_t)q; o += q; j += q;
    }
  }
  release(follow);
  *size = (size_t)(o - out);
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
    if (l->text < 0 || f->text[l->text].move == NO_MOVE) continue;
    const Number *n = &f->number[l->first + (f->text[l->text].move >> 3)];
    int64_t e = n->v;
    for (int k = n->decimals; k < 6; k++) e *= 10;
    if (e > 0) { if (e < last) down++; else up++; last = e; }
  }
  return relative;
}

static uint8_t *encode(Heap *heap, const uint8_t *in, size_t n, size_t *size) {
  if (setjmp(heap->none_left)) return NULL;
  File f = {0};
  Plan p = {0};
  f.heap = p.heap = heap;
  read_file(&f, in, n);
  const uint8_t *relative = find_relative(&f);
  Layouts *lay = get(heap, (f.texts + 1) * sizeof(*lay));
  make_plan(&p, &f, lay, relative);      // without layouts, to see the differences
  all_layouts(&p, &f, lay);
  make_plan(&p, &f, lay, relative);      // again: layouts take room in Marlin's memory
  return put_records(&p, &f, lay, in, n, size);
}

uint8_t *gcode_delta_encode(const uint8_t *in, size_t n, size_t *size) {
  Heap *heap = calloc(1, sizeof(*heap));
  if (!heap) return NULL;
  uint8_t *out = encode(heap, in, n, size);
  while (heap->blocks.next) release(heap->blocks.next + 1);
  free(heap);
  return out;
}

// ---- the decoder, written from the description of the format and not from Marlin's code: it has to find the errors here

typedef struct {
  int from, to;                          // its place in Marlin's memory
  uint8_t used, follower, layouts, len, numbers, move, second, text[TEXT_SIZE], format[NUMBERS], w[LAYOUTS][NUMBERS], shared[NUMBERS];
  int64_t last[NUMBERS];
} Slot;

static size_t print_number(int64_t v, uint8_t format, uint8_t *to) {
  uint8_t digit[DIGITS];
  int decimals = format & 0x0F, first = 0;
  const int point = DIGITS - decimals, trim = format & TRIM && decimals, no_zero = format & NO_ZERO && decimals;
  size_t n = 0;
  if (v < 0) { to[n++] = '-'; v = -v; }
  for (int k = DIGITS; k--; v /= 10) digit[k] = (uint8_t)('0' + v % 10);
  while (first < point && digit[first] == '0') first++;
  if (first == point && !no_zero) first--;
  if (trim) while (decimals && digit[point + decimals - 1] == '0') decimals--;
  if (first == point && !decimals) { to[n++] = '0'; return n; }
  while (first < point) to[n++] = digit[first++];
  if (decimals) { to[n++] = '.'; memcpy(to + n, digit + point, decimals); n += decimals; }
  return n;
}

size_t gcode_delta_decode(const uint8_t *in, size_t n, uint8_t *out, size_t cap) {
  static const uint8_t runs[7] = { 1, 2, 3, 4, 6, 10, 24 };
  const size_t BAD = (size_t)-1;
  Slot t[SLOTS];
  int64_t xye[3] = {0};
  int32_t dx = 0, dy = 0;
  uint32_t factor = 0;
  size_t i = 0, o = 0;
  uint8_t c;
  memset(t, 0, sizeof(t));
#define NEXT(c) do { if (i == n) return BAD; c = in[i++]; } while (0)
#define PUT(c) do { if (o == cap) return BAD; out[o++] = (uint8_t)(c); } while (0)
  NEXT(c);
  if (c != START) return BAD;
  while (i < n) {
    const uint8_t record = in[i++];
    if (record == TEXT) {
      NEXT(c);
      if (c > n - i || c > cap - o) return BAD;
      memcpy(out + o, in + i, c);
      i += c; o += c;
    }
    else if (record == BASE64) {
      static const char digits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
      uint8_t size;
      uint32_t bits = 0;
      NEXT(size);
      if ((size & 0x7F) > 80) return BAD;
      PUT(';'); PUT(' ');
      for (int k = 0, have = 0; k < (size & 0x7F); k++) {
        if (have < 6) { NEXT(c); bits = bits << 8 | c; have += 8; }
        have -= 6;
        PUT(digits[bits >> have & 63]);
      }
      if (size & 0x80) PUT('\r');
      PUT('\n');
    }
    else if (record == NEW_FORMAT) {
      uint8_t s, k;
      NEXT(s); NEXT(k); NEXT(c);
      if (s >= SLOTS || !t[s].used || k >= t[s].numbers || (c & 0x0F) > 9) return BAD;
      t[s].format[k] = (uint8_t)((t[s].format[k] & SHARED) | (c & ~SHARED));
    }
    else if (record == NEW_TEMPLATE) {
      Slot u;
      uint8_t s, place;
      int own = 0;
      memset(&u, 0, sizeof(u));
      NEXT(s); NEXT(place); NEXT(u.follower); NEXT(u.layouts);
      if (s >= SLOTS || u.follower >= SLOTS || u.layouts > LAYOUTS) return BAD;
      do {
        if (u.len == TEXT_SIZE) return BAD;
        NEXT(c);
        if (c == HOLE) {
          if (u.numbers == NUMBERS) return BAD;
          const uint8_t letter = u.len ? u.text[u.len - 1] : 0;
          u.shared[u.numbers++] = letter == 'X' ? 0 : letter == 'Y' ? 1 : 2;
        }
        u.text[u.len++] = c;
      } while (c != '\n');
      u.move = NO_MOVE;
      if (u.numbers) {
        for (int k = 0; k < u.numbers; k++) { NEXT(c); if ((c & 0x0F) > 9) return BAD; u.format[k] = c; own += !(c & SHARED); }
        NEXT(u.move); NEXT(u.second);
        if (u.move != NO_MOVE && ((u.move & 7) + 1 >= u.numbers || u.move >> 3 >= u.numbers)) return BAD;
        for (int h = 0; h < u.layouts; h++) for (int k = 0; k < u.numbers; k++) { NEXT(c); if (c < 1 || c > WIDEST) return BAD; u.w[h][k] = c; }
        if (u.len + u.numbers * (1 + u.layouts) + 2 > RECORD - 5) return BAD;
      }
      const int head = u.numbers ? (4 + 2 + u.numbers * u.layouts + 3) / 4 : 1;
      u.from = place;
      u.to = place + (u.numbers ? head + u.numbers + (u.len - u.numbers + 3) / 4 + 4 * own : (4 + u.len + 3) / 4);
      if (u.to > PLACES) return BAD;
      for (int k = 0; k < SLOTS; k++) if (t[k].from < u.to && t[k].to > u.from) t[k].used = 0;
      u.used = 1;
      t[s] = u;
    }
    else if (record > TEXT) return BAD;
    else for (int s = record & 31, left = runs[record >> 5]; left--; s = t[s].follower) {
      Slot *u = &t[s];
      int64_t d[NUMBERS];
      int layout = -1;
      if (!u->used) return BAD;
      if (u->numbers && u->layouts) {
        if (i == n) return BAD;
        layout = in[i] & 7;
        if (layout >= u->layouts) { layout = -1; i++; }
      }
      if (layout >= 0) {
        size_t bit = i * 8 + SELECT;
        for (int k = 0; k < u->numbers; k++) {
          int32_t v = 0;
          const int w = u->w[layout][k];
          for (int j = 0; j < w; j++, bit++) {
            if (bit >> 3 >= n) return BAD;
            v |= (in[bit >> 3] >> (bit & 7) & 1) << j;
          }
          d[k] = v >> (w - 1) ? v - (1 << w) : v;
        }
        i = (bit + 7) >> 3;
      }
      else for (int k = 0; k < u->numbers; k++) {
        int64_t v = 0, unit = 1;
        do {
          if (unit == (int64_t)1 << 35) return BAD;
          NEXT(c);
          v += (c & 0x7F) * unit; unit *= 128;
        } while (c & 0x80);
        d[k] = v - unit / 2;
        if (d[k] < INT32_MIN || d[k] > INT32_MAX) return BAD;
      }
      if (u->move != NO_MOVE) {
        int64_t *x = &d[u->move & 7], *y = x + 1, *e = &d[u->move >> 3];
        uint32_t shift;
        if (layout >= 0 && u->second >> layout & 1) { *x = in_17_bits((int32_t)*x + dx); *y = in_17_bits((int32_t)*y + dy); }
        dx = small((int32_t)*x); dy = small((int32_t)*y);
        const uint32_t length = get_length(dx, dy, &shift);
        const int32_t guess = (int32_t)(length * factor >> shift >> 12);
        if (layout >= 0) *e = in_17_bits((int32_t)*e + guess);
        const int32_t v = small((int32_t)*e), off = in_17_bits(v - guess);
        if (v > 0 && (off < -8 || off > 7) && shift < 10) factor = ((uint32_t)v << 12 << shift) / length;
      }
      for (int p = 0, k = 0; p < u->len; p++) {
        if (u->text[p] != HOLE) { PUT(u->text[p]); continue; }
        int64_t *last = u->format[k] & SHARED ? &xye[u->shared[k]] : &u->last[k];
        *last += *last < 0 ? -d[k] : d[k];
        if (*last > 9999999999 || *last < -9999999999) return BAD;
        uint8_t text[DIGITS + 3];
        const size_t len = print_number(*last, u->format[k], text);
        if (len > cap - o) return BAD;
        memcpy(out + o, text, len);
        o += len;
        if (u->format[k] & FRESH) *last = 0;
        k++;
      }
    }
  }
#undef NEXT
#undef PUT
  return o;
}
