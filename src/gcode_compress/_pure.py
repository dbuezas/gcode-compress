# The encoders and decoders in Python: the same functions and the same output as _native.c, for a platform
# with no built module. About 15 times slower.
import re

TRIM, NLZ = 0x10, 0x20           # format bits: no zeros at the end of the decimals; no leading zero (".5")
TEMPLATES, NUMBERS, TSIZE, RECENT = 32, 6, 32, 8
I32 = 2**31
SPLIT_RE = re.compile(rb'(-?(?:\d+\.?\d*|\.\d+))')
PREFIX_RE = re.compile(rb'[A-Z]\d*')


def fmt_num(num, fmt):
  """num at its decimals, in format fmt, as Marlin's decoder prints it"""
  d = fmt & 15
  s = str(-num if num < 0 else num).rjust(d + 1, '0')
  ip, fp = (s[:-d], s[-d:]) if d else (s, '')
  if fmt & TRIM: fp = fp.rstrip('0')
  if fmt & NLZ and ip == '0' and fp: ip = ''
  return ('-' if num < 0 else '') + ip + ('.' + fp if fp else '')


def parse_number(s):
  """s: str of [-][digits][.digits] -> (digits as an int, decimals, trimmed, lead), or None"""
  neg = s[0] == '-'
  ip, _, fp = (s[1:] if neg else s).partition('.')
  if not ip + fp or len(ip) + len(fp) > 10 or len(fp) > 9: return None
  v = int(ip + fp)
  lead = 2 if not fp else 0 if not ip else 1 if ip == '0' else 2
  return (-v if neg else v), len(fp), (not fp or s[-1] != '0'), lead


def _zigzag(v, rec):
  z = ((v << 1) ^ (v >> 31)) & 0xFFFFFFFF
  while z >= 0x80: rec.append((z & 0x7F) | 0x80); z >>= 7
  rec.append(z)


def delta_encode(data):
  """G-code -> G-code delta data (see gcode_delta.h)"""
  parse_cache, choose_cache = {}, {}
  slot_text = [None] * TEMPLATES
  slot_used = [-1] * TEMPLATES
  slot_last = [None] * TEMPLATES
  slot_fmt = [None] * TEMPLATES
  slot_dec = [None] * TEMPLATES   # per number: its decimals in the last RECENT - 1 lines
  index = {}                      # template -> slot
  out = bytearray()
  lines = data.split(b'\n')
  last_nl = data.endswith(b'\n')
  if last_nl: lines.pop()
  nlines = len(lines)

  def parse(ns):
    p = parse_cache.get(ns)
    if p is None: p = parse_cache[ns] = parse_number(ns.decode()) or False
    return p

  def choose(cur, want, ns, p):
    """(value, format) that prints as ns: the current format if it can, else one with want decimals"""
    key = (cur, want, ns)
    r = choose_cache.get(key)
    if r is not None: return r
    s = ns.decode()
    digits, dec, trimmed, lead = p
    cd = cur & 15
    r = False
    if dec <= cd and not (cur & TRIM and want < cd):
      v = digits * 10 ** (cd - dec)
      if -I32 <= v < I32 and fmt_num(v, cur) == s: r = (v, cur)
    if not r:
      lz = (cur & NLZ) if lead == 2 else 0 if lead else NLZ
      if trimmed:
        v = digits * 10 ** (want - dec)
        f = want | TRIM | lz
        if -I32 <= v < I32 and fmt_num(v, f) == s: r = (v, f)
      if not r:
        f = dec | lz
        if -I32 <= digits < I32 and fmt_num(digits, f) == s: r = (digits, f)
    choose_cache[key] = r
    return r

  for ln in range(nlines):
    s = lines[ln]
    rec = None
    if (ln < nlines - 1 or last_nl) and b'\x01' not in s:
      m = PREFIX_RE.match(s)
      i = m.end() if m else 0
      if i < TSIZE:
        sp = SPLIT_RE.split(s[i:]) if i else SPLIT_RE.split(s)
        n = len(sp) >> 1
        if 0 < n <= NUMBERS:
          if i: sp[0] = s[:i] + sp[0]
          nums = sp[1::2]
          text = b'\x01'.join(sp[0::2])
          if len(text) <= TSIZE - 1:
            text += b'\n'
            slot = index.get(text)
            vals, fmts, decs = [], [], []
            for k in range(n):
              ns = nums[k]
              p = parse(ns)
              if not p: break
              want = p[1]
              if slot is not None:
                mx = max(slot_dec[slot][k])
                if mx > want: want = mx
                r = choose(slot_fmt[slot][k], want, ns, p)
              else:
                r = choose(0, want, ns, p)
              if not r: break
              vals.append(r[0]); fmts.append(r[1]); decs.append(p[1])
            else:
              rec = bytearray()
              new = slot is None
              if new:
                try: slot = slot_text.index(None)
                except ValueError: slot = min(range(TEMPLATES), key=slot_used.__getitem__)
                rec.append(0x80 | slot); rec += text
                for k in range(n): rec.append(fmts[k]); _zigzag(vals[k], rec)
              else:
                last, sf = slot_last[slot], slot_fmt[slot]
                changed = 0
                for k in range(n):
                  if fmts[k] != sf[k] or not -I32 <= vals[k] - last[k] < I32: changed |= 1 << k
                if changed:
                  rec.append(0x60 | slot); rec.append(changed)
                  for k in range(n):
                    if changed >> k & 1: rec.append(fmts[k])
                  for k in range(n): _zigzag(vals[k] if changed >> k & 1 else vals[k] - last[k], rec)
                else:
                  rec.append(0x40 | slot)
                  for k in range(n): _zigzag(vals[k] - last[k], rec)
              if len(rec) > (2 * (len(s) + 1) if new else len(s) + 2): rec = None
              else:
                if new:
                  old = slot_text[slot]
                  if old is not None: del index[old]
                  slot_text[slot] = text; index[text] = slot
                  slot_dec[slot] = [[d] + [0] * (RECENT - 2) for d in decs]
                else:
                  sd = slot_dec[slot]
                  for k in range(n): sd[k] = [decs[k]] + sd[k][:RECENT - 2]
                slot_last[slot] = vals; slot_fmt[slot] = fmts; slot_used[slot] = ln
    if rec is None:
      out.append(0); out += s
      if ln < nlines - 1 or last_nl: out.append(10)
    else: out += rec
  return bytes(out)


def delta_decode(data, max):
  """G-code delta data -> G-code, the way Marlin decodes it; None if bad or longer than max"""
  try: out = _delta_decode(data)
  except (IndexError, ValueError, TypeError): return None
  return out if len(out) <= max else None


def _delta_decode(data):
  tmpl = [None] * TEMPLATES  # [template parts, last values, formats]
  out, i, n = [], 0, len(data)
  while i < n:
    rec = data[i]; i += 1
    if rec == 0:
      j = data.find(b'\n', i)
      j = n if j < 0 else j + 1
      out.append(data[i:j]); i = j; continue
    slot = rec & 0x1F
    fresh = (rec & 0xE0) == 0x80
    changed = 0
    if fresh:
      j = data.index(b'\n', i) + 1
      parts = data[i:j].split(b'\x01'); i = j
      t = tmpl[slot] = [parts, [0] * (len(parts) - 1), [0] * (len(parts) - 1)]
    else:
      t = tmpl[slot]
      if rec & 0x20:
        changed = data[i]; i += 1
        for k in range(len(t[1])):
          if changed >> k & 1: t[2][k] = data[i]; i += 1
    parts, last, fmt = t
    o = [parts[0]]
    for k in range(len(last)):
      if fresh: fmt[k] = data[i]; i += 1
      acc = shift = 0
      while True:
        c = data[i]; i += 1
        acc |= (c & 0x7F) << shift; shift += 7
        if not c & 0x80: break
      v = (acc >> 1) ^ -(acc & 1)
      last[k] = v if fresh or changed >> k & 1 else ((last[k] + v + I32) % 2**32) - I32
      o.append(fmt_num(last[k], fmt[k]).encode()); o.append(parts[k + 1])
    out.append(b''.join(o))
  return b''.join(out)


def heatshrink_encode(data, W, L):
  """LZSS, as heatshrink.c: hash chains on 2 bytes, at most 256 tries, lazy matching"""
  n, window, maxlen = len(data), 1 << W, 1 << L
  minlen = (1 + W + L) // 9 + 1
  head = {}
  prev = [-1] * (n + 1)
  bits = nb = 0
  out = bytearray()

  def find(i):
    best = bestpos = 0
    if i + 1 < n:
      lim = min(n - i, maxlen)
      j = head.get(data[i:i + 2], -1)
      chain = 256
      while j >= 0 and i - j <= window and chain:
        chain -= 1
        k = 0
        while k < lim and data[j + k] == data[i + k]: k += 1
        if k > best:
          best, bestpos = k, j
          if k == lim: break
        j = prev[j]
    return best, bestpos

  i = 0
  while i < n:
    best, bestpos = find(i)
    if best >= minlen and best < maxlen and i + 2 < n:
      h = data[i:i + 2]; prev[i] = head.get(h, -1); head[h] = i
      if find(i + 1)[0] > best: best = 0
      head[h] = prev[i]
    take = best if best >= minlen else 1
    if take > 1:
      bits = (((bits << 1) << W | (i - bestpos - 1)) << L) | (take - 1); nb += 1 + W + L
    else:
      bits = (bits << 9) | 0x100 | data[i]; nb += 9
    while nb >= 8: nb -= 8; out.append((bits >> nb) & 0xFF)
    bits &= (1 << nb) - 1
    for _ in range(take):
      if i + 1 < n: h = data[i:i + 2]; prev[i] = head.get(h, -1); head[h] = i
      i += 1
  if nb: out.append((bits << (8 - nb)) & 0xFF)
  return bytes(out)


def heatshrink_decode(data, W, L, max):
  """the way Marlin's FastHSD decodes it; None if longer than max"""
  out = bytearray()
  pos = acc = nb = used = 0
  total = len(data) * 8

  def get(k):
    nonlocal pos, acc, nb, used
    while nb < k: acc = (acc << 8) | data[pos]; pos += 1; nb += 8
    nb -= k; used += k
    v = acc >> nb; acc &= (1 << nb) - 1
    return v
  while used + 9 <= total:
    if get(1): out.append(get(8))
    else:
      if used + W + L > total: break
      off, ln = get(W) + 1, get(L) + 1
      if ln <= off and len(out) >= off: out += out[len(out) - off:len(out) - off + ln]
      else:
        for _ in range(ln): out.append(out[-off] if len(out) >= off else 0)
    if len(out) > max: return None
  return bytes(out)
