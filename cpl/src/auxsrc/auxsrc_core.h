/* Finding and changing AuxIn's input name in the CIC's Second process
 * (CicHigh*Second): the part that needs no QNX (it runs on a host too).
 *
 * Second keeps the name as a CHBString body on its heap (same layout on B1009
 * and B1107): +0 reference count, +4 capacity, +8 length in bytes, +12 length
 * in characters, +16 a byte, +17 the text and its 0. "AUX1" (4) becomes "DEC2"
 * (4, the DRA300's decoder 3): the 14 bytes +8..+21 in one write, byte +16 as
 * it was. "CD1" (3, the DM642's input) is not set (CarPlay audio routes through
 * the DRA300), though a body left as CD1 by an older auxsrc is still recognised
 * from the state file so dec2 switches it and aux1 restores it. Nothing else is
 * touched. Only persistent shared bodies (references >= AX_MIN_REF) are
 * matched; 1-ref live-connection copies are left alone.
 * Only "AUX1" is ever searched for: other devices hold "CD1" and "DEC2" bodies
 * of their own (IBA, disc, HDD, USB), so a body set by us is known only by its
 * address in the state file and is put back only from there. The scan covers
 * only the AX_WIN bytes after the end of Second's own image (its highest
 * PT_LOAD), read from its ELF header in memory (ax_image_end, ax_window). The
 * persistent bodies lie on the early heap ~0.53..0.65 MB past that end on B1009
 * and B1107, avoiding a multi-second scan of all writable memory. Nothing
 * outside the window is looked at: a body that is not there returns AX_NONE. */
#ifndef AUXSRC_CORE_H
#define AUXSRC_CORE_H
#include <string.h>
typedef unsigned int u32;
enum {
  AX_MAX = 4,
  AX_BODY = 22,
  AX_OFF = 8,
  AX_LEN = 14,
  AX_CHUNK = 262144,
  AX_OVER = 32,
  AX_MIN_REF = 2,
  AX_PAUSE_BYTES = 4 << 20,
  AX_WIN = 4 << 20, /* bytes looked through after Second's image: ~6 x the
                       farthest body seen (0.65 MB) */
  AX_PHNUM_MAX = 32
};
/* Exit codes. 10..12 come only from probe: what the state file's bodies say now
 * (10: CD1, left by an older auxsrc). 13: Second's ELF header or program
 * headers could not be read at its base, so there is no window to search. */
enum {
  AX_OK = 0,
  AX_NOPROC = 2,
  AX_ACCESS = 3,
  AX_NONE = 4,
  AX_MANY = 5,
  AX_CHANGED = 6,
  AX_WRITE = 7,
  AX_STATE = 8,
  AX_USAGE = 9,
  AX_IS_CD1 = 10,
  AX_IS_DEC2 = 11,
  AX_MIXED = 12,
  AX_IMAGE = 13
};
#define AX_AUX1 "AUX1"
/* The names auxsrc knows besides AUX1; index + 1 is the name's class in
 * ax_name_class. The first AX_NTARGETS are the ones it sets (DEC2); the rest
 * only an older auxsrc set (CD1), recognised in the state file to be switched
 * or put back. */
static const char *const ax_names[] = {"DEC2", "CD1"};
enum { AX_NTARGETS = 1, AX_NNAMES = 2, AX_CLASS_DEC2 = 1, AX_CLASS_CD1 = 2 };
typedef struct {
  void *ctx;
  int (*rd)(void *ctx, u32 addr, void *buf, u32 n); /* bytes read, < 0 error */
  int (*wr)(void *ctx, u32 addr, const void *buf, u32 n);
  void (*pause)(void *ctx, int ms);
  void (*say)(void *ctx, const char *what, u32 a, u32 b);
} ax_io;
/* Match the CIC High Second process basename across regions:
 * CicHigh<Region>Second (e.g. CicHighEceUsaSecond, CicHighAsnSecond).
 * The middle region tag must be ASCII letters/digits/underscore only. */
static int ax_is_second_name(const char *name) {
  size_t len, i;
  if (!name)
    return 0;
  len = strlen(name);
  if (len < 13) /* 7 ("CicHigh") + 6 ("Second") */
    return 0;
  if (memcmp(name, "CicHigh", 7))
    return 0;
  if (memcmp(name + len - 6, "Second", 6))
    return 0;
  for (i = 7; i < len - 6; ++i) {
    unsigned char c = (unsigned char)name[i];
    int ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
             (c >= '0' && c <= '9') || c == '_';
    if (!ok)
      return 0;
  }
  return 1;
}
static u32 ax_le(const unsigned char *p) {
  return p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24;
}
static void ax_put(unsigned char *p, u32 v) {
  p[0] = v;
  p[1] = v >> 8;
  p[2] = v >> 16;
  p[3] = v >> 24;
}
/* Is b (AX_BODY bytes) a string body holding text (length n) with references in
 * [min_ref, 256]? */
static int ax_match(const unsigned char *b, const char *text, u32 n,
                    u32 min_ref) {
  u32 ref = ax_le(b), cap = ax_le(b + 4);
  return n >= 1 && n <= AX_BODY - 18 && ref >= min_ref && ref <= 256 &&
         cap >= 4 && cap <= 256 && ax_le(b + 8) == n && ax_le(b + 12) == n &&
         !memcmp(b + 17, text, n + 1);
}
/* Is b (AX_BODY bytes) a persistent shared string body holding text? The
 * capacity must hold the longer of the two names. */
static int ax_is(const unsigned char *b, const char *text) {
  return ax_match(b, text, (u32)strlen(text), AX_MIN_REF);
}
/* Every persistent body with the text in [from, from + size), word aligned;
 * found holds up to AX_MAX, *n counts them all. A chunk that cannot be read is
 * skipped (pages not mapped). Pauses 1 ms every AX_PAUSE_BYTES scanned across
 * calls (tracked in *since_pause when non-NULL). */
static void ax_scan(const ax_io *io, u32 from, u32 size, const char *text,
                    u32 *found, int *n, unsigned char *buf, u32 *since_pause) {
  u32 a = from, end = from + size, tlen = (u32)strlen(text), local_budget = 0;
  u32 *budget = since_pause ? since_pause : &local_budget;
  unsigned char t0, t1;
  if (!tlen || tlen > AX_BODY - 18)
    return;
  t0 = (unsigned char)text[0];
  t1 = (unsigned char)text[1];
  while (a < end) {
    u32 want = end - a < (u32)AX_CHUNK ? end - a : (u32)AX_CHUNK;
    u32 step, defer_from;
    int got = io->rd(io->ctx, a, buf, want);
    if (got <= 0) {
      if (want < (u32)AX_CHUNK || (u32)(AX_CHUNK - AX_OVER) >= end - a)
        break;
      a += AX_CHUNK - AX_OVER;
      continue;
    }
    if ((u32)got == want && want < (u32)AX_CHUNK) {
      step = want;
      defer_from = (u32)got;
    } else if ((u32)got > (u32)(AX_OVER + 3)) {
      step = ((u32)got - AX_OVER) & ~3u;
      defer_from = step < end - a ? step : (u32)got;
    } else {
      step = ((u32)got + 3u) & ~3u;
      defer_from = (u32)got;
    }
    if (got >= AX_BODY) {
      const unsigned char *q, *qend = buf + 17 + ((u32)got - AX_BODY);
      for (q = buf + 17; q <= qend; q += 4) {
        const unsigned char *b;
        u32 i, ref;
        if (q[0] != t0 || q[1] != t1)
          continue;
        b = q - 17;
        if (!ax_match(b, text, tlen, 1))
          continue;
        i = (u32)(b - buf);
        if (i >= defer_from)
          continue; /* the next chunk has it too */
        ref = ax_le(b);
        if (ref < (u32)AX_MIN_REF) {
          io->say(io->ctx, "skipped ref=1: address, cap", a + i, ax_le(b + 4));
          continue;
        }
        if (*n < AX_MAX)
          found[*n] = a + i;
        ++*n;
      }
    }
    *budget += (u32)got;
    if (*budget >= (u32)AX_PAUSE_BYTES) {
      *budget -= (u32)AX_PAUSE_BYTES;
      if (*budget >= (u32)AX_PAUSE_BYTES)
        *budget = 0;
      io->pause(io->ctx, 1);
    }
    if ((u32)got == want && want < (u32)AX_CHUNK)
      break;
    if (step >= end - a)
      break;
    a += step;
  }
}
static u32 ax_le16(const unsigned char *p) { return p[0] | (u32)p[1] << 8; }
/* Image bounds from the ELF header at base in the process's memory: returns
 * the highest PT_LOAD's vaddr + memsz (0 unless it is a 32-bit little-endian
 * ET_EXEC whose first PT_LOAD starts at base with file offset 0, so the
 * program headers are mapped at base + e_phoff). When text_va and text_sz are
 * non-NULL, also reports the first executable (PF_X) PT_LOAD's vaddr and size.
 * Second, both tested CIC builds (from static analysis): base 0x08040000, end
 * 0x0a020574 (B1009-500-1019C), 0x0a1332fc (B1107-501-1121A / M11222A, E89
 * 9283417A). */
static u32 ax_elf_info(const ax_io *io, u32 base, u32 *text_va, u32 *text_sz) {
  unsigned char h[52], p[32];
  u32 phoff, phent, phnum, i, end = 0, loads = 0, tva = 0, tsz = 0;
  if (text_va)
    *text_va = 0;
  if (text_sz)
    *text_sz = 0;
  if (io->rd(io->ctx, base, h, sizeof h) != (int)sizeof h ||
      memcmp(h, "\177ELF\1\1", 6) || ax_le16(h + 16) != 2)
    return 0;
  phoff = ax_le(h + 28);
  phent = ax_le16(h + 42);
  phnum = ax_le16(h + 44);
  if (phent < sizeof p || !phnum || phnum > AX_PHNUM_MAX || phoff > 0x10000)
    return 0;
  for (i = 0; i < phnum; ++i) {
    u32 va, fs, ms, fl;
    if (io->rd(io->ctx, base + phoff + i * phent, p, sizeof p) != (int)sizeof p)
      return 0;
    if (ax_le(p) != 1)
      continue; /* PT_LOAD only */
    va = ax_le(p + 8);
    fs = ax_le(p + 16);
    ms = ax_le(p + 20);
    fl = ax_le(p + 24);
    if (!loads++ && (va != base || ax_le(p + 4) != 0))
      return 0;
    if (ms > 0xffffffffu - va)
      return 0;
    if (!tsz && (fl & 1u)) {
      tva = va;
      tsz = fs < ms ? fs : ms;
    }
    if (va + ms > end)
      end = va + ms;
  }
  if (text_va)
    *text_va = tva;
  if (text_sz)
    *text_sz = tsz;
  return end;
}
static u32 ax_image_end(const ax_io *io, u32 base) {
  return ax_elf_info(io, base, 0, 0);
}
/* The window searched: [the image end's page, + AX_WIN). 0 when there is no
 * image end or it would wrap. */
static int ax_window(u32 image_end, u32 *lo, u32 *hi) {
  u32 l = image_end & ~0xfffu;
  if (!image_end || l > 0xffffffffu - (u32)AX_WIN)
    return 0;
  *lo = l;
  *hi = l + (u32)AX_WIN;
  return 1;
}
/* ax_scan over the parts of the mappings addr[i], size[i] (already picked:
 * writable, not device memory) inside [lo, hi). A body must lie wholly inside
 * the window. *maps, *bytes: what was looked through. */
static void ax_scan_window(const ax_io *io, const u32 *addr, const u32 *size,
                           int nmaps, u32 lo, u32 hi, const char *text,
                           u32 *found, int *n, unsigned char *buf, u32 *maps,
                           u32 *bytes) {
  u32 budget = 0;
  int i;
  for (i = 0; i < nmaps; ++i) {
    u32 a = addr[i],
        e = size[i] > 0xffffffffu - addr[i] ? 0xffffffffu : addr[i] + size[i];
    if (!size[i] || e <= lo || a >= hi)
      continue;
    if (a < lo)
      a = lo;
    if (e > hi)
      e = hi;
    ++*maps;
    *bytes += e - a;
    ax_scan(io, a, e - a, text, found, n, buf, &budget);
  }
}
static int ax_at(const ax_io *io, u32 addr, const char *text) {
  unsigned char b[AX_BODY];
  return io->rd(io->ctx, addr, b, AX_BODY) == AX_BODY && ax_is(b, text);
}
/* Change one body from one name to the other; AX_OK only if it reads back. */
static int ax_set(const ax_io *io, u32 addr, const char *from, const char *to) {
  unsigned char b[AX_BODY], w[AX_LEN];
  u32 n = (u32)strlen(to);
  if (io->rd(io->ctx, addr, b, AX_BODY) != AX_BODY || !ax_is(b, from))
    return AX_CHANGED;
  memset(w, 0, sizeof w);
  ax_put(w, n);
  ax_put(w + 4, n);
  w[8] = b[16];
  memcpy(w + 9, to, n);
  if (io->wr(io->ctx, addr + AX_OFF, w, AX_LEN) != AX_LEN)
    return AX_WRITE;
  return ax_at(io, addr, to) ? AX_OK : AX_WRITE;
}
/* All of them, or none: body i goes from from[i] to `to`; what was changed
 * before a failure is put back to its own name. Each is looked at twice, 100 ms
 * apart, first. */
static int ax_set_list(const ax_io *io, const u32 *addrs,
                       const char *const *from, int n, const char *to) {
  int i, rc = AX_OK;
  for (i = 0; i < n; ++i)
    if (!ax_at(io, addrs[i], from[i]))
      return AX_CHANGED;
  io->pause(io->ctx, 100);
  for (i = 0; i < n; ++i)
    if (!ax_at(io, addrs[i], from[i]))
      return AX_CHANGED;
  for (i = 0; i < n; ++i) {
    rc = ax_set(io, addrs[i], from[i], to);
    io->say(io->ctx, "set: address, rc", addrs[i], rc);
    if (rc)
      break;
  }
  if (rc) {
    int k;
    for (k = 0; k <= i; ++k)
      if (ax_at(io, addrs[k], to) && ax_set(io, addrs[k], to, from[k]) != AX_OK)
        io->say(io->ctx, "could not put back: address", addrs[k], 0);
  }
  return rc;
}
static int ax_set_all(const ax_io *io, const u32 *found, int n,
                      const char *from, const char *to) {
  const char *f[AX_MAX];
  int i;
  if (n < 0 || n > AX_MAX)
    return AX_MANY;
  for (i = 0; i < n; ++i)
    f[i] = from;
  return ax_set_list(io, found, f, n, to);
}
/* Class of a persistent body at addr: 0 "AUX1", 1 + k ax_names[k], -1 none of
 * them (gone, changed, 1 reference). */
static int ax_name_class(const ax_io *io, u32 addr) {
  int k;
  if (ax_at(io, addr, AX_AUX1))
    return 0;
  for (k = 0; k < AX_NNAMES; ++k)
    if (ax_at(io, addr, ax_names[k]))
      return 1 + k;
  return -1;
}
static const char *ax_class_name(int c) {
  return c == 0 ? AX_AUX1 : c > 0 && c <= AX_NNAMES ? ax_names[c - 1] : "?";
}
/* What the state file's bodies say now. Duplicates count as stale. */
typedef struct {
  u32 set[AX_MAX];
  const char *set_from[AX_MAX];
  int n_set; /* bodies we changed: DEC2 (or an older auxsrc's CD1) */
  u32 aux1[AX_MAX];
  int n_aux1;                 /* remembered bodies that say AUX1 */
  int n_class[1 + AX_NNAMES]; /* per class: AUX1, DEC2, CD1 */
  int n_stale;
} ax_state_view;
static void ax_check_state(const ax_io *io, const u32 *state, int n,
                           ax_state_view *v) {
  int i, j;
  memset(v, 0, sizeof *v);
  for (i = 0; i < n && i < AX_MAX; ++i) {
    int dup = 0, c;
    for (j = 0; j < i; ++j)
      if (state[j] == state[i]) {
        dup = 1;
        break;
      }
    c = dup ? -1 : ax_name_class(io, state[i]);
    if (c < 0) {
      ++v->n_stale;
      continue;
    }
    ++v->n_class[c];
    if (c == 0)
      v->aux1[v->n_aux1++] = state[i];
    else {
      v->set[v->n_set] = state[i];
      v->set_from[v->n_set++] = ax_class_name(c);
    }
  }
  for (; i < n; ++i)
    ++v->n_stale;
}
/* Is `to` a name auxsrc sets (DEC2), or AX_AUX1 (back)? */
static int ax_valid_target(const char *to) {
  int k;
  for (k = 0; k < AX_NTARGETS; ++k)
    if (!strcmp(to, ax_names[k]))
      return 1;
  return !strcmp(to, AX_AUX1);
}
/* Bring the state file's n > 0 bodies to `to`: the target name (dec2) or
 * AX_AUX1 (aux1, back). save(save_ctx, addrs, k) persists k > 0 addresses or
 * removes the state file when k == 0; returns 1 on success, 0 on fail. A body
 * an older auxsrc set to CD1 is switched straight to DEC2 (from its own name,
 * all or none). Returns -1 when `to` is the target and no remembered body says
 * DEC2 or CD1 (the caller then searches for AUX1 anew); otherwise an AX_* exit
 * code. */
static int ax_state_apply(const ax_io *io,
                          int (*save)(void *ctx, const u32 *addrs, int n),
                          void *save_ctx, const char *to, const u32 *state,
                          int n) {
  ax_state_view v;
  u32 change[AX_MAX], keep[AX_MAX];
  const char *change_from[AX_MAX];
  int n_change = 0, n_keep = 0, i, rc;
  if (n <= 0 || n > AX_MAX || !ax_valid_target(to))
    return AX_STATE;
  ax_check_state(io, state, n, &v);
  io->say(io->ctx, "state file: AUX1, DEC2", (u32)v.n_class[0],
          (u32)v.n_class[AX_CLASS_DEC2]);
  io->say(io->ctx, "state file: CD1 (older auxsrc), stale",
          (u32)v.n_class[AX_CLASS_CD1], (u32)v.n_stale);
  if (!strcmp(to, AX_AUX1)) {
    if (v.n_set > 0) {
      rc = ax_set_list(io, v.set, v.set_from, v.n_set, AX_AUX1);
      if (!rc && !save(save_ctx, 0, 0))
        io->say(io->ctx, "put back, but the state file stays", 0, 0);
      return rc;
    }
    if (v.n_aux1 == n) {
      io->say(io->ctx, "already AUX1, strings", (u32)v.n_aux1, 0);
      if (!save(save_ctx, 0, 0))
        return AX_STATE;
      return AX_OK;
    }
    io->say(io->ctx, "state file does not fit the memory any more", state[0],
            (u32)v.n_stale);
    return AX_STATE;
  }
  if (v.n_set == 0) {
    io->say(io->ctx, "state file does not fit the memory any more", state[0],
            (u32)v.n_stale);
    return -1;
  }
  for (i = 0; i < v.n_set; ++i) {
    keep[n_keep++] = v.set[i];
    if (strcmp(v.set_from[i], to)) {
      change[n_change] = v.set[i];
      change_from[n_change++] = v.set_from[i];
    }
  }
  for (i = 0; i < v.n_aux1; ++i) {
    change[n_change] = v.aux1[i];
    change_from[n_change++] = AX_AUX1;
  }
  if (n_change == 0) {
    io->say(io->ctx, "already set, strings", (u32)v.n_set, 0);
    if (v.n_stale && !save(save_ctx, keep, n_keep))
      return AX_STATE; /* drop the stale ones */
    return AX_OK;
  }
  /* every body that may say anything but AUX1 afterwards is in the file before
   * the write */
  for (i = 0; i < v.n_aux1; ++i)
    keep[n_keep++] = v.aux1[i];
  if ((v.n_stale || v.n_aux1) && !save(save_ctx, keep, n_keep))
    return AX_STATE;
  rc = ax_set_list(io, change, change_from, n_change, to);
  if (rc && v.n_aux1 &&
      !save(save_ctx, v.set,
            v.n_set)) /* put back: the AUX1 ones are not ours to remember */
    io->say(io->ctx, "state file kept with AUX1 entries", (u32)v.n_aux1, 0);
  return rc;
}
/* probe: what the state file's bodies say now, as an exit code. n_scan_aux1:
 * persistent AUX1 bodies the search found. Returns -1 when the state file has
 * no body we set (the caller then reports the search alone). */
static int ax_probe_state(const ax_io *io, const u32 *state, int n,
                          int n_scan_aux1) {
  ax_state_view v;
  if (n <= 0)
    return -1;
  ax_check_state(io, state, n, &v);
  io->say(io->ctx, "probe state: AUX1, DEC2", (u32)v.n_class[0],
          (u32)v.n_class[AX_CLASS_DEC2]);
  io->say(io->ctx, "probe state: CD1 (older auxsrc), stale",
          (u32)v.n_class[AX_CLASS_CD1], (u32)v.n_stale);
  if (v.n_set == 0)
    return -1;
  if (v.n_aux1 || n_scan_aux1)
    return AX_MIXED; /* some AuxIn body still says AUX1 */
  if (v.n_class[AX_CLASS_CD1] == v.n_set)
    return AX_IS_CD1;
  if (v.n_class[AX_CLASS_DEC2] == v.n_set)
    return AX_IS_DEC2;
  return AX_MIXED;
}

enum { AX_NOSVS_LEN = 0x54, AX_NOSVS_TAIL = 64, AX_NOSVS_CHUNK = 16384 };
static const u32 ax_nosvs_addrs[] = {
    0x082d7e94u /* B1107-501-1121A / M11222A, E89 9283417A (ECE/US) */,
    0x082c3124u /* B1009-500-1019C (ECE/US) */,
    0x0821f158u /* B1107-501-1123L / B1203-490-1143A (Asia) */};
static const unsigned char ax_nosvs_orig[4] = {0xe6, 0x2f, 0x10, 0xd0};
static const unsigned char ax_nosvs_body[60] = {
    0x22, 0x4f, 0x0b, 0x40, 0xf3, 0x6e, 0x19, 0x91, 0x10, 0x30, 0x0a, 0x8d,
    0x17, 0x30, 0x05, 0x8d, 0xfc, 0x71, 0x10, 0x30, 0x05, 0x89, 0x01, 0xe0,
    0x0c, 0xa0, 0x09, 0x00, 0x09, 0xd1, 0x10, 0x30, 0x07, 0x8b, 0x09, 0xd0,
    0x00, 0xe5, 0x09, 0xd1, 0x0b, 0x40, 0x12, 0x64, 0x08, 0x20, 0x01, 0xa0,
    0x29, 0x00, 0x01, 0xe0, 0xe3, 0x6f, 0x26, 0x4f, 0x0b, 0x00, 0xf6, 0x6e};
static const unsigned char ax_nosvs_c1[4] = {0x38, 0x75, 0x09, 0x00};
static const unsigned char ax_nosvs_c2[4] = {0x79, 0xb0, 0x00, 0x00};
static const char ax_nosvs_path[] = "/mnt/persistency/00170001.swt";
/* The file isSpeechActivatedBySwt() is pointed at when nosvs.on names none
 * (matches CPL_NOSVS_ON in cpl_paths.h; guaranteed to exist whenever CPPlugin
 * spawns auxsrc nosvs). */
#define AX_NOSVS_DEFAULT_NAME "/mnt/hbdebug/cpl/nosvs.on"
static const char ax_nosvs_fake[] = AX_NOSVS_DEFAULT_NAME;

static int ax_nosvs_str_eq(const ax_io *io, u32 str_ptr, const char *want,
                           u32 n) {
  unsigned char s[AX_NOSVS_TAIL];
  if (n > sizeof s)
    return 0;
  return io->rd(io->ctx, str_ptr, s, n) == (int)n && !memcmp(s, want, n);
}

/* Unused tail of Second's writable .bss page: page_end - AX_NOSVS_TAIL,
 * requiring room past image_end. */
static u32 ax_nosvs_buf(u32 image_end) {
  u32 page_end;
  if (!image_end || image_end > 0xfffff000u)
    return 0;
  page_end = (image_end + 0xfffu) & ~0xfffu;
  if (page_end - image_end < (u32)AX_NOSVS_TAIL)
    return 0;
  return page_end - (u32)AX_NOSVS_TAIL;
}

/* Returns 1 if b (AX_NOSVS_LEN bytes) is isSpeechActivatedBySwt() with original
 * pointer, 2 if already pointing at buf_addr holding target (tn bytes with its
 * NUL), 0 else. */
static int ax_nosvs_match(const ax_io *io, const unsigned char *b, u32 buf_addr,
                          const char *target, u32 tn, u32 *slot_out,
                          u32 *ptr_out) {
  unsigned char sp[4];
  u32 slot, str_ptr;
  if (memcmp(b, ax_nosvs_orig, 4) ||
      memcmp(b + 4, ax_nosvs_body, sizeof ax_nosvs_body))
    return 0;
  if (memcmp(b + 0x40, ax_nosvs_c1, 4) || memcmp(b + 0x48, ax_nosvs_c2, 4))
    return 0;
  slot = ax_le(b + 0x50);
  if (io->rd(io->ctx, slot, sp, 4) != 4)
    return 0;
  str_ptr = ax_le(sp);
  *slot_out = slot;
  *ptr_out = str_ptr;
  if (ax_nosvs_str_eq(io, str_ptr, ax_nosvs_path, (u32)sizeof ax_nosvs_path))
    return 1;
  if (str_ptr == buf_addr && ax_nosvs_str_eq(io, str_ptr, target, tn))
    return 2;
  return 0;
}

static int ax_nosvs_check(const ax_io *io, u32 addr, u32 buf_addr,
                          const char *target, u32 tn, u32 *slot_out,
                          u32 *ptr_out) {
  unsigned char b[AX_NOSVS_LEN];
  if (io->rd(io->ctx, addr, b, sizeof b) != (int)sizeof b)
    return 0;
  return ax_nosvs_match(io, b, buf_addr, target, tn, slot_out, ptr_out);
}

/* Fallback scan of Second's executable PT_LOAD [from, from + size) for
 * isSpeechActivatedBySwt() on CIC builds not in ax_nosvs_addrs[]. Returns 1 if
 * found unpatched (*slot -> ax_nosvs_path), 2 if already patched (*slot ==
 * buf_addr -> target), 0 if not found. */
static int ax_nosvs_scan(const ax_io *io, u32 from, u32 size, u32 buf_addr,
                         const char *target, u32 tn, u32 *addr_out,
                         u32 *slot_out, u32 *ptr_out) {
  unsigned char chunk[AX_NOSVS_CHUNK];
  u32 a, end, budget = 0;
  if (from & 3u) {
    u32 pad = 4u - (from & 3u);
    if (size <= pad)
      return 0;
    from += pad;
    size -= pad;
  }
  if (size < (u32)AX_NOSVS_LEN || size > 0xffffffffu - from)
    return 0;
  a = from;
  end = from + size;
  while (a < end) {
    u32 want = end - a < (u32)AX_NOSVS_CHUNK ? end - a : (u32)AX_NOSVS_CHUNK;
    u32 step, off;
    int got = io->rd(io->ctx, a, chunk, want);
    if (got <= 0) {
      step = (u32)(AX_NOSVS_CHUNK - AX_NOSVS_LEN);
      if (want < (u32)AX_NOSVS_CHUNK || step >= end - a)
        break;
      a += step;
      continue;
    }
    if ((u32)got >= (u32)AX_NOSVS_LEN) {
      for (off = 0; off + (u32)AX_NOSVS_LEN <= (u32)got; off += 4) {
        const unsigned char *b = chunk + off;
        int st;
        if (b[0] != ax_nosvs_orig[0] || b[1] != ax_nosvs_orig[1] ||
            b[2] != ax_nosvs_orig[2] || b[3] != ax_nosvs_orig[3])
          continue;
        st = ax_nosvs_match(io, b, buf_addr, target, tn, slot_out, ptr_out);
        if (st) {
          *addr_out = a + off;
          return st;
        }
      }
      step = (((u32)got - (u32)AX_NOSVS_LEN) & ~3u) + 4u;
    } else {
      step = ((u32)got + 3u) & ~3u;
    }
    budget += (u32)got;
    if (budget >= (u32)AX_PAUSE_BYTES) {
      budget -= (u32)AX_PAUSE_BYTES;
      if (budget >= (u32)AX_PAUSE_BYTES)
        budget = 0;
      if (io->pause)
        io->pause(io->ctx, 1);
    }
    if ((u32)got == want && want < (u32)AX_NOSVS_CHUNK)
      break;
    if (step >= end - a)
      break;
    a += step;
  }
  return 0;
}

/* Points isSpeechActivatedBySwt()'s marker path at target, a file that exists
 * (optional override from nosvs.on's first line; null or empty: ax_nosvs_fake,
 * which points at nosvs.on itself). A target that is not an absolute path
 * shorter than AX_NOSVS_TAIL is refused (AX_USAGE), nothing written. */
static int ax_nosvs(const ax_io *io, u32 base, const char *target) {
  unsigned i;
  u32 text_va = 0, text_sz = 0, image_end, buf, tn;
  u32 addr = 0, slot = 0, str_ptr = 0, k;
  unsigned char cur[AX_NOSVS_TAIL], w[4], rb[4];
  int st = 0;
  if (!target || !*target)
    target = ax_nosvs_fake;
  for (tn = 0; tn <= (u32)AX_NOSVS_TAIL && target[tn]; ++tn)
    ;
  ++tn; /* with its NUL */
  if (target[0] != '/' || tn > (u32)AX_NOSVS_TAIL) {
    io->say(io->ctx, "nosvs: target not a path under 64 bytes: first, length",
            (u32)(unsigned char)target[0], tn);
    return AX_USAGE;
  }
  image_end = ax_elf_info(io, base, &text_va, &text_sz);
  buf = ax_nosvs_buf(image_end);
  if (!buf) {
    io->say(io->ctx, "nosvs: no free .bss tail space: base, image_end", base,
            image_end);
    return AX_IMAGE;
  }
  for (i = 0; i < sizeof ax_nosvs_addrs / sizeof ax_nosvs_addrs[0]; ++i) {
    addr = ax_nosvs_addrs[i];
    st = ax_nosvs_check(io, addr, buf, target, tn, &slot, &str_ptr);
    if (st)
      break;
  }
  if (!st && text_sz >= (u32)AX_NOSVS_LEN) {
    st = ax_nosvs_scan(io, text_va, text_sz, buf, target, tn, &addr, &slot,
                       &str_ptr);
    if (st)
      io->say(io->ctx, "nosvs: scanned .text, found: fn, slot", addr, slot);
    else
      io->say(io->ctx, "nosvs: scanned .text, no match: from, size", text_va,
              text_sz);
  }
  if (!st) {
    io->say(io->ctx, "nosvs: isSpeechActivatedBySwt not recognised", 0, 0);
    return AX_NONE;
  }
  if (st == 2) {
    io->say(io->ctx, "nosvs: already patched: slot, ptr", slot, str_ptr);
    return AX_OK;
  }
  if (io->rd(io->ctx, buf, cur, tn) != (int)tn) {
    io->say(io->ctx, "nosvs: cannot read .bss tail at", buf, 0);
    return AX_WRITE;
  }
  for (k = 0; k < tn; ++k)
    if (cur[k] != 0)
      break;
  if (k < tn && memcmp(cur, target, tn)) {
    io->say(io->ctx, "nosvs: .bss tail not zero at, byte", buf, k);
    return AX_CHANGED;
  }
  if (io->wr(io->ctx, buf, target, tn) != (int)tn ||
      !ax_nosvs_str_eq(io, buf, target, tn)) {
    io->say(io->ctx, "nosvs: string write failed at", buf, 0);
    return AX_WRITE;
  }
  ax_put(w, buf);
  if (io->wr(io->ctx, slot, w, 4) != 4 || io->rd(io->ctx, slot, rb, 4) != 4 ||
      ax_le(rb) != buf) {
    io->say(io->ctx, "nosvs: pointer write failed: slot, buf", slot, buf);
    return AX_WRITE;
  }
  io->say(io->ctx, "nosvs: patched marker ptr: slot, buf", slot, buf);
  return AX_OK;
}

/* Alpine navigation (apnnav, Asian CICs): in-RAM patch of:
 *   1) 52.00 Allocate idle (state == 0) branch so foreign 0x58 audio requests
 *      allocate NAV1 instead of returning MOST Error 0x41 (plus the matching
 *      case 5/6 init_done/deinit_done state == 0 reply branches on older
 *      builds whose case 5/6 handler otherwise drops those replies).
 *   2) Audio channel wrapper (open / write / flush / close) so apnnav opens
 *      /dev/snd/FABNavi lazily on write, closes it after every prompt flush,
 *      and retries cleanly after EBUSY instead of holding FABNavi open for the
 *      lifetime of the process or permanently latching dead.
 * Pure ELF + signature + literal-pool verification; the physical-RAM alias
 * write lives in auxsrc.c. */
enum {
  AX_APNNAV_UNPATCHED = 1,
  AX_APNNAV_PATCHED = 2,
  AX_APNNAV_SIG_OFF = 0x60,
  AX_APNNAV_SIG_LEN = 136,
  AX_APNNAV_BR_OFF = 0x70,
  AX_APNNAV_STUB_OFF = 0xb4,
  AX_APNNAV_STUB_END = 0xba,
  AX_APNNAV_GUARD_BACK = 0x4e0,
  AX_APNNAV_GUARD_LEN = 32,
  AX_APNNAV_OLD_BACK_A = 0x3e0,
  AX_APNNAV_OLD_BACK_B = 0x400,
  AX_APNNAV_LIT_ST_OFF = 0x284,
  AX_APNNAV_LIT_SUB_OFF = 0x288,
  AX_APNNAV_LIT_END = 0x28c,
  AX_APNNAV_AUDIO_DTOR_BACK = 0x20,
  AX_APNNAV_AUDIO_SPAN = 0x2a0,
  AX_APNNAV_REGIONS_MAX = 2,
  AX_APNNAV_REGION_EDITS_MAX = 9,
  AX_APNNAV_EDIT_MAX = 20
};

static const unsigned char ax_apnnav_orig_br[2] = {0x66, 0x89};
static const unsigned char ax_apnnav_new_br[2] = {0x20, 0x89};
static const unsigned char ax_apnnav_orig_stub[6] = {0x09, 0x00, 0x09,
                                                     0x00, 0x09, 0x00};
static const unsigned char ax_apnnav_new_stub[6] = {0x74, 0xd9, 0x10,
                                                    0xa0, 0x09, 0x00};

/* 136-byte signature at handler + 0x60..+0xe7; rel 0x10..0x11 (+0x70..+0x71)
 * and rel 0x54..0x59 (+0xb4..+0xb9) are wildcarded during scan and checked
 * separately against ax_apnnav_orig_* / ax_apnnav_new_*. */
static const unsigned char ax_apnnav_sig[AX_APNNAV_SIG_LEN] = {
    /* +60 */ 0x88, 0xd9, 0x92, 0x60, 0x01, 0x88, 0x01, 0x8b, 0x8a, 0xa0, 0x09,
    0x00, 0x92, 0x63, 0x38, 0x23,
    /* +70 */ 0x00, 0x00, 0x33, 0x60, 0x01, 0x88, 0x23, 0x8d, 0xe3, 0x67, 0x7f,
    0xd5, 0x7f, 0xd0, 0x0c, 0x77,
    /* +80 */ 0x51, 0x69, 0x02, 0xe6, 0x00, 0xe3, 0x60, 0x27, 0xe3, 0x61, 0x0d,
    0xe4, 0x04, 0x71, 0x42, 0x2e,
    /* +90 */ 0x01, 0x77, 0x62, 0x1e, 0x30, 0x27, 0xe3, 0x66, 0x91, 0x21, 0x00,
    0xe4, 0x78, 0xd5, 0x0b, 0x40,
    /* +a0 */ 0x00, 0xe7, 0x24, 0x7e, 0xe3, 0x6f, 0x26, 0x4f, 0xf6, 0x6e, 0xf6,
    0x6a, 0xf6, 0x69, 0x0b, 0x00,
    /* +b0 */ 0xf6, 0x68, 0x09, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x09,
    0x00, 0x09, 0x00, 0x09, 0x00,
    /* +c0 */ 0x71, 0xd9, 0x92, 0x60, 0x03, 0x6a, 0xfe, 0x7a, 0xa2, 0x33, 0x29,
    0x01, 0x09, 0x88, 0x29, 0x02,
    /* +d0 */ 0x2b, 0x21, 0x18, 0x21, 0x01, 0x8b, 0x73, 0xa0, 0xe3, 0x69, 0x6c,
    0xd5, 0x52, 0x60, 0x01, 0x88,
    /* +e0 */ 0x01, 0x8b, 0xed, 0xa0, 0xe3, 0x6a, 0x6a, 0xd2};

/* 32-byte prologue of the newer case 5/6 (init_done/deinit_done) handler at
 * handler - 0x4e0, which already handles state == 0 replies natively. */
static const unsigned char ax_apnnav_case56_guard[AX_APNNAV_GUARD_LEN] = {
    0x86, 0x2f, 0x96, 0x2f, 0x43, 0x69, 0xa6, 0x2f, 0x0c, 0x79, 0xb6,
    0x2f, 0xc6, 0x2f, 0xe6, 0x2f, 0x22, 0x4f, 0x42, 0x60, 0xd8, 0x7f,
    0x05, 0x88, 0x62, 0x8d, 0xf3, 0x6e, 0x06, 0x88, 0x0f, 0x89};

/* 48-byte prologue + shared epilogue (+0x00..+0x2f) of the older case 5/6
 * handler at handler - 0x3e0 or handler - 0x400. */
static const unsigned char ax_apnnav_c56_old_pro[48] = {
    0x86, 0x2f, 0x96, 0x2f, 0x43, 0x69, 0xa6, 0x2f, 0x0c, 0x79, 0xb6, 0x2f,
    0xe6, 0x2f, 0x22, 0x4f, 0x42, 0x60, 0xd8, 0x7f, 0x05, 0x88, 0x63, 0x8d,
    0xf3, 0x6e, 0x06, 0x88, 0x10, 0x89, 0x28, 0x7e, 0xe3, 0x6f, 0x26, 0x4f,
    0xf6, 0x6e, 0xf6, 0x6b, 0xf6, 0x6a, 0xf6, 0x69, 0x0b, 0x00, 0xf6, 0x68};

/* Older case 5/6 patch payloads (identical offsets across all older builds). */
static const unsigned char ax_apnnav_c56_stub_c6[8] = {
    0x08, 0x20, 0xf4, 0x8b, 0x25, 0xa0, 0x83, 0x6a};
static const unsigned char ax_apnnav_c56_stub_c5tail[10] = {
    0xa2, 0x62, 0x28, 0x22, 0x1e, 0x89, 0xec, 0xaf, 0x12, 0x27};
static const unsigned char ax_apnnav_c56_stub_c5c6[18] = {
    0x08, 0x20, 0xe4, 0x8b, 0x8d, 0xaf, 0x00, 0xe0, 0x82,
    0x60, 0x08, 0x20, 0xdf, 0x89, 0x46, 0xaf, 0x92, 0x28};
static const unsigned char ax_apnnav_c56_orig_b1[2] = {0xd2, 0x8f};
static const unsigned char ax_apnnav_c56_new_b1[2] = {0xdb, 0x8f};
static const unsigned char ax_apnnav_c56_orig_b2[2] = {0x92, 0x28};
static const unsigned char ax_apnnav_c56_new_b2[2] = {0xb5, 0xa0};
static const unsigned char ax_apnnav_c56_orig_b3[2] = {0x5a, 0x8f};
static const unsigned char ax_apnnav_c56_new_b3[2] = {0x73, 0x8f};
static const unsigned char ax_apnnav_c56_orig_b4[2] = {0x12, 0x27};
static const unsigned char ax_apnnav_c56_new_b4[2] = {0x0f, 0xa0};

/* Audio channel wrapper signatures relative to open_off (dtor at -0x20,
 * open at +0x00, write at +0x80, flush at +0x100, close at +0x280). */
static const unsigned char ax_apnnav_aud_dtor[18] = {
    0xe6, 0x2f, 0x22, 0x4f, 0x03, 0xd4, 0xf3, 0x6e, 0x03,
    0xd1, 0xe3, 0x6f, 0x26, 0x4f, 0x2b, 0x41, 0xf6, 0x6e};
static const unsigned char ax_apnnav_aud_open1[8] = {
    0x86, 0x2f, 0x96, 0x2f, 0xe6, 0x2f, 0x22, 0x4f};
static const unsigned char ax_apnnav_aud_open2[4] = {0x90, 0x61, 0x18, 0x21};
static const unsigned char ax_apnnav_aud_open3[26] = {
    0xf3, 0x6e, 0x82, 0x66, 0xff, 0xe5, 0x68, 0x26, 0x5a, 0x64, 0x48, 0x24,
    0x29, 0x00, 0xe3, 0x6f, 0x26, 0x4f, 0xf6, 0x6e, 0xf6, 0x69, 0x0b, 0x00,
    0xf6, 0x68};
static const unsigned char ax_apnnav_aud_wr1[16] = {
    0x86, 0x2f, 0x96, 0x2f, 0x43, 0x69, 0xa6, 0x2f,
    0x53, 0x6a, 0xe6, 0x2f, 0x22, 0x4f, 0x16, 0xd8};
static const unsigned char ax_apnnav_aud_wr2[6] = {
    0x18, 0x21, 0x14, 0x8d, 0xf3, 0x6e};
static const unsigned char ax_apnnav_aud_wr3[8] = {
    0x0c, 0xd3, 0x0a, 0xd4, 0x0b, 0x43, 0x09, 0x00};
static const unsigned char ax_apnnav_aud_wr4[8] = {
    0x01, 0xe2, 0x0b, 0xd4, 0x0b, 0x40, 0x20, 0x28};
static const unsigned char ax_apnnav_aud_fl1[18] = {
    0x86, 0x2f, 0x96, 0x2f, 0xa6, 0x2f, 0x01, 0xea, 0xb6,
    0x2f, 0xc6, 0x2f, 0xd6, 0x2f, 0xe6, 0x2f, 0x22, 0x4f};
static const unsigned char ax_apnnav_aud_fl2[10] = {
    0x83, 0x60, 0xff, 0x88, 0x29, 0x01, 0x1b, 0x67, 0x79, 0x2a};
static const unsigned char ax_apnnav_aud_fl3[20] = {
    0xe3, 0x6f, 0x26, 0x4f, 0xf6, 0x6e, 0xf6, 0x6d, 0xf6, 0x6c,
    0xf6, 0x6b, 0xf6, 0x6a, 0xf6, 0x69, 0x0b, 0x00, 0xf6, 0x68};
static const unsigned char ax_apnnav_aud_cl[16] = {
    0xe6, 0x2f, 0x00, 0xe0, 0x22, 0x4f, 0xf3, 0x6e,
    0xe3, 0x6f, 0x26, 0x4f, 0x0b, 0x00, 0xf6, 0x6e};

/* Audio wrapper patch payloads (all PC-relative, identical across all builds):
 *   +0x2c (16 B): open fast-return-0 + write one-shot atexit guard stub
 *   +0xae (14 B): write live *handle == 0 check stub
 *   +0x1f6 (6 B): flush reload r9 = &channel (error path clobbers r9 with
 *                 snd_strerror) -> bra +0x290
 *   +0x290 (12 B): flush close-via-dtor + zero handle stub
 *   Atomic 16-bit flips: +0xc8 (atexit), +0x90 (write), +0x10 (open), +0x1e0
 *   (flush). */
static const unsigned char ax_apnnav_aud_stub_open[16] = {
    0xf8, 0xaf, 0x00, 0xe0, 0x80, 0x61, 0x18, 0x21,
    0x4d, 0x8b, 0x30, 0xd0, 0x48, 0xa0, 0x09, 0x00};
static const unsigned char ax_apnnav_aud_stub_wr[14] = {
    0x0f, 0xd1, 0x12, 0x61, 0x18, 0x21, 0x04,
    0x8d, 0xf3, 0x6e, 0xee, 0xaf, 0x09, 0x00};
static const unsigned char ax_apnnav_aud_stub_fl_r9[6] = {
    0x0b, 0xd9, 0x4a, 0xa0, 0x09, 0x00};
static const unsigned char ax_apnnav_aud_stub_fl[12] = {
    0xa6, 0xbe, 0x09, 0x00, 0x00, 0xe1, 0x12, 0x29, 0xa3, 0xaf, 0xa3, 0x60};
static const unsigned char ax_apnnav_aud_orig_open_br[2] = {0x16, 0x8d};
static const unsigned char ax_apnnav_aud_new_open_br[2] = {0x0c, 0xa0};
static const unsigned char ax_apnnav_aud_orig_wr_chk[2] = {0x80, 0x61};
static const unsigned char ax_apnnav_aud_new_wr_chk[2] = {0x0d, 0xa0};
static const unsigned char ax_apnnav_aud_orig_wr_atexit[2] = {0x0b, 0xd0};
static const unsigned char ax_apnnav_aud_new_wr_atexit[2] = {0xb2, 0xaf};
static const unsigned char ax_apnnav_aud_orig_fl_ret[2] = {0xa3, 0x60};
static const unsigned char ax_apnnav_aud_new_fl_ret[2] = {0x09, 0xa0};

typedef struct {
  u32 off; /* file offset inside /usr/bin/apnnav */
  u32 va;  /* virtual address inside apnnav */
  u32 len; /* even byte length (<= AX_APNNAV_EDIT_MAX; stage 1 always 2) */
  unsigned char orig[AX_APNNAV_EDIT_MAX];
  unsigned char patch[AX_APNNAV_EDIT_MAX];
  int stage; /* 0 = Stage A (unreachable NOP stub), 1 = Stage B (atomic 16-bit
                branch flip) */
} ax_apnnav_edit;

typedef struct {
  u32 page_off; /* 4 KB-aligned file offset */
  u32 end_off;  /* 4 KB-aligned end file offset */
  u32 map_len;  /* end_off - page_off */
  u32 page_va;  /* target VA of page_off (for SH7785 D-cache color) */
  int state;    /* AX_APNNAV_UNPATCHED or AX_APNNAV_PATCHED */
  int n_edits;
  ax_apnnav_edit edits[AX_APNNAV_REGION_EDITS_MAX];
} ax_apnnav_region;

typedef struct {
  u32 text_off;
  u32 text_va;
  u32 text_sz;
  u32 handler_off;
  u32 handler_va;
  u32 case56_off; /* 0 on newer builds; old case 5/6 handler file offset else */
  u32 audio_off;  /* audio wrapper open() file offset */
  u32 audio_va;   /* audio wrapper open() VA */
  u32 page_off;   /* region 0 page_off */
  u32 end_off;    /* region 0 end_off */
  u32 map_len;    /* region 0 map_len */
  u32 br_in_page; /* Allocate branch offset within region 0 */
  u32 stub_in_page; /* Allocate stub offset within region 0 */
  int state;      /* AX_APNNAV_PATCHED iff all regions patched, else UNPATCHED */
  int n_regions;
  ax_apnnav_region regions[AX_APNNAV_REGIONS_MAX];
} ax_apnnav_plan;

static void ax_apnnav_add_edit(ax_apnnav_region *reg, u32 text_off, u32 text_va,
                               u32 off, u32 len, const unsigned char *orig,
                               const unsigned char *patch, int stage) {
  ax_apnnav_edit *e;
  u32 k;
  if (reg->n_edits >= AX_APNNAV_REGION_EDITS_MAX || len > AX_APNNAV_EDIT_MAX)
    return;
  e = &reg->edits[reg->n_edits++];
  e->off = off;
  e->va = text_va + (off - text_off);
  e->len = len;
  if (orig)
    memcpy(e->orig, orig, len);
  else {
    for (k = 0; k + 1u < len; k += 2u) {
      e->orig[k] = 0x09;
      e->orig[k + 1u] = 0x00;
    }
  }
  memcpy(e->patch, patch, len);
  e->stage = stage;
}

/* Verify every edit in reg against a buffer whose byte 0 corresponds to file
 * offset base_off (0 for full image, reg->page_off for a mapped page).
 * Returns AX_APNNAV_UNPATCHED if all edits match orig, AX_APNNAV_PATCHED if
 * all edits match patch, or 0 if any edit is mixed or unexpected. */
static int ax_apnnav_region_verify(const unsigned char *buf, u32 base_off,
                                   const ax_apnnav_region *reg) {
  int all_orig = 1, all_patch = 1, i;
  if (!buf || !reg || reg->n_edits <= 0)
    return 0;
  for (i = 0; i < reg->n_edits; ++i) {
    const ax_apnnav_edit *e = &reg->edits[i];
    const unsigned char *p;
    if (e->off < base_off)
      return 0;
    p = buf + (e->off - base_off);
    if (memcmp(p, e->orig, e->len) != 0)
      all_orig = 0;
    if (memcmp(p, e->patch, e->len) != 0)
      all_patch = 0;
  }
  if (all_orig)
    return AX_APNNAV_UNPATCHED;
  if (all_patch)
    return AX_APNNAV_PATCHED;
  return 0;
}

static void ax_apnnav_region_bounds(ax_apnnav_region *reg, u32 text_off,
                                    u32 text_va) {
  u32 lo = 0xffffffffu, hi = 0u;
  int i;
  for (i = 0; i < reg->n_edits; ++i) {
    if (reg->edits[i].off < lo)
      lo = reg->edits[i].off;
    if (reg->edits[i].off + reg->edits[i].len > hi)
      hi = reg->edits[i].off + reg->edits[i].len;
  }
  reg->page_off = lo & ~0xfffu;
  reg->end_off = (hi + 0xfffu) & ~0xfffu;
  reg->map_len = reg->end_off - reg->page_off;
  reg->page_va = text_va + (reg->page_off - text_off);
}

/* Check whether c56_off is the older case 5/6 handler whose state == 0 paths
 * drop Allocate.Result / DeAllocate.Result (checked with patch sites
 * wildcarded so already-patched images also match). */
static int ax_apnnav_match_old_c56(const unsigned char *img, u32 c56_off,
                                   u32 handler_off) {
  const unsigned char *c;
  if (handler_off - c56_off < 0x3e0u)
    return 0;
  c = img + c56_off;
  if (memcmp(c, ax_apnnav_c56_old_pro, sizeof ax_apnnav_c56_old_pro))
    return 0;
  if (c[0x6e] != 0x03 || c[0x6f] != 0x88)
    return 0;
  if (c[0x72] != 0x72 || c[0x73] != 0x2a || c[0x74] != 0x92 || c[0x75] != 0x25)
    return 0;
  if (c[0x78] != 0x92 || c[0x79] != 0x22)
    return 0;
  if (c[0x7c] != 0xa2 || c[0x7d] != 0x60 || c[0x7e] != 0x03 ||
      c[0x7f] != 0x88 || c[0x80] != 0xcd || c[0x81] != 0x8b)
    return 0;
  if (c[0x11a] != 0xa2 || c[0x11b] != 0x60 || c[0x11e] != 0x01 ||
      c[0x11f] != 0x88 || c[0x122] != 0x82 || c[0x123] != 0x26)
    return 0;
  if (c[0x126] != 0xa2 || c[0x127] != 0x60 || c[0x128] != 0x03 ||
      c[0x129] != 0x88 || c[0x12a] != 0x55 || c[0x12b] != 0x8b)
    return 0;
  if (c[0x174] != 0x62 || c[0x175] != 0x64)
    return 0;
  return 1;
}

/* Locate apnnav's audio channel wrapper (dtor/open/write/flush/close) in
 * .text, wildcarding the patch sites so already-patched images match too. */
static int ax_apnnav_find_audio(const unsigned char *img, u32 text_off,
                                u32 text_va, u32 text_sz, u32 *audio_off_out) {
  u32 text_end = text_off + text_sz;
  u32 scan_start, scan_last, o, match = 0, hits = 0;
  if (text_sz < (u32)(AX_APNNAV_AUDIO_DTOR_BACK + AX_APNNAV_AUDIO_SPAN))
    return AX_NONE;
  scan_start = (text_off + (u32)AX_APNNAV_AUDIO_DTOR_BACK + 3u) & ~3u;
  scan_last = text_end - (u32)AX_APNNAV_AUDIO_SPAN;
  for (o = scan_start; o <= scan_last; o += 4u) {
    const unsigned char *p = img + o;
    u32 open_va, ch0, ch1, ch2, ch3, g1, g2, dt_ptr;
    if (p[0] != ax_apnnav_aud_open1[0] || p[1] != ax_apnnav_aud_open1[1] ||
        p[2] != ax_apnnav_aud_open1[2] || p[3] != ax_apnnav_aud_open1[3]) {
      if (scan_last - o < 4u)
        break;
      continue;
    }
    if (!memcmp(p, ax_apnnav_aud_open1, sizeof ax_apnnav_aud_open1) &&
        !memcmp(p + 0x0c, ax_apnnav_aud_open2, sizeof ax_apnnav_aud_open2) &&
        !memcmp(p + 0x12, ax_apnnav_aud_open3, sizeof ax_apnnav_aud_open3) &&
        !memcmp(p - AX_APNNAV_AUDIO_DTOR_BACK, ax_apnnav_aud_dtor,
                sizeof ax_apnnav_aud_dtor) &&
        !memcmp(p + 0x80, ax_apnnav_aud_wr1, sizeof ax_apnnav_aud_wr1) &&
        !memcmp(p + 0x92, ax_apnnav_aud_wr2, sizeof ax_apnnav_aud_wr2) &&
        !memcmp(p + 0xc0, ax_apnnav_aud_wr3, sizeof ax_apnnav_aud_wr3) &&
        !memcmp(p + 0xca, ax_apnnav_aud_wr4, sizeof ax_apnnav_aud_wr4) &&
        !memcmp(p + 0x100, ax_apnnav_aud_fl1, sizeof ax_apnnav_aud_fl1) &&
        p[0x114] == 0x43 && p[0x115] == 0xd9 &&
        !memcmp(p + 0x1d6, ax_apnnav_aud_fl2, sizeof ax_apnnav_aud_fl2) &&
        !memcmp(p + 0x1e2, ax_apnnav_aud_fl3, sizeof ax_apnnav_aud_fl3) &&
        !memcmp(p + 0x280, ax_apnnav_aud_cl, sizeof ax_apnnav_aud_cl)) {
      open_va = text_va + (o - text_off);
      ch0 = ax_le(p - 0x0c);
      ch1 = ax_le(p + 0x6c);
      ch2 = ax_le(p + 0xec);
      ch3 = ax_le(p + 0x224);
      g1 = ax_le(p + 0x68);
      g2 = ax_le(p + 0xe8);
      dt_ptr = ax_le(p + 0x78);
      if (ch0 == ch1 && ch1 == ch2 && ch2 == ch3 && ch0 >= 0x08800000u &&
          ch0 < 0x10000000u && g1 == g2 && g1 >= 0x08800000u &&
          g1 < 0x10000000u && dt_ptr == open_va - (u32)AX_APNNAV_AUDIO_DTOR_BACK) {
        match = o;
        ++hits;
      }
    }
    if (scan_last - o < 4u)
      break;
  }
  if (hits == 0)
    return AX_NONE;
  if (hits > 1)
    return AX_MANY;
  *audio_off_out = match;
  return AX_OK;
}

/* Locate and verify apnnav's 52.00 Allocate handler (plus case 5/6 on older
 * builds) and its FABNavi audio channel wrapper in a read-only image of
 * /usr/bin/apnnav. Returns AX_OK with plan populated, or an AX_* error code
 * without modifying anything. */
static int ax_apnnav_find(const unsigned char *img, u32 img_size,
                          const ax_io *io, ax_apnnav_plan *plan) {
  u32 phoff, phent, phnum, i;
  u32 text_off = 0, text_va = 0, text_pa = 0, text_sz = 0, text_end;
  u32 scan_start, scan_last, h_off, match_off = 0, hits = 0;
  u32 st, sub, c56_off = 0, audio_off = 0;
  int have_text = 0, has_new_c56 = 0, rc;
  ax_apnnav_region *r_most, *r_aud;
  if (!img || !plan || img_size < 52u)
    return AX_IMAGE;
  memset(plan, 0, sizeof *plan);
  if (memcmp(img, "\177ELF\1\1", 6) || ax_le16(img + 16) != 2u ||
      ax_le16(img + 18) != 42u) {
    if (io && io->say)
      io->say(io->ctx, "apnnav: bad ELF header: type, machine",
              ax_le16(img + 16), ax_le16(img + 18));
    return AX_IMAGE;
  }
  phoff = ax_le(img + 28);
  phent = ax_le16(img + 42);
  phnum = ax_le16(img + 44);
  if (phent < 32u || !phnum || phnum > (u32)AX_PHNUM_MAX ||
      phoff > img_size || phnum > (img_size - phoff) / phent) {
    if (io && io->say)
      io->say(io->ctx, "apnnav: bad ELF program headers: phoff, phnum", phoff,
              phnum);
    return AX_IMAGE;
  }
  for (i = 0; i < phnum; ++i) {
    const unsigned char *p = img + phoff + i * phent;
    if (ax_le(p) != 1u || ax_le(p + 24) != 5u)
      continue; /* first PT_LOAD with PF_R|PF_X (not writable) */
    text_off = ax_le(p + 4);
    text_va = ax_le(p + 8);
    text_pa = ax_le(p + 12);
    text_sz = ax_le(p + 16);
    have_text = 1;
    break;
  }
  if (!have_text || text_sz < 0x800u || text_off > img_size ||
      text_sz > img_size - text_off || text_va == 0 ||
      (text_va & 0xfffu) != 0 || text_sz > 0xffffffffu - text_va ||
      text_pa == 0 || (text_pa & 0xfffu) != 0 || text_pa == text_va) {
    if (io && io->say)
      io->say(io->ctx, "apnnav: invalid .text PT_LOAD: va, pa", text_va,
              text_pa);
    return AX_IMAGE;
  }
  text_end = text_off + text_sz;
  scan_start = (text_off + 3u) & ~3u;
  if (scan_start < text_off || scan_start > text_end ||
      text_end - scan_start < (u32)(AX_APNNAV_SIG_OFF + AX_APNNAV_SIG_LEN)) {
    if (io && io->say)
      io->say(io->ctx, "apnnav: .text too small for signature: off, sz",
              text_off, text_sz);
    return AX_NONE;
  }
  scan_last = text_end - (u32)(AX_APNNAV_SIG_OFF + AX_APNNAV_SIG_LEN);
  for (h_off = scan_start; h_off <= scan_last; h_off += 4u) {
    const unsigned char *s = img + h_off + AX_APNNAV_SIG_OFF;
    if (s[0] != ax_apnnav_sig[0] || s[1] != ax_apnnav_sig[1] ||
        s[2] != ax_apnnav_sig[2] || s[3] != ax_apnnav_sig[3]) {
      if (scan_last - h_off < 4u)
        break;
      continue;
    }
    if (!memcmp(s, ax_apnnav_sig, 0x10u) &&
        !memcmp(s + 0x12u, ax_apnnav_sig + 0x12u, 0x42u) &&
        !memcmp(s + 0x5au, ax_apnnav_sig + 0x5au, 0x2eu)) {
      match_off = h_off;
      ++hits;
    }
    if (scan_last - h_off < 4u)
      break;
  }
  if (hits == 0) {
    if (io && io->say)
      io->say(io->ctx, "apnnav: handler signature not found: text_off, text_sz",
              text_off, text_sz);
    return AX_NONE;
  }
  if (hits > 1) {
    if (io && io->say)
      io->say(io->ctx, "apnnav: multiple handler signatures found: hits, last",
              hits, match_off);
    return AX_MANY;
  }
  if (match_off >= text_off + (u32)AX_APNNAV_GUARD_BACK &&
      !memcmp(img + match_off - (u32)AX_APNNAV_GUARD_BACK,
              ax_apnnav_case56_guard, sizeof ax_apnnav_case56_guard)) {
    has_new_c56 = 1;
  } else if (match_off >= text_off + (u32)AX_APNNAV_OLD_BACK_A &&
             ax_apnnav_match_old_c56(img, match_off - (u32)AX_APNNAV_OLD_BACK_A,
                                     match_off)) {
    c56_off = match_off - (u32)AX_APNNAV_OLD_BACK_A;
  } else if (match_off >= text_off + (u32)AX_APNNAV_OLD_BACK_B &&
             ax_apnnav_match_old_c56(img, match_off - (u32)AX_APNNAV_OLD_BACK_B,
                                     match_off)) {
    c56_off = match_off - (u32)AX_APNNAV_OLD_BACK_B;
  } else {
    if (io && io->say)
      io->say(io->ctx, "apnnav: case 5/6 guard mismatch: handler_off, text_off",
              match_off, text_off);
    return AX_NONE;
  }
  if (text_end - match_off < (u32)AX_APNNAV_LIT_END) {
    if (io && io->say)
      io->say(io->ctx, "apnnav: literal pool past .text end: handler_off, end",
              match_off, text_end);
    return AX_NONE;
  }
  st = ax_le(img + match_off + AX_APNNAV_LIT_ST_OFF);
  sub = ax_le(img + match_off + AX_APNNAV_LIT_SUB_OFF);
  if (st - sub != 4u || sub < 0x08800000u || sub >= 0x10000000u) {
    if (io && io->say)
      io->say(io->ctx, "apnnav: literal pool mismatch: st, sub", st, sub);
    return AX_NONE;
  }
  rc = ax_apnnav_find_audio(img, text_off, text_va, text_sz, &audio_off);
  if (rc != AX_OK) {
    if (io && io->say)
      io->say(io->ctx, "apnnav: audio wrapper not found: rc, text_sz", (u32)rc,
              text_sz);
    return rc;
  }

  /* Region 0: 52.00 Allocate (+ old case 5/6 when needed). Stage 0 stubs run
   * first; on old builds, case 5/6 branch flips precede Allocate's flip so
   * foreign Allocate is never accepted before case 5/6 replies are live. */
  r_most = &plan->regions[0];
  ax_apnnav_add_edit(r_most, text_off, text_va,
                     match_off + (u32)AX_APNNAV_STUB_OFF,
                     (u32)sizeof ax_apnnav_new_stub, ax_apnnav_orig_stub,
                     ax_apnnav_new_stub, 0);
  if (!has_new_c56) {
    ax_apnnav_add_edit(r_most, text_off, text_va, c56_off + 0x30u,
                       (u32)sizeof ax_apnnav_c56_stub_c6, 0,
                       ax_apnnav_c56_stub_c6, 0);
    ax_apnnav_add_edit(r_most, text_off, text_va, c56_off + 0x194u,
                       (u32)sizeof ax_apnnav_c56_stub_c5tail, 0,
                       ax_apnnav_c56_stub_c5tail, 0);
    ax_apnnav_add_edit(r_most, text_off, text_va, c56_off + 0x20au,
                       (u32)sizeof ax_apnnav_c56_stub_c5c6, 0,
                       ax_apnnav_c56_stub_c5c6, 0);
    ax_apnnav_add_edit(r_most, text_off, text_va, c56_off + 0x76u, 2u,
                       ax_apnnav_c56_orig_b1, ax_apnnav_c56_new_b1, 1);
    ax_apnnav_add_edit(r_most, text_off, text_va, c56_off + 0xa4u, 2u,
                       ax_apnnav_c56_orig_b2, ax_apnnav_c56_new_b2, 1);
    ax_apnnav_add_edit(r_most, text_off, text_va, c56_off + 0x120u, 2u,
                       ax_apnnav_c56_orig_b3, ax_apnnav_c56_new_b3, 1);
    ax_apnnav_add_edit(r_most, text_off, text_va, c56_off + 0x172u, 2u,
                       ax_apnnav_c56_orig_b4, ax_apnnav_c56_new_b4, 1);
  }
  ax_apnnav_add_edit(r_most, text_off, text_va,
                     match_off + (u32)AX_APNNAV_BR_OFF,
                     (u32)sizeof ax_apnnav_new_br, ax_apnnav_orig_br,
                     ax_apnnav_new_br, 1);
  ax_apnnav_region_bounds(r_most, text_off, text_va);
  r_most->state = ax_apnnav_region_verify(img, 0, r_most);
  if (!r_most->state) {
    if (io && io->say)
      io->say(io->ctx, "apnnav: unexpected MOST patch-site bytes: br16, stub01",
              ax_le16(img + match_off + AX_APNNAV_BR_OFF),
              ax_le16(img + match_off + AX_APNNAV_STUB_OFF));
    return AX_CHANGED;
  }

  /* Region 1: FABNavi audio wrapper (lazy open on write, close on flush,
   * un-latched EBUSY recovery). Flip order: atexit guard -> write handle check
   * -> open fast-return-0 -> flush close. */
  r_aud = &plan->regions[1];
  ax_apnnav_add_edit(r_aud, text_off, text_va, audio_off + 0x2cu,
                     (u32)sizeof ax_apnnav_aud_stub_open, 0,
                     ax_apnnav_aud_stub_open, 0);
  ax_apnnav_add_edit(r_aud, text_off, text_va, audio_off + 0xaeu,
                     (u32)sizeof ax_apnnav_aud_stub_wr, 0,
                     ax_apnnav_aud_stub_wr, 0);
  ax_apnnav_add_edit(r_aud, text_off, text_va, audio_off + 0x1f6u,
                     (u32)sizeof ax_apnnav_aud_stub_fl_r9, 0,
                     ax_apnnav_aud_stub_fl_r9, 0);
  ax_apnnav_add_edit(r_aud, text_off, text_va, audio_off + 0x290u,
                     (u32)sizeof ax_apnnav_aud_stub_fl, 0,
                     ax_apnnav_aud_stub_fl, 0);
  ax_apnnav_add_edit(r_aud, text_off, text_va, audio_off + 0xc8u, 2u,
                     ax_apnnav_aud_orig_wr_atexit, ax_apnnav_aud_new_wr_atexit,
                     1);
  ax_apnnav_add_edit(r_aud, text_off, text_va, audio_off + 0x90u, 2u,
                     ax_apnnav_aud_orig_wr_chk, ax_apnnav_aud_new_wr_chk, 1);
  ax_apnnav_add_edit(r_aud, text_off, text_va, audio_off + 0x10u, 2u,
                     ax_apnnav_aud_orig_open_br, ax_apnnav_aud_new_open_br, 1);
  ax_apnnav_add_edit(r_aud, text_off, text_va, audio_off + 0x1e0u, 2u,
                     ax_apnnav_aud_orig_fl_ret, ax_apnnav_aud_new_fl_ret, 1);
  ax_apnnav_region_bounds(r_aud, text_off, text_va);
  r_aud->state = ax_apnnav_region_verify(img, 0, r_aud);
  if (!r_aud->state) {
    if (io && io->say)
      io->say(io->ctx, "apnnav: unexpected audio patch-site bytes: open, flush",
              ax_le16(img + audio_off + 0x10u),
              ax_le16(img + audio_off + 0x1e0u));
    return AX_CHANGED;
  }

  plan->text_off = text_off;
  plan->text_va = text_va;
  plan->text_sz = text_sz;
  plan->handler_off = match_off;
  plan->handler_va = text_va + (match_off - text_off);
  plan->case56_off = c56_off;
  plan->audio_off = audio_off;
  plan->audio_va = text_va + (audio_off - text_off);
  plan->page_off = r_most->page_off;
  plan->end_off = r_most->end_off;
  plan->map_len = r_most->map_len;
  plan->br_in_page = (match_off + (u32)AX_APNNAV_BR_OFF) - r_most->page_off;
  plan->stub_in_page = (match_off + (u32)AX_APNNAV_STUB_OFF) - r_most->page_off;
  plan->n_regions = 2;
  plan->state = (r_most->state == AX_APNNAV_PATCHED &&
                 r_aud->state == AX_APNNAV_PATCHED)
                    ? AX_APNNAV_PATCHED
                    : AX_APNNAV_UNPATCHED;
  return AX_OK;
}
#endif
