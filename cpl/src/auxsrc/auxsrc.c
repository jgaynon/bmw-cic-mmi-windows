/* auxsrc: which input CarPlay's 0x80 (AUX IN of the head unit) plays. Run by
 * CPPlugin (dec2, once per session, started at Connect, or with an automatic
 * start just ahead of it, without waiting: the plugin waits for it only before
 * the display start, which requests 0x80).
 *   auxsrc dec2   AuxIn's name AUX1 -> DEC2 (the DRA300's decoder 3, input
 *                 0x1a) in the CIC's Second process (CicHigh*Second). Again:
 *                 checks only. A CD1 left by an older auxsrc (state file) is
 *                 switched straight over.
 *   auxsrc aux1   back to AUX1 from DEC2 or an older CD1 (the addresses are in
 *                 CPL_AUXSRC_STATE); by hand only.
 *   auxsrc probe  looks only, writes nothing; exit 0 AUX1, 10 CD1 (older
 *                 auxsrc), 11 DEC2, 12 mixed, and one line on stdout.
 *   auxsrc nosvs  points Second's isSpeechActivatedBySwt() at the file named
 *                 on nosvs.on's first line, or at ax_nosvs_fake
 *                 (/mnt/hbdebug/cpl/nosvs.on itself) when it names none.
 *   auxsrc apnnav patches /usr/bin/apnnav's 52.00 Allocate idle branch in its
 *                 IFS2 RAM copy (Asian CICs) so foreign 0x58 navigation
 *                 prompts allocate NAV1; flash is untouched and CIC reboot
 *                 restores it. Exits AX_NOPROC if /usr/bin/apnnav is absent.
 * The search looks only at the AX_WIN bytes after Second's image
 * (auxsrc_core.h); nothing else, even when it finds nothing. Runs at priority
 * AUXSRC_PRIO round robin, libcicplay's own: while the CIC starts, the SH4 is
 * fully busy with threads at 10 and 11, and one run at 9 took 21 s around a
 * search of 0.3 s. Its whole work is about 0.3 s of CPU, once per CIC start.
 * Memory only: a restart of the CIC
 * undoes it. The process is not stopped. Exit code: AX_* (auxsrc_core.h). Log:
 * CPL_LOGDIR/auxsrc.log while logs.on exists; written to the disk before the
 * first change and at the end, not line by line (the disk is as busy as the SH4
 * then). */
#include "auxsrc_core.h"
#include "cpl_paths.h"
#include <devctl.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/procfs.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#define MAX_MAPS 2048
#define AUXSRC_PRIO 11
static FILE *g_log;
static char g_log_buf[8192];
static unsigned long now_ms(void) {
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return (unsigned long)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}
static void say(void *c, const char *w, u32 a, u32 b) {
  (void)c;
  if (g_log)
    fprintf(g_log, "%s 0x%08x 0x%x\n", w, a, b);
}
static void pause_ms(void *c, int ms) {
  struct timespec t;
  (void)c;
  t.tv_sec = ms / 1000;
  t.tv_nsec = (ms % 1000) * 1000000L;
  nanosleep(&t, 0);
}
static int rd(void *c, u32 a, void *b, u32 n) {
  int fd = *(int *)c;
  if (lseek(fd, (off_t)a, SEEK_SET) == (off_t)-1)
    return -1;
  return read(fd, b, n);
}
static int wr(void *c, u32 a, const void *b, u32 n) {
  int fd = *(int *)c, r;
  if (lseek(fd, (off_t)a, SEEK_SET) == (off_t)-1) {
    say(0, "wr lseek failed: addr, errno", a, (u32)errno);
    return -1;
  }
  r = write(fd, b, n);
  if (r != (int)n)
    say(0, "wr write failed: addr, errno", a, r < 0 ? (u32)errno : (u32)r);
  return r;
}

/* The one process whose executable matches ax_is_second_name(); 0 none, -1
 * more than one. *base: where its executable is mapped. */
static int second_pid(u32 *base) {
  DIR *d = opendir("/proc");
  struct dirent *e;
  int pid = 0, seen = 0;
  if (!d) {
    say(0, "opendir /proc, errno", errno, 0);
    return 0;
  }
  while ((e = readdir(d)) != 0) {
    int p = atoi(e->d_name), fd;
    char path[40];
    union {
      procfs_debuginfo i;
      char room[1100];
    } u;
    if (p <= 1)
      continue;
    sprintf(path, "/proc/%d/as", p);
    fd = open(path, O_RDONLY);
    if (fd < 0)
      continue;
    memset(&u, 0, sizeof u);
    if (devctl(fd, DCMD_PROC_MAPDEBUG_BASE, &u, sizeof u, 0) == EOK) {
      const char *s, *name;
      u.room[sizeof u - 1] = 0;
      s = strrchr(u.i.path, '/');
      name = s ? s + 1 : u.i.path;
      if (ax_is_second_name(name)) {
        ++seen;
        pid = p;
        *base = (u32)u.i.vaddr;
        if (g_log)
          fprintf(g_log, "matched process: %s pid=%d\n", name, p);
      }
    }
    close(fd);
  }
  closedir(d);
  say(0, "process: pid, count", pid, seen);
  if (seen == 1)
    say(0, "executable at", *base, 0);
  return seen > 1 ? -1 : pid;
}
static procfs_mapinfo g_maps[MAX_MAPS];
static u32 g_addr[MAX_MAPS], g_size[MAX_MAPS];
static unsigned char g_buf[AX_CHUNK];
/* The persistent AUX1 bodies in the window after Second's image
 * (auxsrc_core.h). -1 MAPINFO failed, -2 no image end. */
static int scan_window(const ax_io *io, int fd, u32 base, u32 *found) {
  int nm = 0, i, k = 0, n = 0;
  u32 lo, hi, maps = 0, bytes = 0;
  unsigned long t0 = now_ms();
  if (!ax_window(ax_image_end(io, base), &lo, &hi)) {
    say(0, "FAILED: no ELF image end of Second at its base (code 13)", base, 0);
    return -2;
  }
  say(0, "window after Second's image: from, to", lo, hi);
  if (devctl(fd, DCMD_PROC_MAPINFO, g_maps, sizeof g_maps, &nm) != EOK) {
    say(0, "MAPINFO failed", 0, 0);
    return -1;
  }
  if (nm > MAX_MAPS) {
    say(0, "more mappings than room", nm, MAX_MAPS);
    nm = MAX_MAPS;
  }
  for (i = 0; i < nm; ++i) {
    u32 a = (u32)g_maps[i].vaddr, s = (u32)g_maps[i].size, f = g_maps[i].flags;
    if (!(f & PROT_WRITE) || (f & (PROT_NOCACHE | MAP_PHYS)) ||
        g_maps[i].vaddr >= 0x7fff0000ULL || !s)
      continue;
    if (s > 0x7fff0000u - a) {
      say(0, "mapping left out: address, size", a, s);
      continue;
    }
    if (a < hi && a + s > lo) {
      say(0, "  mapping in the window: address, size", a, s);
      say(0, "    flags", f, 0);
    }
    g_addr[k] = a;
    g_size[k++] = s;
  }
  ax_scan_window(io, g_addr, g_size, k, lo, hi, "AUX1", found, &n, g_buf, &maps,
                 &bytes);
  say(0, "looked through: mappings, bytes", maps, bytes);
  say(0, "AUX1 strings found", n, 0);
  say(0, "search ms", (u32)(now_ms() - t0), 0);
  if (!n)
    say(0,
        "FAILED: no AUX1 body in the window (nothing outside it is searched; "
        "code 4): from, to",
        lo, hi);
  for (i = 0; i < n && i < AX_MAX; ++i) {
    unsigned char b[AX_BODY];
    if (io->rd(io->ctx, found[i], b, AX_BODY) == AX_BODY) {
      say(0, "  at, references", found[i], ax_le(b));
      say(0, "  capacity, byte +16", ax_le(b + 4), b[16]);
    }
  }
  return n;
}
/* state file: pid, count, addresses */
static int state_read(int pid, u32 *found) {
  int v[2 + AX_MAX], fd = open(CPL_AUXSRC_STATE, O_RDONLY), n, i;
  if (fd < 0)
    return 0;
  n = read(fd, v, sizeof v);
  close(fd);
  if (n != sizeof v || v[0] != pid || v[1] < 1 || v[1] > AX_MAX)
    return 0;
  for (i = 0; i < v[1]; ++i)
    found[i] = (u32)v[2 + i];
  return v[1];
}
static int state_put(int pid, const u32 *found, int n) {
  int v[2 + AX_MAX], fd, i, ok;
  memset(v, 0, sizeof v);
  v[0] = pid;
  v[1] = n;
  for (i = 0; i < n; ++i)
    v[2 + i] = (int)found[i];
  fd = open(CPL_AUXSRC_STATE, O_WRONLY | O_CREAT | O_TRUNC, 0600);
  if (fd < 0)
    return 0;
  ok = write(fd, v, sizeof v) == sizeof v;
  close(fd);
  return ok;
}
static int state_write(int pid, const u32 *found, int n) {
  /* right before AuxIn's name is changed: what was found is on the disk */
  if (g_log)
    fflush(g_log);
  say(0, "log written to the disk", 0, 0);
  return state_put(pid, found, n);
}
static int state_save(void *ctx, const u32 *found, int n) {
  int pid = *(int *)ctx;
  if (n <= 0)
    return unlink(CPL_AUXSRC_STATE) == 0 || errno == ENOENT;
  return state_write(pid, found, n);
}
/* probe's answer, on stdout and in the log */
static void probe_report(int rc, int n_scan) {
  const char *what = rc == AX_OK        ? "AUX1 (not changed)"
                     : rc == AX_IS_CD1  ? "CD1 (left by an older auxsrc)"
                     : rc == AX_IS_DEC2 ? "DEC2"
                     : rc == AX_MIXED   ? "mixed (see auxsrc.log)"
                     : rc == AX_NONE    ? "no AUX1 body found"
                     : rc == AX_MANY    ? "too many AUX1 bodies"
                                        : "not known (error)";
  printf("auxsrc probe: AuxIn input %s, AUX1 bodies found %d, code %d\n", what,
         n_scan, rc);
  say(0, "probe: code, AUX1 bodies found", (u32)rc, (u32)n_scan);
}
/* nosvs.on's first line into t (n bytes): optional override path for
 * isSpeechActivatedBySwt(); empty when the file has none (uses ax_nosvs_fake) */
static const char *nosvs_target(char *t, int n) {
  FILE *f = fopen(CPL_NOSVS_ON, "r");
  t[0] = 0;
  if (f) {
    if (!fgets(t, n, f))
      t[0] = 0;
    fclose(f);
  }
  t[strcspn(t, "\r\n")] = 0;
  if (g_log)
    fprintf(g_log, "nosvs: nosvs.on names \"%s\"%s\n", t,
            t[0] ? "" : " (none: " AX_NOSVS_DEFAULT_NAME ")");
  return t;
}
/* Readback check against any running apnnav process's live address space.
 * Returns AX_OK if every running apnnav sees every patched edit (or if apnnav
 * is not running yet), AX_WRITE if a running apnnav fails readback. */
static int apnnav_verify_live(const ax_apnnav_plan *plan) {
  DIR *d = opendir("/proc");
  struct dirent *e;
  int seen = 0;
  if (!d) {
    say(0, "apnnav: opendir /proc failed, errno", (u32)errno, 0);
    return AX_ACCESS;
  }
  while ((e = readdir(d)) != 0) {
    int p = atoi(e->d_name), fd;
    char path[40];
    union {
      procfs_debuginfo i;
      char room[1100];
    } u;
    if (p <= 1)
      continue;
    sprintf(path, "/proc/%d/as", p);
    fd = open(path, O_RDONLY);
    if (fd < 0)
      continue;
    memset(&u, 0, sizeof u);
    if (devctl(fd, DCMD_PROC_MAPDEBUG_BASE, &u, sizeof u, 0) == EOK) {
      const char *s, *name;
      u.room[sizeof u - 1] = 0;
      s = strrchr(u.i.path, '/');
      name = s ? s + 1 : u.i.path;
      if (!strcmp(name, "apnnav")) {
        int r, i;
        ++seen;
        for (r = 0; r < plan->n_regions; ++r) {
          const ax_apnnav_region *reg = &plan->regions[r];
          for (i = 0; i < reg->n_edits; ++i) {
            const ax_apnnav_edit *ed = &reg->edits[i];
            unsigned char rb[AX_APNNAV_EDIT_MAX];
            if (rd(&fd, ed->va, rb, ed->len) != (int)ed->len ||
                memcmp(rb, ed->patch, ed->len) != 0) {
              say(0, "apnnav: live /proc readback mismatch: pid, va", (u32)p,
                  ed->va);
              close(fd);
              closedir(d);
              return AX_WRITE;
            }
          }
        }
        say(0, "apnnav: live /proc readback ok: pid, regions", (u32)p,
            (u32)plan->n_regions);
      }
    }
    close(fd);
  }
  closedir(d);
  if (!seen)
    say(0, "apnnav: process not running yet (RAM image patched)", 0, 0);
  return AX_OK;
}

static int apnnav_patch_region(unsigned char *ro_va, size_t sz,
                               const ax_apnnav_region *reg, int idx) {
  unsigned char *page_va, *wr;
  void *wr_va, *hint;
  off64_t paddr = 0;
  size_t contig = 0;
  int i;
  if (reg->state == AX_APNNAV_PATCHED) {
    say(0, "apnnav: region already patched: idx, page_va", (u32)idx,
        reg->page_va);
    return AX_OK;
  }
  page_va = ro_va + reg->page_off;
  if (mem_offset64(page_va, NOFD, reg->map_len, &paddr, &contig) != 0 ||
      contig < reg->map_len) {
    say(0, "apnnav: mem_offset64 failed: errno, contig", (u32)errno,
        (u32)contig);
    return AX_ACCESS;
  }
  say(0, "apnnav: region paddr, map_len", (u32)paddr, reg->map_len);
  if (paddr <= 0 || ((unsigned long long)paddr & 0xfffULL) != 0 ||
      (unsigned long long)paddr >= 0x100000000ULL) {
    say(0, "apnnav: invalid paddr: lo, hi", (u32)paddr,
        (u32)((unsigned long long)paddr >> 32));
    return AX_ACCESS;
  }
  /* Place wr_va past ro_va+sz at apnnav's exact virtual D-cache color: an
   * ET_EXEC .text (MAP_FIXED at 0x08040000) can sit on the opposite SH7785
   * D-cache color from paddr/ro_va (vmm_mmap EXTRA_FLAG_MISMATCH), so matching
   * page_va's target VA color ensures msync(wr_va) invalidates apnnav's
   * D-cache color (and /proc/<pid>/as), while msync(page_va) invalidates
   * ro_va's color. */
  hint = (void *)((((unsigned long)ro_va + sz + 0x10000u) & ~0x3fffu) |
                  ((unsigned long)reg->page_va & 0x3000u));
  wr_va = mmap64(hint, reg->map_len, PROT_READ | PROT_WRITE | PROT_EXEC,
                 MAP_PHYS | MAP_SHARED, NOFD, paddr);
  if (wr_va == MAP_FAILED) {
    say(0, "apnnav: colored mmap64 failed, retrying NULL: errno, hint",
        (u32)errno, (u32)(unsigned long)hint);
    wr_va = mmap64(NULL, reg->map_len, PROT_READ | PROT_WRITE | PROT_EXEC,
                   MAP_PHYS | MAP_SHARED, NOFD, paddr);
  }
  if (wr_va == MAP_FAILED) {
    say(0, "apnnav: mmap64 failed, errno", (u32)errno, 0);
    return AX_ACCESS;
  }
  say(0, "apnnav: mapped page_va, wr_va", (u32)(unsigned long)page_va,
      (u32)(unsigned long)wr_va);
  wr = (unsigned char *)wr_va;
  if (ax_apnnav_region_verify(wr, reg->page_off, reg) != AX_APNNAV_UNPATCHED) {
    say(0, "apnnav: pre-write wr_va mismatch: idx, page_va", (u32)idx,
        reg->page_va);
    munmap(wr_va, reg->map_len);
    return AX_CHANGED;
  }
  for (i = 0; i < reg->n_edits; ++i) {
    const ax_apnnav_edit *ed = &reg->edits[i];
    u32 in_p = ed->off - reg->page_off;
    u32 cmp_lo = in_p >= 16u ? in_p - 16u : 0u;
    u32 cmp_hi = in_p + ed->len;
    if (memcmp(wr + cmp_lo, page_va + cmp_lo, cmp_hi - cmp_lo) != 0) {
      say(0, "apnnav: pre-write alias mismatch: idx, va", (u32)idx, ed->va);
      munmap(wr_va, reg->map_len);
      return AX_CHANGED;
    }
  }
  if (g_log)
    fflush(g_log);

  /* Stage A: write all unreachable NOP stubs first and flush them to RAM +
   * invalidate I-cache before flipping any branch. */
  for (i = 0; i < reg->n_edits; ++i) {
    const ax_apnnav_edit *ed = &reg->edits[i];
    volatile unsigned short *p;
    u32 k;
    if (ed->stage != 0)
      continue;
    p = (volatile unsigned short *)(wr + (ed->off - reg->page_off));
    for (k = 0; k + 1u < ed->len; k += 2u)
      p[k / 2u] = (unsigned short)ax_le16(ed->patch + k);
  }
  if (msync(wr_va, reg->map_len,
            MS_SYNC | MS_INVALIDATE | MS_INVALIDATE_ICACHE) != 0) {
    say(0, "apnnav: msync stage A failed: idx, errno", (u32)idx, (u32)errno);
    munmap(wr_va, reg->map_len);
    return AX_WRITE;
  }

  /* Stage B: single atomic aligned 16-bit writes flipping each branch in
   * dependency order (e.g. case 5/6 before Allocate; write/atexit before
   * open/flush), flushing after each flip so writeback order matches store
   * order across cache lines. */
  for (i = 0; i < reg->n_edits; ++i) {
    const ax_apnnav_edit *ed = &reg->edits[i];
    volatile unsigned short *p;
    if (ed->stage != 1)
      continue;
    p = (volatile unsigned short *)(wr + (ed->off - reg->page_off));
    *p = (unsigned short)ax_le16(ed->patch);
    if (msync(wr_va, reg->map_len,
              MS_SYNC | MS_INVALIDATE | MS_INVALIDATE_ICACHE) != 0) {
      say(0, "apnnav: msync stage B failed: idx, errno", (u32)idx, (u32)errno);
      munmap(wr_va, reg->map_len);
      return AX_WRITE;
    }
  }

  /* Stage C: invalidate page_va's cache color (ocbi only, no ocbwb) + global
   * I-cache invalidate. */
  if (msync(page_va, reg->map_len, MS_INVALIDATE | MS_INVALIDATE_ICACHE) != 0) {
    say(0, "apnnav: msync stage C page_va failed: idx, errno", (u32)idx,
        (u32)errno);
    munmap(wr_va, reg->map_len);
    return AX_WRITE;
  }

  /* Readback verification through ro_va/page_va. */
  for (i = 0; i < reg->n_edits; ++i) {
    const ax_apnnav_edit *ed = &reg->edits[i];
    volatile const unsigned char *ro_p = page_va + (ed->off - reg->page_off);
    unsigned char rb[AX_APNNAV_EDIT_MAX];
    u32 k;
    for (k = 0; k < ed->len; ++k)
      rb[k] = ro_p[k];
    if (memcmp(rb, ed->patch, ed->len) != 0) {
      say(0, "apnnav: page_va readback mismatch: idx, va", (u32)idx, ed->va);
      munmap(wr_va, reg->map_len);
      return AX_WRITE;
    }
  }
  say(0, "apnnav: region page_va readback ok: idx, page_va", (u32)idx,
      reg->page_va);
  munmap(wr_va, reg->map_len);
  return AX_OK;
}

/* Hot-patch /usr/bin/apnnav's 52.00 Allocate (+ old case 5/6) and FABNavi
 * audio wrapper in its IFS2 RAM copy via cache-colored MAP_PHYS|MAP_SHARED
 * aliases and two-stage atomic writes. */
static int run_apnnav(void) {
  int fd, rc, r;
  struct stat st;
  size_t sz;
  void *ro_va;
  ax_io io;
  ax_apnnav_plan plan;

  fd = open("/usr/bin/apnnav", O_RDONLY);
  if (fd < 0) {
    if (errno == ENOENT) {
      say(0, "apnnav: /usr/bin/apnnav absent", 0, 0);
      return AX_NOPROC;
    }
    say(0, "apnnav: open failed, errno", (u32)errno, 0);
    return AX_ACCESS;
  }
  if (fstat(fd, &st) != 0) {
    say(0, "apnnav: fstat failed, errno", (u32)errno, 0);
    close(fd);
    return AX_ACCESS;
  }
  if (!S_ISREG(st.st_mode) || st.st_size < 0x1000 ||
      st.st_size > 32 * 1024 * 1024) {
    say(0, "apnnav: unexpected file mode, size", (u32)st.st_mode,
        (u32)st.st_size);
    close(fd);
    return AX_IMAGE;
  }
  sz = (size_t)st.st_size;
  ro_va = mmap(NULL, sz, PROT_READ, MAP_SHARED, fd, 0);
  if (ro_va == MAP_FAILED) {
    say(0, "apnnav: mmap ro failed, errno", (u32)errno, 0);
    close(fd);
    return AX_ACCESS;
  }
  memset(&io, 0, sizeof io);
  io.pause = pause_ms;
  io.say = say;
  rc = ax_apnnav_find((const unsigned char *)ro_va, (u32)sz, &io, &plan);
  if (rc != AX_OK) {
    say(0, "apnnav: find failed, rc", (u32)rc, (u32)sz);
    munmap(ro_va, sz);
    close(fd);
    return rc;
  }
  say(0, "apnnav: handler va, case56 off", plan.handler_va, plan.case56_off);
  say(0, "apnnav: audio va, state", plan.audio_va, (u32)plan.state);
  if (plan.state == AX_APNNAV_PATCHED) {
    say(0, "apnnav: already patched", plan.handler_va, plan.audio_va);
    munmap(ro_va, sz);
    close(fd);
    return apnnav_verify_live(&plan);
  }
  for (r = 0; r < plan.n_regions; ++r) {
    rc = apnnav_patch_region((unsigned char *)ro_va, sz, &plan.regions[r], r);
    if (rc != AX_OK) {
      munmap(ro_va, sz);
      close(fd);
      return rc;
    }
  }
  munmap(ro_va, sz);
  close(fd);
  return apnnav_verify_live(&plan);
}

/* what: dec2 (the name to set), aux1 (back), probe, nosvs, apnnav */
static int run(const char *what) {
  char path[40];
  int pid, fd, n, n_state, rc, probe = !strcmp(what, "probe"),
                               back = !strcmp(what, "aux1"),
                               nosvs = !strcmp(what, "nosvs");
  const char *to = back ? AX_AUX1 : !strcmp(what, "dec2") ? "DEC2" : 0;
  u32 found[AX_MAX], state[AX_MAX], base = 0;
  ax_io io;
  if (!strcmp(what, "apnnav"))
    return run_apnnav();
  if (!probe && !nosvs && !to)
    return AX_USAGE;
  pid = second_pid(&base);
  if (pid <= 0)
    return AX_NOPROC;
  sprintf(path, "/proc/%d/as", pid);
  fd = open(path, probe ? O_RDONLY : O_RDWR);
  if (fd < 0) {
    say(0, "open as, errno", errno, 0);
    return AX_ACCESS;
  }
  io.ctx = &fd;
  io.rd = rd;
  io.wr = wr;
  io.pause = pause_ms;
  io.say = say;
  if (nosvs) {
    char target[128];
    rc = ax_nosvs(&io, base, nosvs_target(target, (int)sizeof target));
    close(fd);
    return rc;
  }
  n_state = state_read(pid, state);
  if (n_state && !probe) {
    rc = ax_state_apply(&io, state_save, &pid, to, state, n_state);
    if (rc >= 0) {
      close(fd);
      return rc;
    }
  }
  if (back) {
    close(fd);
    return AX_OK;
  } /* nothing of ours to put back */
  n = scan_window(&io, fd, base, found);
  if (probe) {
    if (n == -2)
      rc = AX_IMAGE;
    else if (n < 0)
      rc = AX_ACCESS;
    else if ((rc = ax_probe_state(&io, state, n_state, n)) < 0)
      rc = !n ? AX_NONE : n > AX_MAX ? AX_MANY : AX_OK;
    probe_report(rc, n);
  } else if (n == -2)
    rc = AX_IMAGE;
  else if (n < 0)
    rc = AX_ACCESS;
  else if (!n)
    rc = AX_NONE;
  else if (n > AX_MAX)
    rc = AX_MANY;
  else if (!state_write(pid, found, n))
    rc = AX_STATE; /* without it there is no way back: not changed */
  else if ((rc = ax_set_all(&io, found, n, AX_AUX1, to)) != 0) {
    int i, still_set = 0;
    for (i = 0; i < n; ++i)
      if (ax_at(&io, found[i], to))
        still_set = 1;
    if (still_set)
      say(0, "not all put back: state file kept for aux1", 0,
          0); /* aux1 finds them there */
    else if (!state_save(&pid, 0, 0))
      say(0, "state file could not be removed, errno", errno, 0);
  }
  close(fd);
  return rc;
}
int main(int argc, char **argv) {
  int rc, prc;
  unsigned long t0 = now_ms();
  struct sched_param sp;
  if (access(CPL_LOGS_ON, 0) == 0)
    g_log = fopen(CPL_LOGDIR "/auxsrc.log", "a");
  if (g_log) {
    setvbuf(g_log, g_log_buf, _IOFBF, sizeof g_log_buf);
    fprintf(g_log, "=== auxsrc %s\n", argc > 1 ? argv[1] : "?");
  }
  memset(&sp, 0, sizeof sp);
  sp.sched_priority = AUXSRC_PRIO;
  prc = pthread_setschedparam(pthread_self(), SCHED_RR, &sp);
  say(0, "priority (round robin), error", AUXSRC_PRIO, (u32)prc);
  rc = argc == 2 ? run(argv[1]) : AX_USAGE;
  say(0, "result, ms", rc, (u32)(now_ms() - t0));
  return rc;
}
